"""Short actuator-only look motions branched from recorded physical grasp states.

The workpiece, feet and base remain free. A recorded motor/encoder trajectory
provides a matched short-horizon reference instead of restarting the whole job.
Ground-truth is read only to score, after each pixel estimate has been produced.
"""

import argparse, json, tempfile
from pathlib import Path
import mujoco, numpy as np
from sim_kitting.fullstack.onboard_vision import (
    OnboardImager,
    prepare_onboard_scene,
    OnboardVision,
    surveyed_tag_corners,
)
from sim_kitting.fullstack.blender_model import recorded_model
from sim_kitting.fullstack.onboard_part import rotation_error
from sim_kitting.fullstack.nissan_parts import register_nissan_parts

register_nissan_parts()


def trial(p, start, motion, scene, engine):
    a = np.load(p / "trajectory.npz")
    info = json.loads((p / "summary.json").read_text())
    job = info["orders"][0]
    family = job["family"]
    unit = job["unit"]
    plant = mujoco.MjData(scene)
    fk = mujoco.MjData(scene)
    m = scene
    addr = m.jnt_qposadr[m.actuator_trnid[:, 0]]
    daddr = m.jnt_dofadr[m.actuator_trnid[:, 0]]
    times = a["time"]
    idx = int(np.argmin(np.abs(times - start)))
    plant.qpos[:] = a["qpos"][idx]
    mujoco.mj_differentiatePos(
        m,
        plant.qvel,
        times[idx + 1] - times[idx - 1],
        a["qpos"][idx - 1],
        a["qpos"][idx + 1],
    )
    plant.time = times[idx]
    mujoco.mj_forward(m, plant)
    stepper = None
    if engine == "warp":
        from sim_kitting.fullstack.warp_backend import WarpStepper

        stepper = WarpStepper(m, plant)
    imager = OnboardImager(m)
    vision = OnboardVision()
    survey = surveyed_tag_corners()
    kp = []
    kd = []
    offset = np.zeros(m.nu)
    for i in range(m.nu):
        n = m.actuator(i).name
        g = (
            (4.2, 0.052)
            if "_hand_" in n
            else (75, 2.5)
            if "wrist" in n
            else (220, 7.5)
            if ("waist" in n or "knee" in n or "hip" in n)
            else (110, 4.0)
        )
        kp.append(g[0])
        kd.append(g[1])
        offset[i] = np.deg2rad(motion.get(n.removesuffix("_joint"), 0.0))
    kp, kd = np.asarray(kp), np.asarray(kd)
    steps = int(0.72 / m.opt.timestep)
    period = max(1, round(0.1 / m.opt.timestep))
    rows = []
    warm = None
    qs = a["qpos"][:, addr]
    for n in range(steps + 1):
        elapsed = n * m.opt.timestep
        t = times[idx] + elapsed
        k = min(len(times) - 2, int(np.searchsorted(times, t, side="right") - 1))
        inter = (t - times[k]) / (times[k + 1] - times[k])
        q = (1 - inter) * qs[k] + inter * qs[k + 1]
        dq = (qs[k + 1] - qs[k]) / (times[k + 1] - times[k])
        ff = (1 - inter) * a["ctrl"][k] + inter * a["ctrl"][k + 1]
        alpha = min(1, elapsed / 0.38)
        blend = alpha * alpha * (3 - 2 * alpha)
        ctrl = (
            ff
            + kp * (q + blend * offset - plant.qpos[addr])
            + kd * (dq - plant.qvel[daddr])
        )
        limits = m.jnt_actfrcrange[m.actuator_trnid[:, 0]]
        plant.ctrl[:] = np.clip(ctrl, limits[:, 0], limits[:, 1])
        if n % period == 0:
            fk.qpos[:7] = [0, 0, 0, 1, 0, 0, 0]
            fk.qpos[addr] = plant.qpos[addr]
            mujoco.mj_forward(m, fk)
            f = imager.capture(plant)
            hc = fk.cam(f.name)
            imu = np.empty(9)
            mujoco.mju_quat2Mat(imu, plant.sensor("nav_attitude").data)
            b, _ = vision.localize(
                f, hc.xpos, hc.xmat.reshape(3, 3), survey, imu.reshape(3, 3)
            )
            row = dict(t=round(t, 3), fix=b is not None)
            rows.append(row)
            if b is not None:
                bo = vision.last_world_from_base
                eye = b + bo @ hc.xpos
                cam = bo @ hc.xmat.reshape(3, 3)
                hand = fk.site("grasp_center")
                tcp = b + bo @ hand.xpos
                wr = bo @ hand.xmat.reshape(3, 3)
                around, prior = (
                    (tcp, np.eye(3))
                    if warm is None
                    else (tcp + wr @ warm[0], wr @ warm[1])
                )
                obs = vision.locate_part(f, eye, cam, family, around, prior, unit=unit)
                method = vision.last_part_method
                if obs is None:
                    obs = vision.reacquire_in_hand(f, eye, cam, family, around, prior)
                    method = "3+ colour marks with depth and wide angle"
                if obs is not None:
                    p0, r = obs
                    warm = wr.T @ (p0 - tcp), wr.T @ r
                    real = plant.body(unit)
                    row.update(
                        method=method,
                        mm=round(float(np.linalg.norm(p0 - real.xpos)) * 1000, 2),
                        deg=round(
                            np.rad2deg(rotation_error(r, real.xmat.reshape(3, 3))), 2
                        ),
                    )
            obj = plant.body(unit)
            gc = plant.site("grasp_center")
            touches = set()
            for c in plant.contact:
                a1, b1 = m.geom_bodyid[c.geom1], m.geom_bodyid[c.geom2]
                if obj.id in (a1, b1):
                    other = m.body(b1 if obj.id == a1 else a1).name
                    if other.startswith("right_hand_"):
                        touches.add(other.split("_")[2])
            row.update(
                fingers=sorted(touches),
                upright=round(plant.body("pelvis").xmat.reshape(3, 3)[2, 2], 3),
                hand_gap_mm=round(1000 * np.linalg.norm(obj.xpos - gc.xpos)),
            )
        if n == steps:
            break
        if stepper is not None:
            stepper(m, plant)
        else:
            mujoco.mj_step(m, plant)
    imager.close()
    return rows


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("path", type=Path)
    ap.add_argument("out", type=Path)
    ap.add_argument("--engine", choices=["native", "warp"], default="native")
    ap.add_argument("--motions", nargs="+", default=None)
    ap.add_argument("--times", nargs="+", type=float, default=[21.55, 27.0, 32.0])
    args = ap.parse_args()
    p = args.path
    si = json.loads((p / "summary.json").read_text())
    stock = [
        v["family"] for v in sorted(si["inventory"]["parts"], key=lambda s: s["unit"])
    ]
    with tempfile.TemporaryDirectory() as td:
        xml = Path(td) / "s.xml"
        xml.write_text(prepare_onboard_scene((p / "scene.xml").read_text(), stock))
        model = recorded_model(xml)
    choices = {
        "hold": {},
        "waist_forward": {"waist_pitch": 10},
        "waist_15": {"waist_pitch": 15},
        "waist_20": {"waist_pitch": 20},
        "waist_15_in": {
            "waist_pitch": 15,
            "right_shoulder_pitch": -8,
            "right_shoulder_roll": 6,
        },
        "wr_roll_positive": {"right_wrist_roll": 25},
        "wr_roll_negative": {"right_wrist_roll": -25},
        "lift_in": {
            "right_shoulder_pitch": -16,
            "right_shoulder_roll": 12,
            "right_wrist_roll": -12,
        },
        "lift_out": {
            "right_shoulder_pitch": -16,
            "right_shoulder_roll": -12,
            "right_wrist_roll": 12,
        },
        "wr_pitch_yaw": {"right_wrist_pitch": -20, "right_wrist_yaw": -12},
        "elbow_in": {
            "right_elbow": -20,
            "right_shoulder_roll": 10,
            "right_wrist_roll": 25,
        },
    }
    ans = {}
    for t in args.times:
        for act in args.motions or choices:
            key = f"{t:.2f} {act}"
            xs = trial(p, t, choices[act], model, args.engine)
            ans[key] = xs
            print(
                key,
                "measured",
                sum("mm" in x for x in xs),
                "accurate",
                sum(x.get("mm", 1e4) < 15 and x.get("deg", 1e4) < 15 for x in xs),
                "gripped",
                sum("thumb" in x["fingers"] and len(x["fingers"]) >= 2 for x in xs),
                "n",
                len(xs),
                "upright",
                min(x["upright"] for x in xs),
                "final gap",
                xs[-1]["hand_gap_mm"],
                flush=True,
            )
            args.out.write_text(json.dumps(ans, indent=2) + "\n")
