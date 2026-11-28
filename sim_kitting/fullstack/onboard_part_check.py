"""Compare head-only part observations on the same physics samples and FK estimates."""

import argparse
import json
from pathlib import Path
from tempfile import TemporaryDirectory

import mujoco
import numpy as np

from .blender_model import recorded_model
from .compact_cell import YAW, cell, world
from .compact_job import placement_rotation
from .nissan_parts import NISSAN_PARTS, register_nissan_parts
from .onboard_labels import add_serial_labels, PrintedPartReader
from .onboard_part import rotation_error
from .onboard_vision import (
    OnboardImager,
    OnboardVision,
    prepare_onboard_scene,
    surveyed_tag_corners,
)
from .physics import rz


def score(trial, out, labels, reacquire=False, flush_only=False):
    register_nissan_parts()
    summary = json.loads((trial / "summary.json").read_text())
    assignment = summary["orders"][0]
    if len(summary["orders"]) != 1:
        raise ValueError("A single order per trace is required")
    family, serial = assignment["family"], assignment["unit"]
    bodies = summary["inventory"]["parts"]
    stock = sorted(bodies, key=lambda p: p["unit"])
    raw_scene = (trial / "scene.xml").read_text()
    if flush_only:
        from .onboard_flush import prepare_flush_scene, FlushSerialVision

        xml = prepare_flush_scene(raw_scene, [p["family"] for p in stock])
    else:
        xml = prepare_onboard_scene(raw_scene)
    if labels and not flush_only:
        xml = add_serial_labels(xml, [p["family"] for p in stock])
    with TemporaryDirectory() as td:
        path = Path(td) / "scene.xml"
        path.write_text(xml)
        model = recorded_model(path)
    env, hero = mujoco.MjData(model), mujoco.MjData(model)
    enc = model.jnt_qposadr[model.actuator_trnid[:, 0]]
    frames = np.load(trial / "trajectory.npz")
    imager = OnboardImager(model, "head-rgbd")
    vision = FlushSerialVision() if flush_only else OnboardVision()
    reader = PrintedPartReader()
    surveyed = surveyed_tag_corners()
    anchor = None
    target_rot = rz(YAW["target"]) @ placement_rotation(family)
    psrc = cell("source", assignment["source"])
    psrc[2] += NISSAN_PARTS[family]["half"][2]
    pdst = cell("target", assignment["target"])
    off = {
        "lh_upper_b_pillar": (0, 0.072),
        "upper_hatch_finisher": (0.036, 0.124),
        "back_door_finisher": (0, 0.077),
    }[family]
    pdst[[0, 2]] += off
    pdst = world("target", pdst)
    rows = []
    last_source_rot = np.eye(3)
    try:
        for i in sorted(
            set(range(0, len(frames["time"]), 25)) | {len(frames["time"]) - 1}
        ):
            env.qpos[:] = frames["qpos"][i]
            env.time = float(frames["time"][i])
            mujoco.mj_forward(model, env)
            hero.qpos[:7] = [0, 0, 0, 1, 0, 0, 0]
            hero.qpos[enc] = env.qpos[enc]
            mujoco.mj_forward(model, hero)
            f = imager.capture(env, "head")
            hc = hero.cam(f.name)
            imu = np.empty(9)
            mujoco.mju_quat2Mat(imu, env.sensor("nav_attitude").data)
            base, _ = vision.localize(
                f, hc.xpos, hc.xmat.reshape(3, 3), surveyed, imu.reshape(3, 3)
            )
            phase = str(frames["phase"][i])
            group = (
                "pickup"
                if phase in ("walk_to_source", "reach_pre", "enter", "reach", "close")
                else "placed"
                if phase in ("open", "withdraw", "finished")
                else "carry"
            )
            row = {
                "time": round(env.time, 3),
                "phase": phase,
                "group": group,
                "visible": False,
                "accepted_camera_pose": base is not None,
            }
            rows.append(row)
            if base is None:
                continue
            bo = vision.last_world_from_base
            eye = base + bo @ hc.xpos
            cam = bo @ hc.xmat.reshape(3, 3)
            wrist = hero.site("grasp_center")
            tcp = base + bo @ wrist.xpos
            wr = bo @ wrist.xmat.reshape(3, 3)
            if group == "pickup":
                around, prior = psrc, np.eye(3)
            elif group == "carry":
                around, prior = (
                    (tcp, last_source_rot)
                    if anchor is None
                    else (tcp + wr @ anchor[0], wr @ anchor[1])
                )
            else:
                around, prior = pdst, target_rot
            obs = (
                reader.locate(f, eye, cam, family, serial, around, prior)
                if labels and not flush_only
                else None
            )
            method = "serial label" if obs is not None else "coloured marks"
            if obs is None:
                obs = vision.locate_part(
                    f,
                    eye,
                    cam,
                    family,
                    around,
                    prior,
                    unit=serial if flush_only else None,
                )
                if obs is not None and flush_only:
                    method = vision.last_part_method
            if obs is None and reacquire and group == "carry":
                obs = vision.reacquire_in_hand(f, eye, cam, family, tcp, prior)
                if obs is not None:
                    method = vision.last_part_method
            if obs is None:
                continue
            p, r = obs
            if group == "pickup":
                last_source_rot = r
            if phase == "close" or group == "carry":
                anchor = wr.T @ (p - tcp), wr.T @ r
            # Evaluation only. The policy completed its observation above.
            actual = env.body(serial)
            errors = [np.linalg.norm(p - env.body(item["unit"]).xpos) for item in stock]
            nearest = stock[int(np.argmin(errors))]["unit"]
            row.update(
                visible=True,
                method=method,
                closer_to_wrong_workpiece=nearest != serial,
                position_error_mm=round(
                    1000 * float(np.linalg.norm(p - actual.xpos)), 2
                ),
                angle_error_deg=round(
                    float(np.rad2deg(rotation_error(r, actual.xmat.reshape(3, 3)))), 2
                ),
            )
    finally:
        imager.close()
    suite = "flush" if flush_only else "printed" if labels else "original"
    filename = f"{trial.name}-{suite}.json"
    (out / filename).write_text(json.dumps(rows, indent=2) + "\n")
    return {
        group: {
            "sampled": len(m),
            "detected": len(v),
            "within_15mm_15deg": sum(
                r["angle_error_deg"] < 15 and r["position_error_mm"] < 15 for r in v
            ),
            "wrong_workpiece": sum(r["closer_to_wrong_workpiece"] for r in v),
        }
        for group in ("pickup", "carry", "placed")
        if (m := [r for r in rows if r["group"] == group])
        and (v := [r for r in m if r["visible"]]) is not None
    }


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("output", type=Path)
    p.add_argument("trial", nargs="+", type=Path)
    p.add_argument(
        "--reacquire",
        action="store_true",
        help="Add 3D reacquisition restricted to the encoded hand.",
    )
    p.add_argument(
        "--flush-only",
        action="store_true",
        help="Remove colour marks and raised posts; require a decoded serial.",
    )
    args = p.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    summary = {}
    for src in args.trial:
        for markers in (True,) if args.flush_only else (False, True):
            name = (
                src.name
                + "/"
                + ("flush" if args.flush_only else "printed" if markers else "original")
            )
            data = score(src, args.output, markers, args.reacquire, args.flush_only)
            summary[name] = data
            print(name, json.dumps(data), flush=True)
    (args.output / "summary.json").write_text(json.dumps(summary, indent=2) + "\n")
