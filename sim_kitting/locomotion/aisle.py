"""Independent, free-base G1 walking trial using Unitree's gait controller."""

import argparse
import json
from pathlib import Path
import xml.etree.ElementTree as ET

import mujoco
import numpy as np

from ..physics.scene import MODEL_FILE, INDUSTRIAL_DEST_Y

HERE = Path(__file__).parent
KP = np.array([100, 100, 100, 150, 40, 40] * 2)
KD = np.array([2, 2, 2, 4, 2, 2] * 2)
HOME = np.array([-0.1, 0, 0, 0.3, -0.2, 0] * 2)


class Walk:
    """NumPy evaluation of the released Unitree 47-input recurrent controller."""

    def __init__(self):
        with np.load(HERE / "walk_weights.npz") as a:
            self.w = {k: a[k] for k in a}
        self.hidden = np.zeros(64, np.float32)
        self.cell = np.zeros(64, np.float32)

    def __call__(self, obs):
        w = self.w
        gates = (
            np.einsum("ij,j->i", w["memory.weight_ih_l0"], obs)
            + np.einsum("ij,j->i", w["memory.weight_hh_l0"], self.hidden)
            + w["memory.bias_ih_l0"]
            + w["memory.bias_hh_l0"]
        )
        i, f, g, o = np.split(gates, 4)

        def sigmoid(x):
            return 1 / (1 + np.exp(-np.clip(x, -40, 40)))

        self.cell = sigmoid(f) * self.cell + sigmoid(i) * np.tanh(g)
        self.hidden = sigmoid(o) * np.tanh(self.cell)
        a = np.einsum("ij,j->i", w["actor.0.weight"], self.hidden) + w["actor.0.bias"]
        a = np.where(a > 0, a, np.expm1(np.minimum(0, a)))
        return np.einsum("ij,j->i", w["actor.2.weight"], a) + w["actor.2.bias"]


def model(payload, friction):
    root = ET.parse(HERE / "g1_12dof.xml").getroot()
    root.find("compiler").set("meshdir", str(MODEL_FILE.parent / "meshes"))
    world = root.find("worldbody")
    ET.SubElement(
        world,
        "geom",
        name="floor",
        type="plane",
        size="6 6 .1",
        rgba=".54 .57 .58 1",
        friction=f"{friction} .005 .001",
    )
    pelvis = world.find("body[@name='pelvis']")
    if payload:
        part = ET.SubElement(pelvis, "body", name="carry_load", pos=".23 -.13 .20")
        ET.SubElement(
            part,
            "geom",
            name="carried_mass",
            type="box",
            size=".06 .065 .045",
            mass=str(payload),
            contype="0",
            conaffinity="0",
        )
    m = mujoco.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))
    m.opt.timestep = 0.002
    return m


def trial(payload=0.1, friction=0.85, lane_offset=0):
    m = model(payload, friction)
    d = mujoco.MjData(m)
    controller = Walk()
    target = HOME.copy()
    action = np.zeros(12, np.float32)
    dest_y = INDUSTRIAL_DEST_Y
    points = [np.array([0.0, dest_y]), np.array([0.0, 0.0])]
    stage = 0
    dwell = 0
    reached = []
    history = []
    minimum = 5.0
    floor = m.geom("floor").id
    ankles = {
        m.body("left_ankle_roll_link").id: 0,
        m.body("right_ankle_roll_link").id: 1,
    }
    last = [False, False]
    footfalls = [0, 0]
    d.qpos[0] = lane_offset
    bad_contact = False
    max_cross = 0
    for step in range(30000):
        d.ctrl[:] = KP * (target - d.qpos[7:]) - KD * d.qvel[6:]
        mujoco.mj_step(m, d)
        minimum = min(minimum, float(d.qpos[2]))
        grounded = [False, False]
        for contact in d.contact[: d.ncon]:
            a, b = contact.geom
            if floor not in (a, b):
                continue
            other = b if a == floor else a
            body = m.geom_bodyid[other]
            if body in ankles:
                grounded[ankles[body]] = True
            elif d.time > 0.5:
                bad_contact = True
        for i, v in enumerate(grounded):
            footfalls[i] += int(v and not last[i])
        last = grounded
        if d.qpos[2] < 0.52 or bad_contact:
            break
        delta = points[stage] - d.qpos[:2]
        if np.linalg.norm(delta) < 0.11 and d.time > 1:
            dwell += 1
            if dwell >= 200:
                reached.append(round(d.time, 3))
                stage += 1
                dwell = 0
                if stage == 2:
                    break
                delta = points[stage] - d.qpos[:2]
        else:
            dwell = 0
        if (step + 1) % 10:
            continue
        q = d.qpos[3:7]
        rot = np.empty(9)
        mujoco.mju_quat2Mat(rot, q)
        rot = rot.reshape(3, 3)
        yaw = np.arctan2(rot[1, 0], rot[0, 0])
        cmd = np.r_[
            np.clip(rot[:2, :2].T @ (delta * 1.15), [-0.28, -0.30], [0.28, 0.30]),
            np.clip(-yaw, -0.32, 0.32),
        ]
        if d.time < 0.8:
            cmd[:] = 0
        phase = d.time / 0.8 * 2 * np.pi
        obs = np.r_[
            d.qvel[3:6] * 0.25,
            -rot[2, :],
            cmd * [2, 2, 0.25],
            d.qpos[7:] - HOME,
            d.qvel[6:] * 0.05,
            action,
            np.sin(phase),
            np.cos(phase),
        ].astype(np.float32)
        action = controller(obs)
        target = HOME + action * 0.25
        max_cross = max(max_cross, abs(float(d.qpos[0])))
        if step % 100 == 99:
            history.append([round(d.time, 3), *np.round(d.qpos[:3], 4).tolist()])
    return {
        "payload_kg": payload,
        "floor_friction": friction,
        "initial_x_m": lane_offset,
        "target_station_spacing_m": dest_y,
        "passed": stage == 2 and min(footfalls) > 2 and not bad_contact,
        "elapsed_s": round(d.time, 3),
        "waypoint_times_s": reached,
        "foot_contacts_left_right": footfalls,
        "min_pelvis_z_m": round(minimum, 4),
        "max_lateral_deviation_m": round(max_cross, 4),
        "nonfoot_ground_contact": bad_contact,
        "path_t_xyz": history,
    }


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument(
        "--out", type=Path, default=HERE.parent / "commissioning/results/biped.json"
    )
    args = p.parse_args()
    rows = [
        trial(m, f, x)
        for m, f, x in [(0, 0.85, 0), (0.10, 0.85, -0.05), (0.50, 0.65, 0.05)]
    ]
    r = {
        "scope": "Independent 12-DoF free-base G1 aisle test. The payload is fixed to the robot. The main Dex3 rack controller uses a supported mobile base.",
        "policy": "Unitree RL Gym / G1 motion.pt, 276801e46c5d433564f24658bac64f254b7d2d4b",
        "trials": rows,
    }
    args.out.write_text(json.dumps(r, indent=2) + "\n")
    print(
        [
            (t["passed"], t["waypoint_times_s"], t["foot_contacts_left_right"])
            for t in rows
        ]
    )
