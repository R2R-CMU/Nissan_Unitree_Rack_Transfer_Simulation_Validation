"""Screen wrist pitch in recorded S09 approach postures using MuJoCo collision geometry."""
import json
from pathlib import Path
import sys

import mujoco
import numpy as np

folder, output = map(Path, sys.argv[1:])
model = mujoco.MjModel.from_xml_path(str(folder / "scene.xml"))
data = mujoco.MjData(model)
joint = model.joint("right_wrist_pitch_joint")
address = int(joint.qposadr[0])
distal = np.array([model.body(int(b)).name.startswith(("right_hand", "right_wrist", "right_elbow")) for b in model.geom_bodyid])
source = np.array([model.geom(i).name.startswith("source_") for i in range(model.ngeom)])
parts = np.array([model.body(int(b)).name.startswith("part_") for b in model.geom_bodyid])
tcp = model.site("grasp_center").id
with np.load(folder / "trajectory.npz") as trace:
    time, phase, order, qpos = [trace[k] for k in ("time","phase","order_index","qpos")]

stamps = np.arange(60., 91., 5.)
indices = np.searchsorted(time, stamps)
assert np.all(order[indices] == 1) and np.all(phase[indices] == "enter")
rows = []
for degrees in range(-30, 31, 5):
    test = {"pitch_offset_degrees":degrees, "clear_samples":0, "tested_samples":0, "samples":[]}
    for t,i in zip(stamps, indices):
        saved = qpos[i]
        data.qpos[:] = saved
        mujoco.mj_kinematics(model, data)
        original_tcp = data.site_xpos[tcp].copy()
        target_angle = saved[address] + np.radians(degrees)
        if not joint.range[0] <= target_angle <= joint.range[1]:
            continue
        data.qpos[address] = target_angle
        mujoco.mj_kinematics(model, data)
        shift_mm = 1000 * np.linalg.norm(data.site_xpos[tcp]-original_tcp)
        obstructed = []
        # At each position, run collision detection with the real rack and stock.
        # The poses are imposed: balance, gait, perception and tracking are not simulated here.
        for x in np.linspace(saved[0], -.020, 9):
            data.qpos[0] = x
            mujoco.mj_kinematics(model, data)
            mujoco.mj_comPos(model, data)
            mujoco.mj_collision(model, data)
            contacts = data.contact.geom[:data.ncon]
            a,b = contacts[:,0], contacts[:,1]
            fixed = (distal[a] & (source[b]|parts[b])) | (distal[b] & (source[a]|parts[a]))
            if np.any(fixed & (data.contact.dist[:data.ncon] <= .0005)):
                obstructed.append(round(float(x), 4))
        test["samples"].append({"seconds":float(t), "shift_of_grasp_center_mm":float(shift_mm),
                                "blocked_at_root_x":obstructed})
        test["tested_samples"] += 1
        test["clear_samples"] += not obstructed
    rows.append(test)
output.write_text(json.dumps({"run":folder.name, "angles":rows,
                              "note":"Fixed recorded shoulder, elbow, hand, stock and base attitude. Counterfactual wrist pitch imposed before horizontal base translation to x=-20 mm. A sample passes only when every one of nine poses clears both the rack and all parts. This offline kinematic check cannot establish a feasible motion or a successful grasp."}, indent=2)+"\n")
