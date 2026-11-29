"""Check physical clearance during the second source approach, only after the robot stops."""
from collections import Counter
import json
from pathlib import Path
import sys

import mujoco
import numpy as np

folder, output = map(Path, sys.argv[1:])
model = mujoco.MjModel.from_xml_path(str(folder / "scene.xml"))
state = mujoco.MjData(model)
with np.load(folder / "trajectory.npz") as archive:
    clock, qpos, index, phase = [archive[k] for k in ("time","qpos","order_index","phase")]
ids = np.flatnonzero((index == 1) & (phase == "enter"))[::5]
pelvis = model.body("pelvis").id
robot_bodies = np.zeros(model.nbody, dtype=bool)
for i in range(pelvis, model.nbody):
    robot_bodies[i] = i == pelvis or robot_bodies[model.body_parentid[i]]
names = [model.geom(i).name for i in range(model.ngeom)]
counts = Counter()
surfaces = Counter()
contact_frames = 0
for i in ids:
    state.qpos[:] = qpos[i]
    mujoco.mj_forward(model, state)
    touching = set()
    surfaces_this_frame = set()
    for c in state.contact:
        if c.dist > .0005:
            continue
        a,b = [int(g) for g in c.geom]
        if robot_bodies[model.geom_bodyid[b]]:
            a,b = b,a
        if not robot_bodies[model.geom_bodyid[a]] or robot_bodies[model.geom_bodyid[b]] or names[b] == "floor":
            continue
        touching.add((model.body(model.geom_bodyid[a]).name, names[b]))
        if names[b] == "source_cell04_shelf" and model.body(model.geom_bodyid[a]).name.startswith("right_wrist"):
            normal_axis = int(np.argmax(np.abs(c.frame[:3])))
            surfaces_this_frame.add(("front/back", "side", "top/underside")[normal_axis])
    contact_frames += bool(touching)
    counts.update(touching)
    surfaces.update(surfaces_this_frame)
evidence = {"run":folder.name, "sampling":"Every fifth motor tick during enter on the second order",
            "frames":len(ids), "contact_frames":contact_frames,
            "wrist_to_overhead_shelf_by_dominant_normal_axis": dict(surfaces),
            "contacts":[{"robot_link":a, "foreign_geom":b, "frames":n} for (a,b),n in counts.most_common()]}
if len(ids):
    evidence.update(start_s=float(clock[ids[0]]), end_s=float(clock[ids[-1]]),
                    root_x_first=float(qpos[ids[0],0]), root_x_last=float(qpos[ids[-1],0]))
output.write_text(json.dumps(evidence, indent=2)+"\n")
