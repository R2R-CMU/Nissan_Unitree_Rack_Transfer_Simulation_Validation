"""Score the final in-hand loss offline from archived robot and workpiece poses."""

import json, sys
from pathlib import Path
import numpy as np, mujoco
from sim_kitting.fullstack.compact_cell import local

p = Path(sys.argv[1])
d0 = json.loads((p / "summary.json").read_text())
m = mujoco.MjModel.from_xml_path(str(p / "scene.xml"))
d = mujoco.MjData(m)
a = np.load(p / "trajectory.npz")
w = m.site("grasp_center").id
part = m.body("part_02").id
ix = np.flatnonzero(a["phase"] == "preinsert")
start = float(a["time"][ix[0]]) if len(ix) else d0["t"] - 1.5
rows = []
ref = None
for i in np.flatnonzero((a["time"] >= start - 0.20) & (a["time"] < start + 3.0))[::2]:
    t = a["time"][i]
    d.qpos[:] = a["qpos"][i]
    mujoco.mj_kinematics(m, d)
    mujoco.mj_comPos(m, d)
    mujoco.mj_collision(m, d)
    B = d.site_xmat[w].reshape(3, 3)
    off = B.T @ (d.xpos[part] - d.site_xpos[w])
    ori = B.T @ d.xmat[part].reshape(3, 3)
    pairs = d.contact.geom[np.where(d.contact.dist < 0.0005)[0]]
    parts = m.geom_bodyid[pairs] == part
    hits = np.flatnonzero(parts[:, 0] | parts[:, 1])
    opp = np.where(parts[hits, 0], pairs[hits, 1], pairs[hits, 0])
    fingers = {
        m.body(m.geom_bodyid[g]).name
        for g in opp
        if m.body(m.geom_bodyid[g]).name.startswith("right_hand_")
    }
    pads = {m.geom(int(g)).name for g in opp if m.geom(int(g)).name.startswith("pad_")}
    shelves = {
        m.geom(int(g)).name for g in opp if m.geom(int(g)).name.startswith("target_")
    }
    if ref is None:
        ref = off.copy(), ori.copy()
    shift_mm = 1000 * np.linalg.norm(off - ref[0])
    turn = np.degrees(np.arccos(np.clip((np.trace(ref[1].T @ ori) - 1) / 2, -1, 1)))
    rows.append(
        {
            "t": round(float(t), 3),
            "phase": str(a["phase"][i]),
            "translation_relative_to_hand_mm": round(float(shift_mm), 2),
            "rotation_relative_to_hand_deg": round(float(turn), 2),
            "rack_local_mm": np.round(1000 * local("target", d.xpos[part]), 1).tolist(),
            "fingers": sorted(fingers),
            "pads": sorted(pads),
            "target": sorted(shelves),
        }
    )
out = {"run": p.name, "reference_time": rows[0]["t"], "events": rows}
(p / "in-hand-forensics.json").write_text(json.dumps(out, indent=2))
for r in rows[::4]:
    print(
        r["t"],
        r["phase"],
        r["translation_relative_to_hand_mm"],
        r["rotation_relative_to_hand_deg"],
        r["rack_local_mm"][0],
        r["pads"],
        len(r["fingers"]),
        r["target"],
    )
