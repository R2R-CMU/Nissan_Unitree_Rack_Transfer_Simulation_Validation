from pathlib import Path
from collections import defaultdict
import json, sys
import mujoco, numpy as np
from sim_kitting.fullstack.compact_cell import local

p = Path(sys.argv[1])
m = mujoco.MjModel.from_xml_path(str(p / "scene.xml"))
d = mujoco.MjData(m)
a = np.load(p / "trajectory.npz")
bid = m.body("part_02").id
rows = []
groups = defaultdict(list)
floor = m.geom("floor").id
for i, t in enumerate(a["time"]):
    if t < 29:
        continue
    d.qpos[:] = a["qpos"][i]
    mujoco.mj_kinematics(m, d)
    mujoco.mj_comPos(m, d)
    mujoco.mj_collision(m, d)
    pair = d.contact.geom[: d.ncon]
    dist = d.contact.dist[: d.ncon]
    pairs = pair[dist <= 0.0005]
    contacts = set()
    hand_rack = set()
    for x, y in pairs:
        if m.geom_bodyid[y] == bid:
            x, y = y, x
        if m.geom_bodyid[x] == bid:
            g = m.geom(int(y)).name
            body = m.body(int(m.geom_bodyid[y])).name
            if body.startswith("right_hand_") or body == "right_wrist_yaw_link":
                contacts.add(body)
            elif g.startswith("target_") or y == floor:
                contacts.add(g)
        for h, g in [(x, y), (y, x)]:
            nam = m.body(int(m.geom_bodyid[h])).name
            geom = m.geom(int(g)).name
            if nam.startswith("right_hand_") and geom.startswith("target_cell"):
                hand_rack.add(nam + "/" + geom)
    for x in contacts | hand_rack:
        groups[x].append(float(t))
    rows.append(
        dict(
            t=float(t),
            xyz=local("target", d.xpos[bid]).tolist(),
            phase=str(a["phase"][i]),
            contacts=sorted(contacts),
            hand_rack=sorted(hand_rack),
        )
    )


def snapshot(t):
    return min(rows, key=lambda r: abs(r["t"] - t))


r = {
    "name": p.name,
    "contact_spans": {
        k: [round(min(v), 3), round(max(v), 3), len(v)] for k, v in groups.items()
    },
    "samples": [
        snapshot(n)
        for n in [
            30.5,
            33.0,
            35.0,
            36.5,
            37.25,
            37.5,
            37.8,
            38.0,
            38.25,
            38.45,
            38.65,
            38.85,
            39.0,
            39.14,
        ]
    ],
}
Path("/tmp/r2r-upper-forensics-" + p.name + ".json").write_text(json.dumps(r, indent=1))
print("CONTACT")
print({k: v for k, v in r["contact_spans"].items() if "target" in k or "floor" in k})
print("SAMPLES")
print(
    [
        (
            round(v["t"], 2),
            [round(x, 3) for x in v["xyz"]],
            ",".join(
                i.replace("right_hand_", "").replace("target_cell", "")
                for i in v["contacts"]
            ),
        )
        for v in r["samples"]
    ]
)
