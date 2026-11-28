import json
import sys
from pathlib import Path

import numpy as np
import settling as s

root, results = map(Path, sys.argv[1:])
rows = []
for path in sorted(results.glob("D[0-9][0-9].json")):
    previous = json.loads(path.read_text())
    run = root / previous["run"]
    order = json.loads((run / "onboard-score.json").read_text())["by_order"][0]
    data = {}
    for v in s.OPTIONS:
        plant = s.pocket_scene(run / "scene.xml", order, v)
        m, d, b, g, R, prefix = plant
        rel = s.rz(s.YAW["target"])
        outcomes = []
        for i, (x, y, rx, ry, rz, h) in enumerate(s.perturb()):
            p = g + rel @ np.array([x, y, h])
            rot = rel @ s.tilt(rx, ry, rz) @ rel.T @ R
            s.place(plant, p, rot)
            over = s.contacts(plant)[2]
            assert previous["cases"][i]["requested_free"][v] == (
                not any(mm > 0.01 for mm, name in over)
            )
            outcomes.append(
                s.settle(plant) if not any(mm > 0.01 for mm, name in over) else None
            )
        data[v] = outcomes
    rows.append(
        dict(destination=order["destination"], family=order["family"], unraised=data)
    )
s.save(results / "low-release.json", rows)
