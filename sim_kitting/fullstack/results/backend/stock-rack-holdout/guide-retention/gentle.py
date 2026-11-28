import json
import sys
from pathlib import Path

import settling as s

root, results = map(Path, sys.argv[1:])
rows = []
for path in sorted(results.glob("D[0-9][0-9].json")):
    previous = json.loads(path.read_text())
    run = root / previous["run"]
    order = json.loads((run / "onboard-score.json").read_text())["by_order"][0]
    variants = {}
    for v in s.OPTIONS:
        plant = s.pocket_scene(run / "scene.xml", order, v)
        m, d, b, g, R, prefix = plant
        s.place(plant, g, R)
        overlap = s.contacts(plant)[2]
        variants[v] = dict(max_overlap_mm=max([0.0, *(i[0] for i in overlap)]))
        if variants[v]["max_overlap_mm"] <= 0.01:
            variants[v]["outcome"] = s.settle(plant)
        variants[v]["rack_supports"] = [
            dict(
                name=m.geom(i).name.removeprefix(prefix),
                center=m.geom_pos[i].round(4).tolist(),
                half_size=m.geom_size[i].round(4).tolist(),
            )
            for i in range(m.ngeom)
            if (m.geom(i).name or "").startswith(
                (prefix + "saddle", prefix + "dunnage", prefix + "shelf")
            )
        ]
    rows.append(
        dict(
            destination=order["destination"], family=order["family"], variants=variants
        )
    )
s.save(results / "gentle.json", rows)
