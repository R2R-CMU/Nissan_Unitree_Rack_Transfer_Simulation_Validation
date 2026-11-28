import argparse
import json
from pathlib import Path

import numpy as np
import settling as s

parser = argparse.ArgumentParser(
    description="Test the original D07/D08 support blocks in each assigned pocket."
)
parser.add_argument("runs", type=Path)
parser.add_argument("results", type=Path)
parser.add_argument(
    "--low",
    action="store_true",
    help="Release from the requested unraised 10–35 mm position.",
)
args = parser.parse_args()
root, results = args.runs, args.results
rows = []
for path in sorted(results.glob("D[0-9][0-9].json")):
    previous = json.loads(path.read_text())
    run = root / previous["run"]
    order = json.loads((run / "onboard-score.json").read_text())["by_order"][0]
    template = {"back_door_finisher": 7, "lh_upper_b_pillar": 8}.get(order["family"])
    if template is None:
        continue
    plant = s.pocket_scene(run / "scene.xml", order, "absent", template)
    m, d, b, g, R, prefix = plant
    rel = s.rz(s.YAW["target"])
    outcomes = []
    s.place(plant, g, R)
    over = s.contacts(plant)[2]
    nominal_overlap = max([0.0, *(mm for mm, name in over)])
    nominal = s.settle(plant) if nominal_overlap <= 0.01 else None
    for i, (x, y, rx, ry, rz, h) in enumerate(s.perturb()):
        case = previous["cases"][i]
        assert case["common_free"]
        # Same release height as the original triplet. Recompute from unrounded offsets.
        increment = int(round((case["release_height_mm"] * 1.0e-3 - h) / 0.002))
        if args.low:
            increment = 0
        p = g + rel @ np.array([x, y, h + increment * 0.002])
        rot = rel @ s.tilt(rx, ry, rz) @ rel.T @ R
        s.place(plant, p, rot)
        over = s.contacts(plant)[2]
        outcomes.append(
            s.settle(plant) if not any(mm > 0.01 for mm, name in over) else None
        )
        if not args.low and template == order["destination"]:
            old = case["outcomes"]["absent"]
            assert outcomes[-1]["pass_pose_and_support"] == old["pass_pose_and_support"]
            assert outcomes[-1]["floor_any"] == old["floor_any"]
    rows.append(
        dict(
            destination=order["destination"],
            family=order["family"],
            template=template,
            nominal_overlap_mm=nominal_overlap,
            nominal=nominal,
            matched=outcomes,
        )
    )
    print(
        order["destination"],
        sum(x is not None for x in outcomes),
        sum(bool(x and x["pass_pose_and_support"]) for x in outcomes),
        sum(bool(x and x["floor_any"]) for x in outcomes),
        flush=True,
    )
s.save(results / ("saddles-low.json" if args.low else "saddles.json"), rows)
