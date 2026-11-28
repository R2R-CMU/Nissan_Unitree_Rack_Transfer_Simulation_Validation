"""Measure the original part-to-guide intersections again in the lowered workcell."""
import argparse
import json
from pathlib import Path
import sys

import mujoco
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from inspect_all_installed_parts import place, update, contacts
from sim_kitting.fullstack.onboard_score import target_point


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("scene", type=Path)
    parser.add_argument("original_measurements", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    model = mujoco.MjModel.from_xml_path(str(args.scene))
    data = mujoco.MjData(model)
    original = json.loads(args.original_measurements.read_text())
    rows = []
    for order in original["assignments"]:
        place(model, data, order)
    update(model, data)
    for order in original["assignments"]:
        slot = order["destination"]
        body = model.body(f"part_{order['source']:02d}").id
        position, _ = target_point(model, body, slot - 1, order["family"])
        name = f"target_cell{slot:02d}_shelf"
        shelf_top = model.geom(name).pos[2] + model.geom(name).size[2]
        assert abs(shelf_top - [1.101, .793, .485][(slot - 1) // 5]) < 1e-6
        np.testing.assert_allclose(data.xpos[body], position, atol=1e-6)
        fit = contacts(model, data, order)
        def guide_penetration(measurement):
            return max((p["penetration_mm"] for p in measurement["pairs"] if "_dunnage" in p["fixture"]), default=0.)
        rows.append({"destination": slot, "part": order["family"],
                     "shelf_height_m": round(float(shelf_top),3),
                     "original_guide_overlap_mm": guide_penetration(order["original_nominal"]),
                     "lowered_guide_overlap_mm": guide_penetration(fit)})
    args.output.write_text(json.dumps({"lowered_trial_scene": args.scene.parent.name,
                                      "scope": "Static contacts at each specified installed pose. No grasp or robot trajectory is used.",
                                      "slots": rows}, indent=2) + "\n")
