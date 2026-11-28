"""Measure how close a grasped part came to its seat using archived physics."""
import argparse
import json
from pathlib import Path

import mujoco
import numpy as np

from sim_kitting.fullstack.onboard_score import target_point


def score_reach(folder):
    score = json.loads((folder / "onboard-score.json").read_text())
    order = score["by_order"][0]
    model = mujoco.MjModel.from_xml_path(str(folder / "scene.xml"))
    data = mujoco.MjData(model)
    piece = model.body(f"part_{order['source']:02d}").id
    goal, _ = target_point(model, piece, order["destination"] - 1, order["family"])
    geometry_bodies = [model.body(int(i)).name for i in model.geom_bodyid]
    samples = []
    with np.load(folder / "trajectory.npz") as trace:
        for t, qpos, phase in zip(trace["time"], trace["qpos"], trace["phase"]):
            data.qpos[:] = qpos
            mujoco.mj_kinematics(model, data)
            delta = data.xpos[piece] - goal
            horizontal = float(np.linalg.norm(delta[:2]))
            if horizontal > .25:
                continue
            mujoco.mj_comPos(model, data)
            mujoco.mj_collision(model, data)
            fingers = set()
            for contact in data.contact[:data.ncon]:
                if contact.dist >= 0:
                    continue
                for a, b in (contact.geom, contact.geom[::-1]):
                    if model.geom_bodyid[a] == piece and geometry_bodies[b].startswith("right_hand_"):
                        fingers.add(geometry_bodies[b].split("_")[2])
            if "thumb" in fingers and fingers.intersection({"index", "middle"}):
                samples.append({"t": round(float(t), 3), "horizontal_mm": round(horizontal * 1000, 1),
                                "height_above_seat_mm": round(float(delta[2]) * 1000, 1), "phase": str(phase)})
    return dict(source=order["source"], destination=order["destination"], run=folder.name,
                samples=len(samples), highest=max(samples, key=lambda row: row["height_above_seat_mm"], default=None),
                nearest_in_plan=min(samples, key=lambda row: row["horizontal_mm"], default=None))


if __name__ == "__main__":
    from sim_kitting.fullstack.onboard_trials import HERE

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--runs", type=Path, nargs="+")
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    study = HERE / "results/backend/stock-rack-holdout"
    runs = args.runs
    if runs is None:
        controls = json.loads((study / "independent-results.json").read_text())["cases"]
        runs = [HERE / "results/onboard" / case["run"] for case in controls if case["destination"] <= 5]
    rows = [score_reach(folder) for folder in runs]
    evidence = {"method": "Score recorded physics at 50 Hz. Part origin within 250 mm horizontally of its intended seated position, with simultaneous thumb and at least one opposing finger in geometric contact. Height is relative to the intended part origin. This does not test clearance or full insertion.", "rows": sorted(rows, key=lambda row: row["destination"])}
    output = args.output or study / "top-row-reach.json"
    output.write_text(json.dumps(evidence, indent=2) + "\n")
