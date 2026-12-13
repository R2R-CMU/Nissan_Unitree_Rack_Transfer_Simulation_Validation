"""Check nonadjacent limb envelopes against the recorded physical G1 trajectory."""

import argparse
import json
from pathlib import Path

import mujoco
import numpy as np

from .blender_model import recorded_model


def run(scene, trace, output):
    model = recorded_model(scene)
    data = mujoco.MjData(model)
    groups = {
        "trunk": {"torso_link", "pelvis"},
        "left_thigh": {"left_hip_roll_link", "left_hip_yaw_link", "left_knee_link"},
        "right_thigh": {"right_hip_roll_link", "right_hip_yaw_link", "right_knee_link"},
    }
    for side in ("right", "left"):
        groups[side + "_forearm"] = {
            side + "_elbow_link",
            side + "_wrist_roll_link",
            side + "_wrist_pitch_link",
            side + "_wrist_yaw_link",
        }
        groups[side + "_hand"] = {
            model.body(i).name
            for i in range(model.nbody)
            if model.body(i).name.startswith(side + "_hand_")
        }
    geometry = {
        group: [
            i
            for i in range(model.ngeom)
            if model.body(int(model.geom_bodyid[i])).name in bodies
            and model.geom_contype[i] != 0
        ]
        for group, bodies in groups.items()
    }
    pairs = [
        (a, b)
        for a in ("right_forearm", "right_hand", "left_forearm", "left_hand")
        for b in ("trunk", "left_thigh", "right_thigh")
    ]
    pairs.extend(
        (a, b)
        for a in ("right_forearm", "right_hand")
        for b in ("left_forearm", "left_hand")
    )
    tests = {k: [(i, j) for i in geometry[k[0]] for j in geometry[k[1]]] for k in pairs}
    report = {}
    with np.load(trace, allow_pickle=False) as frames:
        sample = np.arange(0, len(frames["time"]), 5)
        poses = frames["qpos"][sample]
        times = frames["time"][sample]
        phases = frames["phase"][sample]
    for k in tests:
        report[k] = {"minimum_signed_distance_m": 0.10, "overlap_samples": 0}
    for t, q, phase in zip(times, poses, phases):
        data.qpos[:] = q
        mujoco.mj_kinematics(model, data)
        for k, geoms in tests.items():
            row = report[k]
            best = 0.10
            for a, b in geoms:
                # Conservative bounding-sphere disjointness rejects distant mesh pairs.
                if (
                    np.linalg.norm(data.geom_xpos[a] - data.geom_xpos[b])
                    > model.geom_rbound[a] + model.geom_rbound[b] + best
                ):
                    continue
                best = min(best, mujoco.mj_geomDistance(model, data, a, b, 0.10, None))
            if best < row["minimum_signed_distance_m"]:
                row.update(
                    minimum_signed_distance_m=float(best),
                    time_s=float(t),
                    phase=str(phase),
                )
            row["overlap_samples"] += int(best < -0.0001)
    result = {
        "sample_count": len(times),
        "sample_period_s": 0.10,
        "pair_groups": {" / ".join(k): v for k, v in report.items()},
        "interpretation": "Signed distances from vendor collision envelopes on replayed poses. Distances above 10 cm are truncated. Adjacent links and fingers on the same hand are excluded.",
    }
    Path(output).write_text(json.dumps(result, indent=2) + "\n")
    return result


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    for key in ("scene", "trace", "out"):
        cli.add_argument("--" + key, required=True, type=Path)
    args = cli.parse_args()
    run(args.scene, args.trace, args.out)
