"""Index measured stocked-rack experiments; retain the number of unattempted orders."""

import argparse
import json
from pathlib import Path


def describe(path):
    job = json.loads(path.read_text())
    hardware = job["physics"]
    gait = job["controller"]
    contacts = hardware.get("physical_contact_audit", {})
    hand = hardware.get("hand_contact_audit")
    contact_hz = hardware.get("torque_hz", 500) if hand else None
    points = contacts.get("per_workpiece_samples", {})
    collision = contacts.get("robot_fixture_peak_normal_n", {})
    transfers = job["transfers"]
    return {
        "run": path.parent.name,
        "summary": str(path.relative_to(path.parents[1])),
        "source_cells": job["source_cells"],
        "destination_cells": job["target_cells"],
        "stocked": len(job["inventory"]["parts"]),
        "requested": job["orders_requested"],
        "attempted": len(transfers),
        "placed": job["completed"],
        "correct_slots_at_end": job["correctly_occupied_targets"],
        "unattempted": job["orders_requested"] - len(transfers),
        "seed": job["seed"],
        "status": job["status"],
        "end_phase": job["final_phase"],
        "all_orders_passed": job["success"],
        "false_completions_rejected": sum(
            t["status"] == "complete" and not t["success"] for t in transfers
        ),
        "parts_with_floor_contact_at_50hz": sorted(
            k for k, v in points.items() if v["floor"]
        ),
        "operator_handoff": job["status"] == "operator_required",
        "sim_seconds": job["t"],
        "verified_placement_errors_mm": [
            round(t["error_m"] * 1000, 1) for t in transfers if t["success"]
        ],
        "peak_robot_fixture_point_normal_n": round(
            max(collision.values(), default=0.0), 2
        ),
        "gait": gait["gait"],
        "planner_calls": gait.get("sonic_planner_calls", 0),
        "tracker_calls": gait.get("sonic_tracker_calls", 0),
        "camera_fixes": job.get("optical_fixes", 0),
        "physics": hardware.get("integrator_api", hardware["backend"]),
        "device": hardware.get("device_name", hardware.get("device")),
        "physics_steps": hardware.get("steps"),
        "arm_body_contact": gait.get("arm_body_contact_enabled", False),
        "hand_contact_audit_hz": contact_hz,
        "left_hand_contact_seen": hand["left_contact_seen"] if hand else None,
        "left_hand_contact_at_500hz": hand["left_contact_seen"]
        if contact_hz == 500
        else None,
        "warm_loop_realtime_factor": job.get("warm_loop_realtime_factor"),
        "gpu_right_hand_loaded_pieces": [
            k for k, v in hand["parts"].items() if v["right_contact_point_samples"]
        ]
        if hand
        else None,
        "worlds": job["full_physics_worlds"],
        "world_resets": job["physics_resets"],
        "wall_seconds": job["wall_seconds"],
        "trace_sha256": job["trajectory_sha256"],
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path)
    args = parser.parse_args()
    rows = [describe(path) for path in sorted(args.directory.glob("*/summary.json"))]
    result = {
        "units": "Distances in mm and forces in newtons where labeled.",
        "reading": "Requested orders can remain unattempted when the physical run requests an operator, drops a part or fails a geometric acceptance check. The hand-contact frequency is recorded per run; a null audit frequency means that the run predates the device contact instrument.",
        "runs": rows,
    }
    (args.directory / "index.json").write_text(json.dumps(result, indent=2) + "\n")
    for row in rows:
        print(row["run"], f"{row['placed']}/{row['requested']}", row["end_phase"])


if __name__ == "__main__":
    main()
