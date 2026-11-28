"""Aggregate paired runs and their archived contact/vision evidence."""

import json, sys
from pathlib import Path

base = Path(sys.argv[1])
rows = []
for path in sorted(base.glob("*/summary.json")):
    d = json.loads(path.read_text())
    if not d.get("transfers"):
        row = {
            "seed": d["requested_seed"],
            "variant": d["variant"],
            "status": "horizon_exceeded" if d["status"] == "running" else d["status"],
            "final_phase": d["final_phase"],
            "success": False,
            "sim_seconds": d["t"],
            "is_seated": False if d["verified_upright_targets"] == 0 else None,
            "drop": None,
            "operator": None,
            "trajectory_sha256": d["trajectory_sha256"],
            "phases": d["events"],
            "note": "No completed transfer before the independent time limit.",
        }
        rows.append(row)
        print(row["seed"], row["variant"], row["status"], row["sim_seconds"])
        continue
    t = d["transfers"][0]
    f = d.get("events", [])
    tests = path.parent / "mouth-optics.json"
    obs = json.loads(tests.read_text()) if tests.is_file() else []
    contacts = [
        v for v in t["peak_single_contact_forces"] if "target_cell" in v["fixture"]
    ]
    p = t.get("pocket_passage", t.get("rack_passage", t.get("passage", {})))
    row = {
        "seed": d["requested_seed"],
        "variant": d["variant"],
        "final_phase": d["final_phase"],
        "status": d["status"],
        "success": bool(d["success"]),
        "sim_seconds": float(d["t"]),
        "is_seated": bool(t.get("target_shelf_contact", False)),
        "drop": t["part_dropped"],
        "operator": t.get("operator_request"),
        "final_error_m": t["error_m"],
        "target_wall_forces": contacts,
        "phases": [
            e for e in f if "phase" in e or "operator_requested" == e.get("event")
        ],
        "physical_passage": p,
        "vision_updates": len(obs),
        "encoder_propagations": sum(
            x.get("camera") == "encoder propagation" for x in obs
        ),
        "part_pose_fits": sum(
            x.get("camera") in ("g1_head_rgb", "grasp_face_depth") for x in obs
        ),
        "alignment_frames_passing": sum(x.get("advance", False) for x in obs),
        "trajectory_sha256": d["trajectory_sha256"],
    }
    rows.append(row)
    if obs:
        a = [
            x["angle_deg"]
            for x in obs
            if x.get("angle_deg") is not None
            and x.get("camera") in ("g1_head_rgb", "grasp_face_depth")
        ]
        row["angle_range_deg"] = [min(a), max(a)] if a else None
    print(
        row["seed"],
        row["variant"],
        row["final_phase"],
        row["sim_seconds"],
        row["drop"],
        row["operator"],
        "forces",
        [(e["fixture"], round(e["force_n"], 1)) for e in contacts],
        str(row.get("angle_range_deg")),
        row["part_pose_fits"],
        row["vision_updates"],
    )
(base / "paired-outcomes.json").write_text(json.dumps(rows, indent=2))
