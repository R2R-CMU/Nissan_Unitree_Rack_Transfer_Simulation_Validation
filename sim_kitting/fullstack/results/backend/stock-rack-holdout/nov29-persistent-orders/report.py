"""Check the full shipment traces after execution, then publish per-attempt and per-order results."""
from collections import Counter
from hashlib import sha256
import importlib.util
import json
from pathlib import Path
import sys

import mujoco
import numpy as np

study = Path(__file__).resolve().parent
sys.path.insert(0, str(study.parent / "nov29-no-part-tags"))
import trial
spec = importlib.util.spec_from_file_location("layout", study.parent / "nov29-tag-layout/verify_layout.py")
layout = importlib.util.module_from_spec(spec)
spec.loader.exec_module(layout)
drop_spec = importlib.util.spec_from_file_location("drop_audit", study.parents[3] / "onboard_drop_audit.py")
drop_audit = importlib.util.module_from_spec(drop_spec)
drop_spec.loader.exec_module(drop_audit)

def read(path):
    return json.loads(path.read_text())

def file_sha(path):
    digest = sha256()
    with path.open("rb") as source:
        for block in iter(lambda: source.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()

plan = read(study / "protocol.json")
routes = list(zip(plan["source_order"], plan["destinations"]))
assert len(routes) == len(set(plan["source_order"])) == len(set(plan["destinations"])) == 15

def inspect_run(seed, count):
    name = plan["layouts"][str(count)]
    folder = trial.runs / f"{name}-{seed}-head-rgbd-shipment"
    score = read(folder / "onboard-score.json")
    replay = read(folder / "sensor-replay.json")
    videos = read(study / (folder.name + "-views.json"))
    sensors = read(folder / "sensors/exposures.json")
    provenance = score["provenance"]
    rows = score["by_order"]
    assert [(r["source"], r["destination"]) for r in rows] == routes
    assert score["kind"] == "shipment" and score["requested"] == 15 and score["seed"] == seed
    assert provenance["audit_passed"] and provenance["physics_resets"] == 0
    assert provenance["vision"]["gait"] == "sonic-aisle"
    assert all(s["camera"] == "head" and "depth" in s for s in sensors)
    assert replay["passed"] and replay["max_command_delta"] == 0 and replay["checked_exposures"] == len(sensors)
    assert replay["robot_bus_sha256"] == file_sha(folder / "robot-bus.npz") == provenance["robot_bus_sha256"]
    assert videos["trajectory_sha256"] == file_sha(folder / "trajectory.npz") == provenance["trajectory_sha256"]
    assert len(videos["views"]) == 8 and all(v["http"] == 206 and v["near_end_frame_decoded"] for v in videos["views"].values())
    xml = folder / "scene.xml"
    ids = layout.count(xml)
    assert len(ids) == count
    model = mujoco.MjModel.from_xml_path(str(xml))
    with np.load(folder / "trajectory.npz", allow_pickle=False) as data:
        trace = {k: data[k] for k in ("time", "order_index", "qpos", "phase")}
    clock = trace["time"]
    assert abs(clock[-1] - score["sim_seconds"]) < .001 and np.all(np.diff(clock) > 0)
    indices = trace["order_index"]
    assert np.all(np.isin(np.diff(indices), [0, 1])) and int(indices[0]) == 0
    attempted = int(indices[-1]) + 1
    assert attempted == score["attempted"] == sum(bool(r["attempted"]) for r in rows)
    assert sum(bool(r["accepted"]) and not r["operator_intervention"] for r in rows) == score["completed_without_help"]
    checks = []
    for i, row in enumerate(rows[:attempted]):
        event = drop_audit.first_drop(model, trace, i, row["source"])
        checks.append({"source": row["source"], "independent_drop_event": event})
        # A later floor contact can invalidate an earlier placement. The score
        # uses contacts for the entire shipment; this event search covers the active order.
        if event:
            assert row["drop"]
        if row["accepted"]:
            assert row["physically_released"] and row["in_assigned_pocket"] and row["rest_speed_m_s"] < .025
    return dict(run=folder.name, seed=seed, tags=count, layout_counts=dict(Counter(layout.category(i) for i in ids)),
                fixed_ids=sorted(i for i in ids if i < 400), physical=layout.physics_signature(xml),
                initial_pose=score["initial_pose"], policy_hashes=provenance["code_sha256"],
                time_s=score["sim_seconds"], measured_wall_s=score["wall_seconds"],
                attempted=attempted, placed=score["completed_without_help"], drops=score["drops"],
                interventions=score["operator_interventions"], unattempted=15-attempted, stop=score["stop"],
                rows=rows, independent_checks=checks, hardware=score["hardware"],
                training_episodes=score["training_episodes"], replay_ticks=replay["ticks"],
                sensor_exposures=len(sensors), videos=videos["views"])

pairs = []
for seed in plan["seeds"]:
    tagged, fixed = [inspect_run(seed, n) for n in (94, 49)]
    for key in ("physical", "initial_pose", "fixed_ids"):
        assert tagged[key] == fixed[key]
    changed = {name for name in tagged["policy_hashes"] if tagged["policy_hashes"][name] != fixed["policy_hashes"][name]}
    assert changed == {"onboard_labels.py"}
    pairs.append([tagged, fixed])

def watch(row, camera):
    return f"http://100.122.29.80:8770/history?run={row['run']}&camera={camera}"

lines = ["# Can the G1 finish a continuous 15-part rack order?", "",
         "The team station ran two newly drawn starts on each tag layout. Each order starts with all 15 physical parts in the source rack. The first move is S08 to D08, followed by S09 to D09. The robot keeps its position and each part stays where the robot leaves it. A request for help ends the order.", "",
         "| Start | Tags | Placed unaided | Attempted | Left unattempted | Sim time to stop | Recordings |",
         "|---|---:|---:|---:|---:|---:|---|"]
for seed_pair in pairs:
    for row in seed_pair:
        lines.append(f"| {row['seed']} | {row['tags']} | {row['placed']} | {row['attempted']}/15 | {row['unattempted']} | {row['time_s']:.2f} s | [Robot view]({watch(row,'policy-head')}) · [Hand close-up]({watch(row,'grip')}) |")

lines += ["", "## Nissan measures", "",
          "| Layout | Completed shipments | Unaided placements / attempted parts | Drops / attempted parts | Help / attempted parts | Failed attempt times |",
          "|---|---:|---:|---:|---:|---|"]
for column, count in enumerate((94,49)):
    arm = [pair[column] for pair in pairs]
    attempted = sum(r["attempted"] for r in arm)
    failures = [f"{r['cycle_seconds']:.2f} s" for shipment in arm for r in shipment["rows"] if r["attempted"] and r["operator_intervention"]]
    aggregates = [sum(r[key] for r in arm) for key in ("placed","drops","interventions")]
    values = " | ".join(f"{n}/{attempted}" for n in aggregates)
    lines.append(f"| {count} tags | {sum(r['placed']==15 for r in arm)}/2 | {values} | {', '.join(failures) or 'None'} |")

lines += ["", "## What happened at each cell", ""]
for pair in pairs:
    for row in pair:
        attempts = [r for r in row["rows"] if r["attempted"]]
        details = [f"S{r['source']:02d} → D{r['destination']:02d} {r['stop'].replace('_',' ')} ({r['cycle_seconds']:.2f} s)" for r in attempts]
        lines.append(f"- Start {row['seed']}, {row['tags']} tags. " + ". ".join(details) + ".")
    for a,b in zip(pair[0]["rows"], pair[1]["rows"]):
        if a["accepted"] and b["accepted"]:
            lines.append(f"- Matched successful transfer to D{a['destination']:02d}. {a['cycle_seconds']:.2f} s with part tags and {b['cycle_seconds']:.2f} s without them.")
lines += ["", "## Why the first tagged run stalled", ""]
contacts = read(study / "second-contacts.json")
nav = read(study / "second-approach.json")
assert contacts["run"] == nav["run"] == pairs[0][0]["run"]
obs = [s for s in nav["samples"] if 60 <= s["time"] <= 130]
collision = next(c for c in contacts["contacts"] if c["robot_link"] == "right_wrist_yaw_link" and c["foreign_geom"] == "source_cell04_shelf")
lines += [f"The G1 placed the B-pillar in D08 and returned for the hatch trim in S09. In a post-run physics reconstruction, the right wrist housing touched the shelf above S09 in {collision['frames']} of {contacts['frames']:,} source-entry samples. From 60 to 130 seconds the controller had a route in {sum(s['route_available'] for s in obs)}/{len(obs)} estimates, and its last visual position fix was a median {np.median([s['last_fix_age'] for s in obs]):.2f} s old. The wrist was hitting the shelf while the robot continued commanding forward motion. The 120-second timeout ended the attempt.", "",
          f"Across the wrist pitch and yaw housings, all {contacts['wrist_to_overhead_shelf_by_dominant_normal_axis']['front/back']} sampled contact frames had a normal pointing along the direction of entry. The collision was against the edge facing the robot.", "",
          f"[Watch the hand at 60 seconds]({watch(pairs[0][0], 'grip')}&time=60) · [Robot's position estimates](second-approach.json) · [Wrist and shelf contacts](second-contacts.json)"]
for label, cohort in [("original approach","stock-tags94-ba"), ("lower approach","stock-hatch-approach-bh")]:
    angles = read(study / f"pitch-{cohort}.json")["angles"]
    tested = sum(a["tested_samples"] for a in angles)
    passed = sum(a["clear_samples"] for a in angles)
    lines += ["", f"With the {label}, {passed}/{tested} tested wrist-pitch and starting-posture combinations cleared the rack and stock at all nine positions on a straight approach. The offline check held the shoulder, elbow and fingers at their recorded angles while sweeping wrist pitch within its limits. It does not determine whether a coordinated arm motion fits. [Pitch measurements](pitch-{cohort}.json)"]
arms = [r for pair in pairs for r in pair]
assert all(sum(row["training_episodes"].values()) == 0 for row in arms)
assert all("14900K" in row["hardware"]["inference_device"] and "5090" in row["hardware"]["physics_device"] for row in arms)
p95 = [row["hardware"]["policy_update_ms"]["p95"] for row in arms]
lines += ["", "## Output before the request for help", ""]
for col, count in enumerate((94,49)):
    arm = [pair[col] for pair in pairs]
    placed = sum(s["placed"] for s in arm)
    elapsed = sum(s["time_s"] for s in arm)
    lines.append(f"- {count} tags. {placed} verified placements in {elapsed:.2f} simulated seconds across both orders ({60*placed/elapsed:.2f} parts per simulated minute). Operator recovery and restart time are excluded.")
lines += ["", f"One head RGB-D camera, joint encoders and an IMU fed the controller. Both layouts used 49 fixed AprilTag 36h11 markers. The 94-tag layout also had 45 part tags. Both kept painted part features. MuJoCo Warp and camera rendering ran on the RTX 5090. The i9-14900K ran the policy and vision, with per-run 95th-percentile policy-update times of {min(p95):.1f}–{max(p95):.1f} ms. Human-video, teleoperation and simulation training episodes were all zero.",
          "", f"Sensor-only replay reproduced {sum(r['replay_ticks'] for r in arms):,} motor updates from {sum(r['sensor_exposures'] for r in arms):,} head exposures. All 32 recordings played to the end. Unattempted parts do not enter the drop or intervention rates. Two starts on proxy factory racks give limited evidence about repeatability. The team has no measured Nissan geometry or timed operator video for this test.",
          "", "[Team station with all four shipments](http://100.122.29.80:8770/onboard?tags=94-49#shipments) · [Predeclared test](protocol.json) · [Measurements and recording hashes](results.json) · [Independent single-part results](../nov29-no-part-tags/all-cells/README.md)"]
if (study / "shipment-frames.jpg").is_file():
    lines += ["", "![The G1 places the B-pillar, then approaches the hatch trim in the next source cell.](shipment-frames.jpg)"]
(study / "results.json").write_text(json.dumps({"pairs": pairs}, indent=2) + "\n")
(study / "README.md").write_text("\n".join(lines) + "\n")
