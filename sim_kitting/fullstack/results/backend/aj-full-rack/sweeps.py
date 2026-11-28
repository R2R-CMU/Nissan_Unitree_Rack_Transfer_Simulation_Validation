"""Recompute historical complete independent-cell sweeps from individual physics scores."""
from collections import defaultdict
from hashlib import sha256
import json
from pathlib import Path
from statistics import median
def scene_seed(block, source):
    stamp = f"reel-to-real/onboard/{block}/S{source:02d}".encode()
    return int.from_bytes(sha256(stamp).digest()[:4], "big")

root = Path("sim_kitting/fullstack/results/onboard")
groups = defaultdict(list)
for score_path in root.glob("*/onboard-score.json"):
    score = json.loads(score_path.read_text())
    if score.get("kind") != "lane" or score["requested"] != 1 or score["attempted"] != 1:
        continue
    fingerprint = sha256(json.dumps(score["provenance"]["code_sha256"],sort_keys=True).encode()).hexdigest()
    groups[score["cohort"], score["profile"], fingerprint].append(score)

protocols = {
    "baseline-a": ((83017,), False),
    "exposure-c": ((83017,), False),
    "rack-b": ((83017, 96431), False),
    "inspection-d": ((240613,), True),
    "insertion-e": ((240613, 915047), True),
    "receiver-l": ((240613,), True)
}
reports = []
unmapped = []
for (cohort, profile, fingerprint), trials in sorted(groups.items()):
    if {s["by_order"][0]["source"] for s in trials} != set(range(1,16)):
        continue
    if cohort not in protocols:
        unmapped.append([cohort, profile, fingerprint, len(trials)])
        continue
    blocks, cell_specific = protocols[cohort]
    for block in blocks:
        cases = {}
        for s in trials:
            order = s["by_order"][0]
            cell = order["source"]
            if s["seed"] != (scene_seed(block,cell) if cell_specific else block):
                continue
            assert cell not in cases, (cohort, profile, block, cell)
            cases[cell] = {"source": cell, "destination": order["destination"], "family": order["family"],
                           "run": s["run_id"], "seed": s["seed"], "physical_seat": order["accepted"],
                           "completed_without_help": bool(order["accepted"] and not order["operator_intervention"] and not order["drop"]),
                           "drop": order["drop"], "help": order["operator_intervention"],
                           "time": order["cycle_seconds"], "stop": order["stop"],
                           "audit_passed": s["provenance"]["audit_passed"],
                           "start_xy_yaw": [*s.get("initial_pose",{}).get("robot",{}).get("offset_xy_m",[None,None]), s.get("initial_pose",{}).get("robot",{}).get("yaw_deg")]}
        if set(cases) != set(range(1,16)):
            continue
        rows = sorted(cases.values(), key=lambda x:x["source"])
        successes = [r for r in rows if r["completed_without_help"]]
        assert len({r["family"] for r in rows}) == 3
        reports.append({"cohort":cohort,"profile":profile,"seed_block":block,"lane_specific_seeds":cell_specific,
                        "unique_robot_starts":len({tuple(r["start_xy_yaw"]) for r in rows}),
                        "source_fingerprint":fingerprint, "audit_passed":all(r["audit_passed"] for r in rows),
                        "attempted":len(rows),"physical_seats":sum(r["physical_seat"] for r in rows),
                        "completed_without_help":len(successes), "drops":sum(r["drop"] for r in rows),
                        "help":sum(r["help"] for r in rows), "median_seconds_unaided":median(r["time"] for r in successes) if successes else None,
                        "cells_unaided":[r["source"] for r in successes],"cases":rows})
print(json.dumps({"definition":"15 independent freshly initialized single-cell work orders, one for each source S01–S15; includes all three families. Each row comes from actual terminal score; group constrained to one cohort, camera mode, source fingerprint and whole seed block.",
                  "groups_searched":len(groups),"single_cell_scores_searched":sum(map(len,groups.values())),
                  "sweeps":reports,"unknown_complete_groups":unmapped},indent=2))
