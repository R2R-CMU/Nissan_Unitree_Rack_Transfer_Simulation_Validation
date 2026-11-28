#!/usr/bin/env python3
"""Re-run the industrial acceptance suite, stress cases, control/API tests and report."""
import argparse
import json
from pathlib import Path
import subprocess
import sys

HERE=Path(__file__).resolve().parent


def main():
    parse=argparse.ArgumentParser(description=__doc__)
    parse.add_argument("--workers",type=int,default=4)
    parse.add_argument("--suite",default="industrial-02",help="Reusing a label reproduces the exact pose seeds.")
    parse.add_argument("--strict",action="store_true",help="Exit nonzero if an applicable numerical simulation requirement misses.")
    args=parse.parse_args()
    if args.workers<1:
        parse.error("--workers must be positive")
    checks=[["evaluate.py","--workcell","industrial","--suite",args.suite,"--workers",str(args.workers)],
            ["evaluate.py","--workcell","open_tote","--suite","tote-02","--workers",str(args.workers),"--output",str(HERE/"results/open_tote/summary.json")],
            ["evaluate.py","--workcell","industrial","--suite","walking-02","--locomotion","coupled","--nominal-only","--workers",str(args.workers),"--output",str(HERE/"results/walking/summary.json")],
            ["control_checks.py"],["control_checks.py","--workcell","open_tote","--output",str(HERE/"results/open_tote/control.json")],
            ["brake_diagnostics.py"],["http_checks.py"],["sanity_checks.py"],["sanity_checks.py","--workcell","open_tote"],["stress_checks.py"],
            ["compute_profile.py"],["publish.py"]]
    for script,*options in checks:
        subprocess.run([sys.executable,str(HERE/script),*options],cwd=HERE.parent.parent,check=True)
    results=HERE/"results"
    nominal=json.loads((results/"summary.json").read_text())["summary"]
    control=json.loads((results/"control.json").read_text())
    api=json.loads((results/"http.json").read_text())
    steps=api["samples"]
    control_ok=lambda trial: trial["ack_state_matches"] and trial["ack_wall_s"]<=2 and trial["correct_within_2s"]
    checks={
        "first_grasp":nominal["nominal_first_grasp"]["fraction"]>=.9,
        "pose":nominal["pose_within_tolerance"]["fraction"]>=.9,
        "all_placed":nominal["placements_within_50mm"]["fraction"]==1,
        "fault_detection":nominal["induced_followed_by_detection"]["passed"]==20 and nominal["nominal_unconfirmed_alarm"]["fraction"]<=.05,
        "retry":nominal["recoverable_grasp_retry_within_5s"]["fraction"]>=.9,
        "per_type_transfer":all(v["fraction"]>=.9 for v in nominal["nominal_per_part"].values()),
        "actuate_start_stop":all(sum(control_ok(r) for r in steps if r["action"]==action)>=.9*sum(r["action"]==action for r in steps) for action in ("start","stop")),
        "published_status":sum(r["correct_within_2s"] for r in steps+api["autonomous_endpoints"])>=.9*(len(steps)+len(api["autonomous_endpoints"])),
        "physical_emergency_stop":control["estop"]["within_0_5s"]==control["planned_trials_per_command"],
    }
    missed=[k for k,v in checks.items() if not v]
    print("Numerical simulator checks missed:",", ".join(missed) if missed else "none")
    print("Read the requirements matrix for open factory and human-data checks:",HERE/"RESULTS.md")
    return 2 if args.strict and missed else 0


if __name__=="__main__":
    raise SystemExit(main())
