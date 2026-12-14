"""Whitelist counts from private command reports. Excludes paths, scans and trajectories."""

import argparse
import json
from collections import Counter
from pathlib import Path


def counts(records):
    accepted = []
    for profile in ("parts", "fine"):
        pool = [r for r in records if r["profile"] == profile]
        good = {(r["case"], r["id"]) for r in pool if r["passed"]}
        accepted.append(good)
    assert len(records) == 2 * len({(r["case"], r["id"]) for r in records})
    return [
        len(records) // 2,
        len(accepted[0]),
        len(accepted[1]),
        len(accepted[0] & accepted[1]),
    ]


def report(main, pinch, phase):
    groups = {}
    source = {}
    versions = set()
    for d, method, families in (
        (
            main,
            "broad",
            ["part1", "part2", "part3", "section-1", "section-2", "section-3"],
        ),
        (pinch, "inverse", ["part3", "section-3"]),
    ):
        groups[method] = {}
        for pid in families:
            lib = json.loads((d / (pid + ".json")).read_text())
            report = json.loads((d / (pid + "_trials.json")).read_text())
            assert report["key"] == lib["artifact_key"]
            source[method] = lib["source_sha256"]
            if method == "inverse":
                source[method]["grasp_pinch.py"] = lib["settings"]["optimizer_sha256"]
            versions.add(lib["mujoco"])
            tested = report["tests"]
            full = [r for r in tested if r["case"] == "nominal"]
            stress = [r for r in tested if r["case"] not in ("nominal", "short")]
            short = [r for r in tested if r["case"] == "short"]
            failures = Counter(k for r in full for k in r["failure"])
            groups[method][pid] = {
                "sampled": lib["count"],
                "opposed": lib["screened"],
                "short": counts(short),
                "full": counts(full),
                "stress": counts(stress),
                "full_failure_flags": dict(sorted(failures.items())),
            }
    return {
        "series": phase,
        "engine": "native MuJoCo CPU",
        "versions": sorted(versions),
        "code_sha256": source,
        "count_order": [
            "tested_per_profile",
            "standard_pass",
            "fine_pass",
            "pass_both",
        ],
        "results": groups,
        "transfer_approvals": 0,
        "scope": "Isolated controlled hand fixture. Short may remain supported. Stress uses selected commands. No independently sampled transfer rates.",
    }


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("series", choices=["local_v2", "workstation_repro", "repeat"])
    parser.add_argument("main", type=Path)
    parser.add_argument("pinch", type=Path)
    args = parser.parse_args()
    print(json.dumps(report(args.main, args.pinch, args.series), indent=2))
