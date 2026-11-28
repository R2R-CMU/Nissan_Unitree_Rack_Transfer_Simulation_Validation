"""Compare a single color camera with the existing depth trials on the same three starts."""
import json
from pathlib import Path
import subprocess
import sys
import time

from sim_kitting.fullstack.onboard_campaign import frozen_revision, run_in_slot
from sim_kitting.fullstack.onboard_trials import HERE, fingerprints


ROOT = HERE / "results/onboard"
STUDY = HERE / "results/backend/stock-rack-holdout"
COHORT = "stock-head-color-ap1"
SOURCES = (4, 2, 3)


def read_json(path):
    return json.loads(path.read_text())


def run():
    plan = read_json(STUDY / "protocol.json")
    audit = read_json(HERE / "results/onboard-audit.json")
    assert audit["passed"] and audit["source_hashes"] == fingerprints()
    frozen_revision(ROOT, COHORT)
    scores = []
    for source in SOURCES:
        seed = next(row["seed"] for row in plan["trials"] if row["source"] == source)
        control = ROOT / f"{plan['cohort']}-{seed}-head-rgbd-s{source:02d}"
        case = ROOT / f"{COHORT}-{seed}-head-rgb-s{source:02d}"
        reference = read_json(control / "onboard-score.json")
        while (ROOT / ".station.json").exists() and read_json(ROOT / ".station.json").get("status") in ("queued", "running", "rendering"):
            time.sleep(2)
        run_in_slot(case, "head-rgb", seed, source, COHORT, 1)
        measured = read_json(case / "onboard-score.json")
        assert measured["profile"] == "head-rgb" and measured["seed"] == seed
        assert measured["provenance"]["audit_passed"]
        assert measured["provenance"]["code_sha256"] == reference["provenance"]["code_sha256"]
        assert measured["initial_pose"] == reference["initial_pose"]
        assert (case / "scene.xml").read_bytes() == (control / "scene.xml").read_bytes()
        assert not measured["provenance"]["vision"]["camera_captures"].get("wrist", 0)
        assert measured["provenance"]["vision"]["camera_captures"]["head"] > 0
        if not (case / "sensor-replay.json").exists():
            subprocess.run([sys.executable, "-m", "sim_kitting.fullstack.onboard_replay", str(case)], check=True)
        replay = read_json(case / "sensor-replay.json")
        assert replay["passed"] and replay["max_command_delta"] == 0
        pair = {"seed": seed, "source": source, "replayed_color_updates": replay["ticks"]}
        for score in (reference, measured):
            order = score["by_order"][0]
            pair[score["profile"]] = {
                "run": score["run_id"], "part": order["family"], "destination": order["destination"],
                "placed_unaided": score["completed_without_help"], "dropped": order["drop"],
                "needed_help": order["operator_intervention"], "stop": order["stop"],
                "sim_seconds": score["sim_seconds"], "lift_m": order["lift_m"],
                "cycle_seconds": order["cycle_seconds"] if score["completed_without_help"] else None,
            }
        scores.append(pair)
        output = STUDY / "matched-head-depth.json"
        temporary = output.with_suffix(".pending")
        temporary.write_text(json.dumps({"planned_sources": SOURCES, "pairs": scores}, indent=2) + "\n")
        temporary.replace(output)
        print(json.dumps(pair), flush=True)


if __name__ == "__main__":
    run()
