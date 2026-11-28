"""Check that decoded video changes the executed job and physically deposited part."""

import argparse
from itertools import product
import json
from pathlib import Path
import tempfile
import numpy as np

from .compile_video import compile_clips, digest
from .fixture import COLORS, EXAMPLES, make_clip
from ..kitting_sim import KittingSim

HERE = Path(__file__).parent
RESULTS = HERE / "results"


def replay(move, seed):
    sim = KittingSim(seed=seed, workcell="industrial", **move)
    try:
        sim.command("start")
        lifted = False
        for _ in range(700):
            snap = sim.step(0.05)
            state = sim.truth()
            lifted |= state["part_xyz"][2] > state["source_xyz"][2] + 0.07
            if snap["status"] != "running":
                break
        sim.step(0.3)
        state = sim.truth()
        error = float(
            np.linalg.norm(np.subtract(state["part_xyz"], state["target_xyz"]))
        )
        passed = bool(
            snap["status"] == "completed"
            and lifted
            and error <= 0.05
            and state["released"]
            and state["part_speed"] < 0.02
        )
        return {
            **move,
            "seed": seed,
            "status": snap["status"],
            "lift_observed": bool(lifted),
            "released": bool(state["released"]),
            "destination_xyz_m": state["target_xyz"],
            "part_xyz_m": state["part_xyz"],
            "error_mm": round(1000 * error, 2),
            "cycle_seconds": snap["cycle_time_s"],
            "passed": passed,
        }
    finally:
        sim.close()


def run(human_video=None):
    config = EXAMPLES / "fixture_camera.json"
    fixture_clips = [EXAMPLES / (p + ".mp4") for p in COLORS]
    recipe = compile_clips(fixture_clips, config, "synthetic_fixture")
    assert recipe == json.loads((EXAMPLES / "three_part_job.json").read_text())
    with tempfile.TemporaryDirectory() as tmp:
        clip = Path(tmp) / "teaching.mp4"
        recognized = 0
        for part, src, dst in product(COLORS, range(3), range(3)):
            make_clip(clip, part, src, dst)
            got = compile_clips([clip], config, "synthetic_fixture")["moves"][0]
            assert got == {"part_type": part, "source_slot": src, "target_slot": dst}, (
                part,
                src,
                dst,
                got,
            )
            recognized += 1
        make_clip(clip, "air_duct", 1, 2, incomplete=True)
        try:
            compile_clips([clip], config)
        except ValueError:
            partial_rejected = True
        else:
            raise AssertionError("A partial transfer was accepted")
        endpoint_check = []
        for dest in (0, 2):
            make_clip(clip, "air_duct", 1, dest)
            job = compile_clips([clip], config, "synthetic_fixture")
            run_result = replay(job["moves"][0], 715)
            endpoint_check.append({"video_sha256": digest(clip), **run_result})
        separation = np.linalg.norm(
            np.subtract(
                endpoint_check[0]["part_xyz_m"], endpoint_check[1]["part_xyz_m"]
            )
        )
        assert all(r["passed"] for r in endpoint_check) and separation > 0.3
    independent_replays = [
        replay(move, 900 + i) for i, move in enumerate(recipe["moves"])
    ]
    result = {
        "workcell": "industrial",
        "scope": "Video specifies the order and rack slots. The fixed robot skill supplies the arm and hand motion.",
        "synthetic_fixture": {
            "slot_color_cases": 27,
            "correctly_decoded": recognized,
            "partial_transfer_rejected": partial_rejected,
            "destination_counterfactual": endpoint_check,
            "final_separation_m": round(separation, 4),
            "three_move_recipe_individual_replays": independent_replays,
        },
        "learned_motion_training_episodes": 0,
        "teleoperation_episodes": 0,
    }
    human_job_path = RESULTS / "tabletop_job.json"
    if human_video:
        human_job = compile_clips(
            [human_video], EXAMPLES / "tabletop_camera.json", "human_tabletop"
        )
        if human_job != json.loads(human_job_path.read_text()):
            raise ValueError("Unexpected human clip or calibration")
    else:
        human_job = json.loads(human_job_path.read_text())
    result["human_tabletop"] = {
        "calibration": "Manually defined zones and red object color for this clip",
        "source": "100 Days of Hands, puzzle_6OGe2Zfy6Jk_122_132.mp4. A person handles and sets down a red toy piece.",
        "mapping": "Upper and lower table regions map to the middle source and target slots. The red object stands in for the A-pillar trim.",
        "provenance": human_job["provenance"],
        "physical_replay": replay(human_job["moves"][0], 636),
    }
    assert (
        all(r["passed"] for r in independent_replays)
        and result["human_tabletop"]["physical_replay"]["passed"]
    )
    RESULTS.mkdir(exist_ok=True)
    (RESULTS / "video_job_result.json").write_text(json.dumps(result, indent=2) + "\n")
    return result


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument(
        "--human-video",
        type=Path,
        help="Original 100DOH clip for optional re-decoding and provenance check",
    )
    args = p.parse_args()
    evidence = run(args.human_video)
    print(
        f"Passed all {evidence['synthetic_fixture']['correctly_decoded']} camera/slot cases and the physical replays."
    )
