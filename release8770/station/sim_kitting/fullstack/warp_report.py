"""Publish the physical rack trials with the exact gait, sensor and hardware configuration."""

import json
from collections import Counter
from pathlib import Path

ROOT = Path(__file__).parent
RESULTS = ROOT / "results"


def load(path):
    report = json.loads(path.read_text())
    if "final" in report and "result" in report["final"]:
        report = report["final"]["result"]
    force = report["backend"].get("physical_contact_audit", {})
    peaks = force.get("robot_fixture_peak_normal_n", {})
    return {
        "evidence": str(path.relative_to(ROOT)),
        "part": report["part"],
        "seed": report["seed"],
        "source_slot": report["source_slot"],
        "target_slot": report["target_slot"],
        "placed": report["success"],
        "cleared_both_openings": report.get("passage", {}).get("cleared_both_openings"),
        "status": report["status"],
        "final_phase": report["final_phase"],
        "sim_seconds": report["t"],
        "final_position_error_mm": 1000 * report["error_m"],
        "part_hit_floor": report["part_dropped"],
        "robot_touched_rack": bool(report.get("robot_fixture_contacts")),
        "gpu_peak_robot_rack_normal_n": max(peaks.values(), default=0.0)
        if force
        else None,
        "actual_final_device_contacts": force.get("final"),
        "loaded_displacement_m": report["max_loaded_y_distance_m"],
        "tag_fixes": report["navigation"].get("optical_fixes")
        if isinstance(report.get("navigation"), dict)
        else None,
    }


def cohort(files):
    jobs = [load(p) for p in files]
    return {
        "attempts": len(jobs),
        "distinct_inputs": len(
            {(j["part"], j["seed"], j["source_slot"], j["target_slot"]) for j in jobs}
        ),
        "verified_placements": sum(j["placed"] for j in jobs),
        "placed_with_no_robot_rack_contact": sum(
            j["placed"] and not j["robot_touched_rack"] for j in jobs
        ),
        "part_hit_floor": sum(j["part_hit_floor"] for j in jobs),
        "detected_robot_rack_contact": sum(j["robot_touched_rack"] for j in jobs),
        "maximum_measured_gpu_point_normal_n": max(
            (
                j["gpu_peak_robot_rack_normal_n"]
                for j in jobs
                if j["gpu_peak_robot_rack_normal_n"] is not None
            ),
            default=None,
        ),
        "terminal_phases": dict(Counter(j["final_phase"] for j in jobs)),
        "jobs": jobs,
    }


def main():
    film = RESULTS / "sonic-warp" / "summary.json"
    pre = [
        film,
        RESULTS / "development" / "early-operator-order.json",
        *sorted((RESULTS / "sonic-replication").glob("*.json")),
    ]
    frozen = sorted((RESULTS / "sonic-frozen").glob("*.json"))
    if len(frozen) != 6:
        raise RuntimeError("All six frozen jobs are required.")
    pre_group, current = cohort(pre), cohort(frozen)
    result = {
        "physics": "MuJoCo Warp 3.5.0 / NVIDIA RTX 5090",
        "gait": "Official NVIDIA GEAR-SONIC planner, encoder, decoder",
        "navigation": "Surveyed map and AprilTag RGB fixes with IMU and foot odometry",
        "pre_revision": pre_group,
        "frozen_physics_sha256": "724bf57e256dd2621b78a6ec67554e6422e71f5ec1f8c8ab9d840131e4e712b0",
        "revised_grip": current,
        "frozen_cohort_definition": "Distinct seeds 0 to 5; 2 jobs per part type. Original marker arrangement. Same six conditions do not establish per-type reliability.",
        "force_sampling": "The direct device audit samples individual elliptic contact constraint normal forces every 20 ms. It can miss briefer peaks. A controller-reported finished job must independently satisfy placement and clearance.",
        "hybrid_development": load(RESULTS / "comparisons" / "hybrid-air0.json"),
    }
    (RESULTS / "sonic-benchmarks.json").write_text(json.dumps(result, indent=2) + "\n")
    lines = [
        "# G1 rack trials on the RTX 5090",
        "",
        "NVIDIA SONIC supplied leg targets from live walking commands. The code policy drove the arms and fingers. Camera images supplied AprilTag fixes. Every scored transfer ran with a floating G1 and a free workpiece in a single MuJoCo Warp world.",
        "",
        "## Revised grip, six distinct orders",
        "",
        "| Part | Seed | Slots | Outcome | Time (sim s) | Peak robot–rack normal force (N) |",
        "|---|---:|---|---|---:|---:|",
    ]
    for j in sorted(current["jobs"], key=lambda j: j["seed"]):
        if j["placed"]:
            desc = f"Placed, {j['final_position_error_mm']:.0f} mm error"
        elif j["final_phase"] == "finished":
            desc = f"Released {j['final_position_error_mm']:.0f} mm from target"
        else:
            desc = {
                "dropped": "Dropped part",
                "no_pinch": "Grasp unconfirmed",
                "localization_lost": "Lost camera localization",
            }.get(j["final_phase"], j["final_phase"])
        lines.append(
            f"| [{j['part'].replace('_', ' ')}]({j['evidence']}) | {j['seed']} | {j['source_slot']} → {j['target_slot']} | {desc} | {j['sim_seconds']:.2f} | {j['gpu_peak_robot_rack_normal_n']:.1f} |"
        )
    lines += [
        "",
        f"{current['verified_placements']} of {current['attempts']} orders met the placement check. {current['placed_with_no_robot_rack_contact']} met it without robot-to-rack contact. Slots are numbered 0 through 2. The force column is the largest **single contact normal** sampled at 50 Hz on the device. These are modeled loads on estimated fixtures.",
        "",
        "## Earlier configuration and the film",
        "",
        f"{pre_group['verified_placements']} of {pre_group['attempts']} commissioning orders were placed across {pre_group['distinct_inputs']} distinct input configurations. The earlier air-duct seed 0 was run twice. One run completed in 51.655 simulated seconds with 21 loaded footfalls and a 24.4 mm placement error. The wrist made contact with the source shelf. The run started through the operator console dropped the part. [Filmed physical run](results/sonic-warp/summary.json) · [Repeated operator run](results/development/early-operator-order.json)",
        "",
        "The earlier long transfer from slot 0 to slot 2 also placed the part, but the wrist struck a destination divider at 559 N. Keeping the part inside the aperture does not guarantee wrist clearance. [Cross-slot contact evidence](results/sonic-replication/air-cross-slot-seed3.json)",
        "",
        "## Repeatability and alternative locomotion",
        "",
        "We applied exactly the same open-loop torque sequence twice with the same initial state. Native MuJoCo replayed identically for 1,000 steps. The two CUDA runs differed on the first step and produced different contact sets on step 239. The maximum coordinate difference was 0.000005 in the first 100 ms. Separate closed-loop trials can diverge after a contact. [Paired replay](results/backend/repeatability.json)",
        "",
        "One additional CUDA order used Unitree for precision docking and SONIC in the aisle. The air duct was placed 22.3 mm from its target. The robot covered 1.22 m under SONIC alone with opposing grip contacts at all 342 sampled updates. Its hip hit the lower rack at 327 N. [Gait-handoff trial](results/comparisons/hybrid-air0.json)",
        "",
        "The machine-readable file includes every input, outcome and evidence path for the two cohorts. Additional marker layouts or safety responses should be scored separately. [Benchmark data](results/sonic-benchmarks.json)",
    ]
    (ROOT / "WARP-RESULTS.md").write_text("\n".join(lines) + "\n")


if __name__ == "__main__":
    main()
