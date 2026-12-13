"""Test material sensitivity and a continuous simulated shift with a replenished rack."""

import argparse
from concurrent.futures import ProcessPoolExecutor
from hashlib import sha256
from itertools import product
import json
from pathlib import Path
from time import monotonic

import mujoco
import numpy as np

from ..kitting_sim import KittingSim
from ..physics.scene import BASE_PROFILES, PARTS, register_part

HERE = Path(__file__).parent
OUT = HERE / "results"


def seed(label):
    return int.from_bytes(sha256(label.encode()).digest()[:4], "big")


def run_part(sim):
    sim.command("start")
    lifted = False
    status = "running"
    while status == "running" and sim.sim_time < 90:
        status = sim.step(0.20)["status"]
        t = sim.truth()
        lifted |= t["part_xyz"][2] > t["source_xyz"][2] + 0.07
    sim.step(0.40)
    t = sim.truth()
    error = float(np.linalg.norm(np.subtract(t["target_xyz"], t["part_xyz"])))
    passed = bool(
        lifted
        and status == "completed"
        and t["released"]
        and error <= 0.05
        and t["part_speed"] < 0.02
    )
    return {
        "passed": passed,
        "status": status,
        "error_mm": round(error * 1000, 2),
        "drops": sim.drops,
        "operator_requests": sim.interventions,
        "cycle_s": sim.snapshot()["cycle_time_s"],
        "faults": [e["reason"] for e in sim.events if e["type"] == "fault_detected"],
    }


def material(point):
    part, mass, friction = point
    base = PARTS[part]
    ident = f"{part}_{round(mass * 1000)}g_f{round(100 * friction)}"
    register_part(ident, base["half"], mass, base["color"][:3], part, friction)
    rows = []
    for i in range(5):
        # Paired placement perturbations across material conditions.
        s = seed(f"material-v1/{part}/{i}")
        sim = KittingSim(
            workcell="industrial",
            seed=s,
            part_type=ident,
            source_slot=i % 3,
            target_slot=(2 * i + 1) % 3,
        )
        try:
            rows.append({"seed": s, **run_part(sim)})
        finally:
            sim.close()
    return {
        "part": part,
        "mass_kg": mass,
        "sliding_friction": friction,
        "passed": sum(r["passed"] for r in rows),
        "n": len(rows),
        "trials": rows,
    }


def sweep(workers=4):
    points = list(product(BASE_PROFILES, [0.08, 0.30, 0.75, 2.0], [0.35, 0.8, 1.7]))
    with ProcessPoolExecutor(workers) as pool:
        cells = list(pool.map(material, points))
    report = {
        "workcell": "industrial",
        "purpose": "Independent stress experiment for the common proxy grasp flange. All settings are hypotheses about materials; Nissan geometry and coefficients are unavailable.",
        "configurations": len(cells),
        "n": sum(c["n"] for c in cells),
        "passed": sum(c["passed"] for c in cells),
        "nominal_part_masses_kg": {k: PARTS[k]["mass"] for k in BASE_PROFILES},
        "cells": cells,
    }
    (OUT / "material_sweep.json").write_text(json.dumps(report, indent=2) + "\n")
    print("Material stress transfers", report["passed"], "/", report["n"], flush=True)


def carry_robot_state(previous, new):
    """Only replace the rack workpiece. Preserve generalized positions/velocities and drive targets."""
    if (
        previous.model.nq != new.model.nq
        or previous.model.nv != new.model.nv
        or previous.model.nu != new.model.nu
    ):
        raise RuntimeError("Incompatible kinematics between replenishments")
    q = previous.data.qpos.copy()
    v = previous.data.qvel.copy()
    q[new.part_q : new.part_q + 7] = new.data.qpos[new.part_q : new.part_q + 7]
    v[new.part_d : new.part_d + 6] = new.data.qvel[new.part_d : new.part_d + 6]
    new.data.qpos[:] = q
    new.data.qvel[:] = v
    new.data.ctrl[:] = previous.data.ctrl
    new.data.time = previous.data.time
    new._clock0 = previous.data.time
    mujoco.mj_forward(new.model, new.data)


def shift(hours=8):
    goal = hours * 3600
    log = OUT / "shift_trials.jsonl"
    t0 = monotonic()
    transfers = success = incident_count = 0
    elapsed = 0.0
    first_failure = None
    last = None
    restarts = 0
    after_recovery = False
    clock = 0.0
    recovery_s = 60.0
    interval_start = 0.0
    max_interval = 0.0
    policy_files = [
        HERE.parent / "kitting_sim.py",
        *sorted((HERE.parent / "physics").glob("*.py")),
    ]
    hashes = {f.name: sha256(f.read_bytes()).hexdigest() for f in policy_files}
    with log.open("w") as f:
        while elapsed < goal:
            i = transfers
            part = BASE_PROFILES[i % len(BASE_PROFILES)]
            s = seed(f"shift-01/{i}")
            sim = KittingSim(
                workcell="industrial",
                seed=s,
                part_type=part,
                source_slot=(i // 3) % 3,
                target_slot=(i // 7) % 3,
            )
            if last:
                if after_recovery:
                    # A modeled attendant has recovered the line and re-homed the robot.
                    # Use the home joint state of the new simulator and keep station time.
                    sim.data.time = clock
                    sim._clock0 = clock
                    after_recovery = False
                else:
                    carry_robot_state(last, sim)
                last.close()
            # A 2 s automatic load interval per order. A fresh part enters at the
            # randomized source and a finished part leaves the fixture each time.
            sim.step(2.0)
            row = run_part(sim)
            transfers += 1
            success += int(row["passed"])
            if not row["passed"]:
                first_failure = (
                    sim.data.time if first_failure is None else first_failure
                )
                max_interval = max(max_interval, sim.data.time - interval_start)
                incident_count += 1
            clock = sim.data.time
            if not row["passed"]:
                clock += recovery_s
                after_recovery = True
                restarts += 1
                row["recovery"] = "Simulated attendant removes part and re-homes cell"
                row["assumed_downtime_s"] = recovery_s
                interval_start = clock
            elapsed = clock - 0.14
            f.write(
                json.dumps(
                    {
                        "i": i,
                        "part": part,
                        "seed": s,
                        "clock_s": round(elapsed, 3),
                        **row,
                    }
                )
                + "\n"
            )
            last = sim
            if transfers % 100 == 0:
                f.flush()
    if last:
        last.close()
    report = {
        "workcell": "industrial",
        "assumed_shift_hours": hours,
        "elapsed_sim_hours": elapsed / 3600,
        "attempted": transfers,
        "passed": success,
        "incidents": incident_count,
        "first_failure_s": first_failure,
        "completed_duration": elapsed >= goal,
        "without_intervention": bool(elapsed >= goal and incident_count == 0),
        "modeled_recoveries": restarts,
        "downtime_per_recovery_s": recovery_s,
        "longest_intervention_free_s": max(max_interval, clock - interval_start),
        "source_hashes": hashes,
        "wall_s": monotonic() - t0,
        "trace_sha256": sha256(log.read_bytes()).hexdigest(),
        "scope": "Robot joint states, velocities, actuator commands, and simulated time carry across orders. A loader exchanges one part between orders. Any failed job counts as an interruption and incurs 60 seconds of modeled assistance and re-homing. The model omits wear, thermal effects, battery discharge, and biped locomotion.",
    }
    (OUT / "shift.json").write_text(json.dumps(report, indent=2) + "\n")
    print("Simulated shift", report, flush=True)


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("experiment", choices=["materials", "shift"])
    p.add_argument("--hours", type=float, default=8)
    p.add_argument("--workers", type=int, default=4)
    args = p.parse_args()
    OUT.mkdir(exist_ok=True)
    if args.experiment == "materials":
        sweep(args.workers)
    else:
        shift(args.hours)
