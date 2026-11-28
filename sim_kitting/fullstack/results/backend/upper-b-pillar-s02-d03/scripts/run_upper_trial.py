"""Reproduce an assisted right-hand S02-to-D03 placement from a new plant."""

import argparse
import fcntl
import hashlib
import json
import os
import time
from pathlib import Path


VARIANTS = (
    "baseline",
    "clearance",
    "dock",
    "dock-185",
    "mouth-vision",
    "dock-vision",
    "reobserve",
    "dock-brake",
    "dock-brake-small",
    "dock-velocity",
    "dock-velocity-small",
    "center-18",
    "center-32",
    "flange-dock",
    "flange-active",
    "limited-arm",
    "limited-reobserve",
)


def configure(job, variant):
    from sim_kitting.fullstack.release_clearance import enable_pillar_clearance

    if variant in {
        "dock",
        "dock-vision",
        "flange-dock",
        "flange-active",
        "dock-brake",
        "dock-brake-small",
        "dock-velocity",
        "dock-velocity-small",
        "center-18",
        "center-32",
    }:
        job.target_dock_lateral = 0.145
        job.target_dock_advance = 0.025
    elif variant == "dock-185":
        job.target_dock_lateral = 0.185
        job.target_dock_advance = 0.010
    if variant in {"flange-dock", "flange-active"}:
        from sim_kitting.fullstack.compact_job import FLANGE_FINGERS

        job.grasp_family = "calibrated_flange"
        job.hand_shut = FLANGE_FINGERS.copy()
        job._normal_grip = job.hand_shut.copy()
    if variant in {
        "clearance",
        "mouth-vision",
        "dock-vision",
        "reobserve",
        "limited-reobserve",
    }:
        enable_pillar_clearance(job)
    if variant in {"mouth-vision", "dock-vision"}:
        from r2r_upper_mouth import MouthControl

        MouthControl(job)
    elif variant in {"reobserve", "flange-active", "limited-reobserve"}:
        from r2r_upper_reobserve import ReobservedMouth

        ReobservedMouth(job)
    elif variant in {"dock-brake", "dock-brake-small"}:
        from r2r_upper_brake import install

        install(job, 0.073 if variant == "dock-brake" else 0.040)
    elif variant in {"dock-velocity", "dock-velocity-small", "center-18", "center-32"}:
        from r2r_upper_brake import install_velocity_guard, install_centered_exit

        install_velocity_guard(job, 0.120 if variant == "dock-velocity" else 0.065)
        if variant in {"center-18", "center-32"}:
            install_centered_exit(job, 0.018 if variant == "center-18" else 0.032)

    if variant in {"limited-arm", "limited-reobserve"}:
        from r2r_upper_arm_rate import install as rate_limit

        rate_limit(job)


def simulate(args, output):
    import numpy as np
    from sim_kitting.fullstack.compact_job import CompactJob
    from sim_kitting.fullstack.sonic_transfer import AisleSonic

    if args.backend == "warp":
        from sim_kitting.fullstack.interactive_budget import live_orders_active
        from sim_kitting.fullstack.factory_cycle import factory_engine

        def wait_for_station():
            while live_orders_active():
                time.sleep(0.25)
    else:

        def wait_for_station():
            pass

    wait_for_station()
    job = CompactJob(orders=[(1, 2)], seed=args.seed, count=1)
    assert job.part_type == "lh_upper_b_pillar"
    configure(job, args.variant)
    job.model.opt.timestep = 0.002
    gait = AisleSonic(job, args.models)
    if args.backend == "warp":
        job.step_fn = factory_engine(job, solver_capacity="full")
    (output / "scene.xml").write_text(job.xml)
    horizon = args.horizon or (125.0 if args.backend == "warp" else 65.0)
    frames = []
    last_phase = None
    try:
        while job.status == "running" and job.data.time < horizon:
            if len(frames) % 16 == 0:
                wait_for_station()
            job.step()
            frames.append(
                (
                    job.data.time,
                    job.data.qpos.copy(),
                    job.data.qvel.copy(),
                    job.data.ctrl.copy(),
                    job.phase,
                    job.order_index,
                    job.part_name,
                    job.source_slot,
                    job.target_slot,
                )
            )
            if last_phase != job.phase:
                print(f"{job.data.time:6.2f} s  {job.phase}", flush=True)
                last_phase = job.phase
        fields = (
            "time",
            "qpos",
            "qvel",
            "ctrl",
            "phase",
            "order_index",
            "active_part",
            "source_slot",
            "target_slot",
        )
        trajectory = output / "trajectory.npz"
        np.savez_compressed(
            trajectory, **dict(zip(fields, map(np.asarray, zip(*frames))))
        )
        for key, fname in (
            ("mouth_samples", "mouth-optics.json"),
            ("reobserve_log", "reobserve.json"),
            ("arm_rate_events", "arm-rate.json"),
        ):
            if hasattr(job, key):
                (output / fname).write_text(json.dumps(getattr(job, key), indent=2))
        report = job.summary()
        report.update(
            variant=args.variant,
            requested_seed=args.seed,
            physics_backend="MuJoCo Warp, full capacity"
            if args.backend == "warp"
            else "MuJoCo native screening",
            gait="SONIC aisle",
            sonic_planner_calls=int(gait.plans),
            sonic_tracker_calls=int(gait.tracker.calls),
            source="S02",
            target="D03",
            events=job.events,
            observation_scope="Simulator-assisted legacy plant. Image feedback on selected variants.",
            experiment_horizon_reached=(job.status == "running"),
            trajectory_sha256=hashlib.sha256(trajectory.read_bytes()).hexdigest(),
        )
        with (output / "summary.json").open("x") as handle:
            json.dump(
                report,
                handle,
                indent=2,
                default=lambda x: x.item() if isinstance(x, np.generic) else x.tolist(),
            )
        print(
            f"Terminal result: {report['status']} / {report['final_phase']}. Physically accepted: {report['success']}."
        )
    finally:
        if job.nav:
            job.nav.close()
        if getattr(job, "lens", None):
            job.lens.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path, help="A new directory for this one run")
    parser.add_argument("--backend", choices=["native", "warp"], required=True)
    parser.add_argument("--seed", type=int, required=True)
    parser.add_argument("--variant", choices=VARIANTS, required=True)
    parser.add_argument(
        "--models", type=Path, default=Path("sim_kitting/fullstack/.sonic-models")
    )
    parser.add_argument(
        "--horizon",
        type=float,
        help="Maximum elapsed physics seconds, including failures",
    )
    args = parser.parse_args()
    os.environ.setdefault("R2R_HIGH_TAGS", "1")
    if args.backend == "warp":
        os.environ.setdefault("MUJOCO_GL", "egl")
    if not args.models.is_dir():
        parser.error(
            "Supply the directory containing the SONIC planner and tracker weights."
        )
    out = args.output.resolve()
    out.mkdir(parents=True, exist_ok=True)
    with (out / ".running.lock").open("a") as lock:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            parser.error("Another worker is already writing this experiment.")
        if any(out.glob("*.json")) or any(out.glob("*.npz")):
            parser.error("Choose a new output directory to preserve prior runs.")
        simulate(args, out)


if __name__ == "__main__":
    main()
