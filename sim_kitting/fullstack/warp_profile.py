"""Measure wall time per live control frame in the fully stocked compact workcell."""

import argparse
import json
import os
import subprocess
import time
from collections import defaultdict
from pathlib import Path

import mujoco
import numpy as np
import warp as wp

from . import sonic
from .compact_job import CompactJob
from .sonic_transfer import AisleSonic
from .warp_cycle import WarpTorqueCycle


def resource_sample():
    fields = ["pid", "used_memory"]

    def read(*args):
        return subprocess.run(
            ["nvidia-smi", *args], capture_output=True, text=True, check=False
        ).stdout.strip()

    return {
        "measured_pid": os.getpid(),
        "gpu": read(
            "--query-gpu=name,utilization.gpu,memory.used",
            "--format=csv,noheader,nounits",
        ),
        "compute_clients": read(
            "--query-compute-apps=" + ",".join(fields), "--format=csv,noheader,nounits"
        ).splitlines(),
        "per_process": read("pmon", "-c", "1"),
    }


def run(
    out,
    ticks,
    warmup,
    native=False,
    iterations=None,
    dt=None,
    controller="hybrid",
    solver="Newton",
    line_search=50,
    resting_manifolds=False,
    constraints=None,
    contacts=None,
    fused=False,
):
    start = time.perf_counter()
    job = CompactJob(
        count=3, units_per_family=5, arm_body_contact=True, use_navigation=True
    )
    job.model.opt.solver = {
        "Newton": mujoco.mjtSolver.mjSOL_NEWTON,
        "CG": mujoco.mjtSolver.mjSOL_CG,
    }[solver]
    job.model.opt.ls_iterations = line_search
    if iterations:
        job.model.opt.iterations = iterations
    if dt:
        job.model.opt.timestep = dt
    tracker = (
        AisleSonic(job, sonic.HERE / ".sonic-models")
        if controller == "hybrid"
        else None
    )
    backend = (
        None
        if native
        else WarpTorqueCycle(
            job,
            resting_manifolds=resting_manifolds,
            njmax=constraints,
            nconmax=contacts,
            fused=fused,
        )
    )
    if backend:
        job.step_fn = backend
    initialized = time.perf_counter() - start
    rows = defaultdict(list)
    active = {}

    def instrument(owner, name, key):
        old = getattr(owner, name)

        def wrapped(*args, **kwargs):
            begin = time.perf_counter()
            try:
                return old(*args, **kwargs)
            finally:
                active[key] = active.get(key, 0) + 1000 * (time.perf_counter() - begin)

        setattr(owner, name, wrapped)

    instrument(job, "_policy", "policy_inclusive")
    instrument(job.nav, "observe", "camera_and_odometry_inclusive")
    if backend:
        instrument(backend, "control_cycle", "physics_and_host_observations")
        instrument(backend, "_sample_warp_contacts", "gpu_force_sample")
    instrument(mujoco, "mj_forward", "host_forward")
    instrument(job, "_contacts", "host_contact_queries")
    if backend:
        stream = wp.get_stream(backend.device)
        first = wp.Event(backend.device, enable_timing=True)
        last = wp.Event(backend.device, enable_timing=True)
        old_launch = wp.capture_launch
        count = 0

        def launch(graph, *args, **kwargs):
            nonlocal count
            if count == 0:
                stream.record_event(first)
            result = old_launch(graph, *args, **kwargs)
            count += 1
            if count == round(0.02 / job.model.opt.timestep):
                stream.record_event(last)
            return result

        wp.capture_launch = launch
    before = resource_sample()
    phases = {}
    previous_wall = None
    previous_sim = None
    try:
        for i in range(warmup + ticks):
            if i == warmup:
                previous_sim = job.data.time
                previous_wall = time.perf_counter()
            if job.final_evaluated:
                break
            count = 0
            active.clear()
            t = time.perf_counter()
            job.step()
            active["wall"] = (time.perf_counter() - t) * 1000
            if i >= warmup:
                if backend and count:
                    active["cuda_graph_on_stream"] = wp.get_event_elapsed_time(
                        first, last
                    )
                for name, millis in active.items():
                    rows[name].append(millis)
                phases[job.phase] = phases.get(job.phase, 0) + 1
        wall = time.perf_counter() - previous_wall
        simsec = job.data.time - previous_sim
    finally:
        job.nav.close()
    results = {
        "model": "free-base G1, one world, 15 free workpieces, two 3x5 racks, live tag camera, real actuator control",
        "control": controller,
        "solver_iterations": job.model.opt.iterations,
        "solver": solver,
        "line_search_iterations": line_search,
        "idle_shelf_manifolds": resting_manifolds,
        "fused_inertia_solve": fused,
        "contact_buffer": backend.data.naconmax if backend else None,
        "constraint_buffer": backend.data.njmax if backend else None,
        "dt": job.model.opt.timestep,
        "ngeom": job.model.ngeom,
        "nv": job.model.nv,
        "integration_steps": backend.steps if backend else None,
        "mujoco_warp": backend is not None,
        "phase_frames": phases,
        "simulation_seconds": simsec,
        "wall_seconds": wall,
        "real_time_factor": simsec / wall,
        "within_20ms_fraction": float(np.mean(np.asarray(rows["wall"]) <= 20)),
        "init_seconds_to_loaded_models_and_cuda_graph": initialized,
        "optical_fixes": job.nav.fixes,
        "camera_frames": job.nav.frames,
        "sonic_tracker_calls": tracker.tracker.calls if tracker else 0,
        "max_contacts": backend.max_contacts if backend else None,
        "max_constraints": backend.max_constraints if backend else None,
        "durations_ms": {
            name: {"mean": np.mean(v), "p50": np.median(v), "p95": np.percentile(v, 95)}
            for name, v in rows.items()
        },
        "resources_before": before,
        "resources_after": resource_sample(),
    }
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(results, indent=2) + "\n")
    print(
        json.dumps(
            {
                k: results[k]
                for k in ("real_time_factor", "wall_seconds", "durations_ms")
            }
        ),
        flush=True,
    )


if __name__ == "__main__":
    a = argparse.ArgumentParser(description=__doc__)
    a.add_argument("--out", required=True, type=Path)
    a.add_argument("--ticks", default=80, type=int)
    a.add_argument("--warmup", default=25, type=int)
    a.add_argument("--iterations", type=int)
    a.add_argument("--dt", type=float)
    a.add_argument("--native", action="store_true")
    a.add_argument("--resting-manifolds", action="store_true")
    a.add_argument("--fused", action="store_true")
    a.add_argument("--constraints", type=int)
    a.add_argument("--contacts", type=int)
    a.add_argument("--solver", choices=("Newton", "CG"), default="Newton")
    a.add_argument("--line-search", type=int, default=50)
    a.add_argument("--controller", choices=("hybrid", "unitree"), default="hybrid")
    o = a.parse_args()
    run(
        o.out,
        o.ticks,
        o.warmup,
        o.native,
        o.iterations,
        o.dt,
        o.controller,
        o.solver,
        o.line_search,
        o.resting_manifolds,
        o.constraints,
        o.contacts,
        o.fused,
    )
