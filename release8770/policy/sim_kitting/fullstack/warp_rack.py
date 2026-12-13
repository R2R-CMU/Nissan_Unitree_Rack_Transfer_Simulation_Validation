"""Run the rack policy in one MuJoCo Warp world and record the physical trajectory."""

import argparse
import hashlib
import json
from pathlib import Path

import numpy as np

from .physics import RESULTS, RackJob
from .warp_backend import WarpStepper


def run(
    output, device="cuda:0", seed=0, part="air_duct", source=1, target=1, nav=False
):
    output = Path(output)
    output.mkdir(parents=True, exist_ok=True)
    job = RackJob(part, source, target, seed, use_navigation=nav)
    backend = WarpStepper(job.model, job.data, device=device)
    job.step_fn = backend
    (output / "scene.xml").write_text(job.xml)
    times, positions, commands, phases = [], [], [], []
    try:
        while True:
            times.append(job.data.time)
            positions.append(job.data.qpos.copy())
            commands.append(job.data.ctrl.copy())
            phases.append(job.phase)
            if job.status != "running":
                break
            if len(phases) == 1 or phases[-1] != phases[-2]:
                print(f"{job.data.time:.3f}s  {job.phase}", flush=True)
            job.step()
    finally:
        if job.nav:
            job.nav.close()
    result = job.summary()
    np.savez_compressed(
        output / "trajectory.npz",
        time=times,
        qpos=positions,
        ctrl=commands,
        phase=phases,
    )
    result["backend"] = backend.evidence()
    result["navigation_enabled"] = nav
    if job.nav is not None:
        result["apriltag_fixes"] = job.nav.fixes
        result["camera_frames"] = job.nav.frames
    result["scene_sha256"] = hashlib.sha256(job.xml.encode()).hexdigest()
    result["trajectory_sha256"] = hashlib.sha256(
        (output / "trajectory.npz").read_bytes()
    ).hexdigest()
    (output / "summary.json").write_text(json.dumps(result, indent=2) + "\n")
    print(json.dumps(result), flush=True)
    return result


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--out", type=Path, default=RESULTS / "warp")
    p.add_argument("--device", default="cuda:0")
    p.add_argument("--part", default="air_duct")
    p.add_argument("--source", type=int, default=1, choices=range(3))
    p.add_argument("--target", type=int, default=1, choices=range(3))
    p.add_argument("--seed", type=int, default=0)
    p.add_argument("--navigation", action="store_true")
    a = p.parse_args()
    run(a.out, a.device, a.seed, a.part, a.source, a.target, a.navigation)
