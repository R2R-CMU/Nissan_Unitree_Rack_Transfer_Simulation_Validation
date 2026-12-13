"""Measure repeatability with identical initial states and torque inputs on the rack."""

import argparse
import json
from pathlib import Path

import mujoco
import numpy as np

from .physics import RackJob
from .warp_backend import WarpStepper


def compare(trace_path, output, frames=120):
    trace = np.load(trace_path)
    job = RackJob()
    m = job.model
    trials = []
    for device in ("native", "cuda:0"):
        tracks = []
        for _ in range(2):
            d = mujoco.MjData(m)
            d.qpos[:] = trace["qpos"][0]
            mujoco.mj_forward(m, d)
            advance = (
                mujoco.mj_step
                if device == "native"
                else WarpStepper(m, d, device=device)
            )
            qp = []
            ordered = []
            sets = []
            for control in trace["ctrl"][:frames]:
                for _ in range(10):
                    d.ctrl[:] = control
                    advance(m, d)
                    if device == "native":
                        geom = d.contact.geom.copy()
                    else:
                        count = int(advance.data.nacon.numpy()[0])
                        geom = advance.data.contact.geom.numpy()[:count]
                    pairs = tuple(tuple(sorted((int(a), int(b)))) for a, b in geom)
                    ordered.append(pairs)
                    sets.append(tuple(sorted(pairs)))
                    qp.append(d.qpos.copy())
            tracks.append((np.asarray(qp), ordered, sets))
        a, b = tracks
        delta = np.max(np.abs(a[0] - b[0]), axis=1)
        first = np.flatnonzero(delta)
        differ = [i for i, (x, y) in enumerate(zip(a[1], b[1])) if x != y]
        setdif = [i for i, (x, y) in enumerate(zip(a[2], b[2])) if x != y]
        trials.append(
            {
                "device": device,
                "steps": len(delta),
                "first_nonidentical_qpos_step": int(first[0] + 1)
                if len(first)
                else None,
                "first_different_contact_listing_step": int(differ[0] + 1)
                if differ
                else None,
                "first_different_contact_multiset_step": int(setdif[0] + 1)
                if setdif
                else None,
                "maximum_absolute_qpos_difference": float(np.max(delta)),
                "max_difference_first_100_ms": float(np.max(delta[:50])),
                "max_difference_first_500_ms": float(np.max(delta[:250])),
                "note": "Positions in metres or radians by joint; free-joint quaternions are dimensionless.",
            }
        )
    result = {
        "protocol": "Same model, qpos, zero initial velocity and torque stream from the film. No policy calls, camera measurements or feedback divergence. Each 50 Hz sample is held for 10 physics steps.",
        "trials": trials,
    }
    Path(output).write_text(json.dumps(result, indent=2) + "\n")
    print(json.dumps(result))


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--trace", type=Path, required=True)
    p.add_argument("--out", type=Path, required=True)
    p.add_argument("--frames", type=int, default=100)
    args = p.parse_args()
    compare(args.trace, args.out, args.frames)
