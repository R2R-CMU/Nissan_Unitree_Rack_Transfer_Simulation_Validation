"""Measure the Unitree NumPy controller used in the live station, batch size one."""

import hashlib
import json
import platform
import time
from pathlib import Path

import numpy as np
from sim_kitting.locomotion.aisle import Walk, HERE

captured = np.load("captured-inference-inputs.npz")
reference = np.load("expected-unitree.npz")
walk = Walk()
obs, hidden, cell = (
    captured[f"unitree__{key}"][:, 0] for key in ("obs", "hidden", "cell")
)
timings = []
errors = []
for i in range(-20, 350):
    j = i % len(obs)
    walk.hidden, walk.cell = hidden[j].copy(), cell[j].copy()
    start = time.perf_counter_ns()
    actual = walk(obs[j])
    elapsed = (time.perf_counter_ns() - start) / 1e6
    if i >= 0:
        timings.append(elapsed)
        errors.append(float(np.max(np.abs(actual - reference["action"][j]))))
out = {
    "cpu": next(
        row.split(":", 1)[-1].strip()
        for row in open("/proc/cpuinfo")
        if row.startswith("model name")
    ),
    "provider": "NumPy float32, CPU",
    "numpy": np.__version__,
    "python": platform.python_version(),
    "weights_sha256": hashlib.sha256(
        (HERE / "walk_weights.npz").read_bytes()
    ).hexdigest(),
    "model_bytes": (HERE / "walk_weights.npz").stat().st_size,
    "n": len(timings),
    "representative_inputs": len(obs),
    "warmup": 20,
    "p50_ms": float(np.percentile(timings, 50)),
    "p95_ms": float(np.percentile(timings, 95)),
    "p99_ms": float(np.percentile(timings, 99)),
    "max_ms": max(timings),
    "mean_ms": float(np.mean(timings)),
    "max_abs_vs_reference": max(errors),
    "notes": "Live G1 walking policy (Walk.__call__). Single CPU process, 1 BLAS thread. Hidden and cell states restored from capture outside timed sections. No simulator or renderer.",
}
assert max(errors) == 0.0, errors
Path("unitree-live-numpy.json").write_text(json.dumps(out, indent=2) + "\n")
print(out)
