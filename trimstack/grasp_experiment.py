"""Generate measured and held-out fixture tests into one fresh private directory.

Use python -m trimstack.grasp_experiment RELEASE PRIVATE_OUTPUT [--workers 3]
"""

import argparse
import json
import platform
import sys
import time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

from .grasp_ingest import package
from .grasps import generate

# Frozen before the first variant trial. Synthetic lengths and sections only.
SPLIT = {
    "part1": [0.974, 1.009, 0.984],
    "part2": [0.982, 0.971, 1.013],
    "part3": [0.985, 0.991, 0.965],
}


def variant(root, directory, base):
    import trimesh

    scene = json.loads((root / "scene.json").read_text())
    template = next(s for s in scene["racks"][0]["slots"] if s["part"] == base)
    pid = "section-" + base.removeprefix("part")
    part = root / "parts" / base
    meta = json.loads((part / "properties.json").read_text())
    scale = np.array(SPLIT[base])
    mesh = trimesh.load_mesh(part / "visual.stl")
    mesh.apply_scale(scale)
    mesh_path = directory / (pid + ".stl")
    mesh.export(mesh_path)
    mass = float(meta["mass_kg"] * scale.prod())
    spec = {
        "units": "m",
        "mass_kg": mass,
        "mass_bounds_kg": [0.96 * mass, 1.04 * mass],
        "material": "synthetic polymer",
        "payload_limit_kg": 2.0,
        "friction": 0.65,
        "source_slot": template["id"],
        "wrist_limit_Nm": 3.0,
        "synthetic": True,
        "scale_change": scale.tolist(),
    }
    (directory / (pid + "_spec.json")).write_text(json.dumps(spec, indent=2))
    spec["package"] = str(package(mesh_path, directory / "cad", pid, spec))
    return pid, spec


def case(root, folder, base, held_out, count):
    t = time.monotonic()
    pid, spec = variant(root, folder, base) if held_out else (base, {})
    lib = generate(root, pid, count=count, spec=spec, save=folder)
    return {
        "part_id": pid,
        "wall_seconds": round(time.monotonic() - t, 3),
        "key": lib["artifact_key"],
    }


def summarize(folder):
    table = {}
    for f in sorted(folder.glob("*_trials.json")):
        trial = json.loads(f.read_text())
        pid = f.name.removesuffix("_trials.json")
        lib = json.loads((folder / (pid + ".json")).read_text())
        if lib["artifact_key"] != trial["key"]:
            raise ValueError("Mismatched library and trial report")
        row = {
            "key": trial["key"],
            "synthetic": pid.startswith("section-"),
            "raw": lib["count"],
            "opposed_geometry": lib["screened"],
            "closure_survivors": lib["closure_survivors"],
            "shortlist": len(lib["candidates"]),
            "transport_qualified": 0,
        }
        for stage in ("nominal", "short", "stress"):
            rr = [
                r
                for r in trial["tests"]
                if (
                    r["case"] == stage
                    or (stage == "stress" and r["case"] not in ("short", "nominal"))
                )
            ]
            counts = {}
            both = []
            for name in ("parts", "fine"):
                active = [r for r in rr if r["profile"] == name]
                good = [r for r in active if r["passed"]]
                counts[name] = {"pass": len(good), "tested": len(active)}
                both.append({(r["id"], r["case"]) for r in good})
            counts["common"] = len(set.intersection(*both))
            row[stage] = counts
        table[pid] = row
    summary = {
        "rows": table,
        "scope": "Isolated right-hand force-controlled test fixture. Release and insertion untested. No completed transfer or KPI evidence.",
        "disclaimer": "Counts reflect searches and sensitivity sweeps on selected candidates, not iid attempts.",
    }
    (folder / "validation.json").write_text(json.dumps(summary, indent=2) + "\n")
    return summary


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("root", type=Path)
    p.add_argument("output", type=Path)
    p.add_argument("--workers", type=int, default=3)
    p.add_argument("--count", type=int, help="smoke-test override of all searches")
    args = p.parse_args()
    if args.output.resolve().is_relative_to(args.root.resolve()):
        p.error("Choose a private folder outside the release")
    args.output.mkdir(exist_ok=False, parents=True)
    manifest = {
        "argv": sys.argv,
        "host": platform.node(),
        "start": time.time(),
        "scale_factors": SPLIT,
        "cases": [],
    }
    path = args.output / "manifest.json"
    path.write_text(json.dumps(manifest, indent=2))
    with ProcessPoolExecutor(args.workers) as pool:
        jobs = [
            pool.submit(case, args.root, args.output, base, test, args.count)
            for test in (False, True)
            for base in SPLIT
        ]
        for j in jobs:
            record = j.result()
            print(json.dumps(record), flush=True)
            manifest["cases"].append(record)
            path.write_text(json.dumps(manifest, indent=2))
    manifest["end"] = time.time()
    path.write_text(json.dumps(manifest, indent=2))
    print(json.dumps(summarize(args.output), indent=2))


if __name__ == "__main__":
    main()
