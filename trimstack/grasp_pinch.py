"""Exploratory two-pad inverse search for apertures where the three-digit approach fails.

No slot-, ID- or family-specific waypoints. The search derives two desired pad centers
from a section of the visual surface and adjusts all 13 wrist + finger coordinates.
Use on a geometry class left empty by the regular search. All commands remain diagnostic.
"""

import argparse
import json
from collections import Counter
from pathlib import Path

import numpy as np
from scipy.optimize import differential_evolution

from .grasp_bench import NAMES, Bench, Rot, Tq, digest
from .grasps import _build, _check_design, _screen

SEEDS = (113, 783, 1205, 44, 807, 82, 357, 7762)


def wall_targets(b):
    """Grid of near-mouth lateral section pairs, inward of the front edge."""
    v = 1000 * (b.verts @ b.T[:3, :3].T + b.T[:3, 3])
    rt, rf = 1000 * b.m.geom_size[b.curr[:2], 0]
    # A proximal thumb and a slightly shallower opposing finger. Snap noisy
    # measurements to a 2 mm lattice before optimization. No target is a waypoint.
    x0 = 2 * np.round((v[:, 0].min() + 2 * rf) / 2)
    z0 = np.round(-0.2 * 1000 * b.half[2])
    for x, z in ((x0, z0), (x0 + 4, z0 + 3), (x0, z0 - 4)):
        patch = v[
            (abs(v[:, 0] - x) <= 2.1)
            & (abs(v[:, 2] - z) <= 2.1)
            & (abs(v[:, 1]) < 3.5 * rf)
        ]
        if len(patch) < 8:
            continue
        lo, hi = patch[:, 1].min(), patch[:, 1].max()
        # Avoid a bridge over an entire aperture or a single unsupported scan dot.
        if not 5 < hi - lo < 4 * rf:
            continue
        for sign, high, low in ((1, hi, lo), (-1, lo, hi)):
            yt = 2 * np.round((high + sign * (rt + 3)) / 2)
            yf = 2 * np.round((low - sign * (rf + 3)) / 2)
            target = 0.001 * np.array([[x - 2, yt, z], [x - 6, yf, z + 1]])
            yield target


def _inverse(b, target, seed):
    first, other = target
    zmax = np.round(b.half[2] - 0.014, 4)
    ymax = np.floor((b.half[1] - 0.016) * 1000) / 1000

    def gen(x):
        h = np.r_[x[:3], np.roll(Rot.from_euler("xyz", x[3:6]).as_quat(), 1)]
        b.update(h, x[6:])
        return h, x[6:]

    def cost(x):
        gen(x)
        pads = b.d.geom_xpos[b.curr]
        val = (
            np.linalg.norm(pads[0] - first) ** 2
            + min(np.linalg.norm(pads[1] - other), np.linalg.norm(pads[2] - other)) ** 2
        )
        for p in pads:
            # Prevent the unused digit from borrowing space in a neighboring pocket.
            val += max(0, min(p[0] + 0.015, abs(p[2]) - zmax)) ** 2 * 20
            val += max(0, min(p[0] + 0.015, abs(p[1]) - ymax)) ** 2 * 20
        a, z = b.hits()
        hit = b.d.contact.dist[(a != 0) | (z != 5)]
        val += max(0, 0.001 - hit.min()) ** 2 * 14 if len(hit) else 0.0
        return val * 1e6

    limits = [
        (-0.18, -0.055),
        (-0.165, 0.165),
        (-0.085, 0.085),
        (-3.15, 3.15),
        (-0.92, 0.92),
        (-1.32, 0.4),
        (-1, 1),
        (-1.045, 0.3),
        (-1.72, -0.1),
        (0, 1.55),
        (0, 1.67),
        (0, 1.55),
        (0, 1.67),
    ]
    result = differential_evolution(
        cost, limits, maxiter=175, popsize=7, seed=seed, polish=True
    )
    h, q = gen(result.x)
    return h, q, result.nfev


def search(b, seeds=SEEDS, max_sections=2):
    targets = list(wall_targets(b))[:max_sections]
    if not targets:
        raise ValueError("No paired near-mouth section in this orientation")
    bank = []
    rejects = Counter()
    evals = 0
    inv = np.linalg.inv(b.T)
    for j, target in enumerate(targets):
        for seed in seeds:
            h, q, n = _inverse(b, target, seed)
            evals += n
            for digit in (0, 1):
                shut = q.copy()
                shut[1:3] -= 0.22
                shut[3 + 2 * digit : 5 + 2 * digit] += 0.25
                shut = np.clip(shut, b.limits[:, 0], b.limits[:, 1])
                checked = _screen(b, h, q, shut)
                if isinstance(checked, str):
                    rejects[checked] += 1
                    continue
                grade, hits = checked
                contacts = [
                    {
                        "digit": ["thumb", "index", "middle"][i - 2],
                        "closure_fraction": a,
                        "point_part_m": (inv[:3, :3] @ p + inv[:3, 3]).tolist(),
                        "normal_part": (inv[:3, :3] @ d).tolist(),
                    }
                    for i, (a, p, d) in hits.items()
                ]
                bank.append(
                    {
                        "id": f"{b.pid}-pinch-{j}-{seed}-{digit}",
                        "T_part_hand": (inv @ Tq(h)).tolist(),
                        "open": dict(zip(NAMES, q.tolist(), strict=True)),
                        "close": dict(zip(NAMES, shut.tolist(), strict=True)),
                        "quality": float(grade),
                        "approach_m": 0.08,
                        "contacts": contacts,
                        "validated": False,
                    }
                )
    return bank, rejects, evals


def generate_fallback(root, pid, out, spec):
    b = Bench(root, pid, spec=spec)
    design = _check_design(b, spec)
    bank, rejects, evals = search(b)
    settings = {
        **spec,
        "optimizer_sha256": digest(__file__),
        "evaluations": evals,
        "seeds": SEEDS,
        "qualification": "Experimental lower return contact. Confirm material, exposed geometry, neighboring clearance and mounting details.",
    }
    total = len(bank) + sum(rejects.values())
    return _build(
        root,
        b,
        settings,
        design,
        [(0, total, "inverse pinch")],
        bank,
        rejects,
        save=out,
    )


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("root", type=Path)
    p.add_argument("pid")
    p.add_argument("output", type=Path)
    p.add_argument("--spec", type=Path)
    p.add_argument("--package", type=Path)
    a = p.parse_args()
    if a.output.resolve().is_relative_to(a.root.resolve()):
        p.error("Use a private directory outside the release.")
    if (a.output / (a.pid + ".json")).exists():
        p.error("Choose an unused output folder")
    cfg = json.loads(a.spec.read_text()) if a.spec else {}
    if a.package:
        cfg["package"] = str(a.package)
    lib = generate_fallback(a.root, a.pid, a.output, cfg)
    print(
        lib["part_id"],
        lib["count"],
        lib["screened"],
        [x["id"] for x in lib["candidates"]],
    )
