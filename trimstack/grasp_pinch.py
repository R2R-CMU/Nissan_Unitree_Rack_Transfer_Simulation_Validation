"""Exploratory two-pad inverse search for apertures where the three-digit approach fails.

No slot-, ID- or family-specific waypoints. The search derives two desired pad centers
from a section of the visual surface and adjusts all 13 wrist + finger coordinates.
Use on a geometry class left empty by the regular search. All commands remain diagnostic.
"""

import argparse
import json
from collections import Counter
from pathlib import Path

import mujoco as mj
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


TAIL_CAD_MAX_MM = -211.0   # CAD x of the trailing tail band (the trailing ~15 mm; body frame, origin at bbox centre)


def tail_sections(b, tail_max_mm=TAIL_CAD_MAX_MM, step_mm=2.0, z_offsets_mm=(0.0, 3.0, -4.0)):
    """Two-pad section pairs on the CAD tail band (x <= tail_max_mm, down to the extreme trailing end).

    Unlike wall_targets (bench-frame x near the part's minimum x), the section x is taken in the CAD body frame
    and the patch is selected in CAD x, world z and world y. Tests per section: at least 8 vertices, lateral
    span 5 < hi-lo < 4 rf (both pads opposed across the section), and a flat section (the x and CAD x extents
    of the patch each <= 4.2 mm). Pads: thumb at x-2, finger at x-6 mm, offset in y by the pad radius + 3 mm
    (as wall_targets). Returns [(target, meta)] with target in bench metres, meta in mm."""
    cad = 1000 * b.verts[:, 0]
    v = 1000 * (b.verts @ b.T[:3, :3].T + b.T[:3, 3])
    rt, rf = 1000 * b.m.geom_size[b.curr[:2], 0]
    band = cad <= tail_max_mm + 1e-6
    if not band.any():
        raise ValueError('no CAD vertices in the tail band')
    xmin = cad.min()
    xs = np.unique(np.r_[np.arange(tail_max_mm, xmin, -step_mm), xmin + 0.5])[::-1]
    z_med = float(np.median(v[band, 2]))
    y_mid = float(np.median(v[band, 1]))
    out = []
    for x_c in xs:
        for dz in z_offsets_mm:
            z0 = 2 * np.round((z_med + dz) / 2)
            mask = band & (abs(cad - x_c) <= 2.1) & (abs(v[:, 2] - z0) <= 2.1) & (abs(v[:, 1] - y_mid) < 3.5 * rf)
            patch = v[mask]
            if len(patch) < 8:
                continue
            lo, hi = patch[:, 1].min(), patch[:, 1].max()
            span_x = float(np.ptp(patch[:, 0]))
            span_cad = float(np.ptp(cad[mask]))
            if not 5 < hi - lo < 4 * rf or span_x > 4.2 or span_cad > 4.2:
                continue
            x = 2 * np.round(float(np.median(patch[:, 0])) / 2)
            for sign, high, low in ((1, hi, lo), (-1, lo, hi)):
                yt = 2 * np.round((high + sign * (rt + 3)) / 2)
                yf = 2 * np.round((low - sign * (rf + 3)) / 2)
                target = 0.001 * np.array([[x - 2, yt, z0], [x - 6, yf, z0 + 1]])
                meta = dict(x_cad_mm=float(x_c), z_world_mm=float(z0), y_span_mm=round(float(hi - lo), 2),
                            x_world_span_mm=round(span_x, 2), sign=sign, n_vertices=int(len(patch)))
                out.append((target, meta))
    return out


def tail_limits(target):
    """13 search limits centred on a tail target (bench frame): wrist x from 16 cm behind to 6 cm ahead of the
    thumb pad, y and z +-12 cm, euler and finger ranges as DEFAULT_LIMITS."""
    xt = float(target[0][0])
    yc = float(target[:, 1].mean())
    zt = float(target[0][2])
    lim = list(DEFAULT_LIMITS)
    lim[0] = (xt - 0.16, xt + 0.06)
    lim[1] = (yc - 0.12, yc + 0.12)
    lim[2] = (zt - 0.12, zt + 0.12)
    return lim


def tail_bench(root, pid, rest_world, frame_world, spec=None):
    """Bench with no fixture geoms, the part at a given world pose (wxyz). frame_world: the origin of the bench frame
    (bench = world - frame_world). Returns the Bench (its trim body set to the pose and forward-computed)."""
    spec = dict(spec or {})
    spec.setdefault('source_slot', 'S15')
    spec.setdefault('no_rack', True)   # callers may pass no_rack False to screen against the rack (default unchanged)
    b = Bench(root, pid, spec=spec)
    rest = np.asarray(rest_world, float).copy()
    rest[:3] = rest[:3] - np.asarray(frame_world, float)
    b.d.qpos[-7:] = rest
    b.d.qvel[:] = 0.0
    mj.mj_forward(b.m, b.d)
    b.T = Tq(b.d.qpos[-7:])
    return b


TAIL_APPROACHES = ((0.0, 0.0, -1.0), (0.0, 1.0, 0.0), (0.0, -1.0, 0.0), (1.0, 0.0, 0.0), (-1.0, 0.0, 0.0))


def tail_bank(b, seeds=SEEDS, max_sections=2, sections=None, approaches=TAIL_APPROACHES,
              offsets=(0.03, 0.06, 0.09, 0.12)):
    """Pinch search at the given tail sections. A candidate is kept when the open hand can back off along one of
    `approaches` (wrist sampled at `offsets` behind the grasp pose; the first clear direction is recorded). Returns
    (bank, rejects, evals)."""
    if sections is None:
        sections = tail_sections(b)
    sections = sections[:max_sections]
    targets = [t for t, _ in sections]
    meta_by_target = {i: m for i, (_, m) in enumerate(sections)}
    bank, rejects, evals = [], Counter(), 0
    inv = np.linalg.inv(b.T)
    for j, target in enumerate(targets):
        for seed in seeds:
            h, q, n = _inverse(b, target, seed, limits=tail_limits(target), z_pocket=False)
            evals += n
            for digit in (0, 1):
                shut = q.copy()
                shut[1:3] -= 0.22
                shut[3 + 2 * digit : 5 + 2 * digit] += 0.25
                shut = np.clip(shut, b.limits[:, 0], b.limits[:, 1])
                # accept the first approach direction (in the given order) whose open-hand path is clear
                checked, used = "no approach", None
                for u in approaches:
                    checked = _screen(b, h, q, shut, approach=u, offsets=offsets)
                    if not isinstance(checked, str):
                        used = list(u)
                        break
                if isinstance(checked, str):
                    rejects[checked] += 1
                    continue
                grade, hits = checked
                contacts = [
                    {
                        "digit": ["thumb", "index", "middle"][i - 2],
                        "closure_fraction": a,
                        "point_part_m": (inv[:3, :3] @ pt + inv[:3, 3]).tolist(),
                        "normal_part": (inv[:3, :3] @ d_).tolist(),
                    }
                    for i, (a, pt, d_) in hits.items()
                ]
                bank.append(
                    {
                        "id": f"{b.pid}-tail-{j}-{seed}-{digit}",
                        "section": meta_by_target[j],
                        "approach_clear": used,
                        "h_bench": h.tolist(),
                        "T_wrist_part": (np.linalg.inv(Tq(h)) @ b.T).tolist(),
                        "open": dict(zip(NAMES, q.tolist(), strict=True)),
                        "close": dict(zip(NAMES, shut.tolist(), strict=True)),
                        "quality": float(grade),
                        "approach_m": 0.08,
                        "contacts": contacts,
                        "validated": False,
                    }
                )
    return bank, rejects, evals


def pad_surface_mm(b, cand, cap_m=0.02):
    """Distance (mm) from each pad to the part at the contact closure of that digit (the closure fraction where the
    digit first touched). Pads: thumb, index, middle. None when the digit has no contact record."""
    h = np.asarray(cand['h_bench'], float)
    op = np.array([cand['open'][k] for k in NAMES])
    cl = np.array([cand['close'][k] for k in NAMES])
    trim = [g for g in range(b.m.ngeom) if b.groups[g] == 5]
    out = {}
    fromto = np.zeros(6)
    for c in cand['contacts']:
        t = c['closure_fraction']
        b.update(h, op + t * (cl - op))
        g = int(b.curr[['thumb', 'index', 'middle'].index(c['digit'])])
        out[c['digit']] = round(1e3 * min(mj.mj_geomDistance(b.m, b.d, g, k, cap_m, fromto) for k in trim), 2)
    return out


DEFAULT_LIMITS = [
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


def _inverse(b, target, seed, limits=None, z_pocket=True):
    """limits: 13 (lo, hi) pairs (default DEFAULT_LIMITS, the source-slot search box). z_pocket: keep the
    digit pocket penalty in z (off for a search whose pads sit outside the source slot's z half-height)."""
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
            if z_pocket:
                val += max(0, min(p[0] + 0.015, abs(p[2]) - zmax)) ** 2 * 20
            val += max(0, min(p[0] + 0.015, abs(p[1]) - ymax)) ** 2 * 20
        a, z = b.hits()
        hit = b.d.contact.dist[(a != 0) | (z != 5)]
        val += max(0, 0.001 - hit.min()) ** 2 * 14 if len(hit) else 0.0
        return val * 1e6

    result = differential_evolution(
        cost, DEFAULT_LIMITS if limits is None else limits, maxiter=175, popsize=7, seed=seed, polish=True
    )
    h, q = gen(result.x)
    return h, q, result.nfev


def search(b, seeds=SEEDS, max_sections=2, targets=None, limits_for=None, z_pocket=True):
    """Default: wall_targets (unchanged). targets: explicit pad-pair list (e.g. tail_targets); limits_for(target)
    gives the 13 search limits for that target (None: the default box)."""
    if targets is None:
        targets = list(wall_targets(b))[:max_sections]
    else:
        targets = list(targets)[:max_sections]
    if not targets:
        raise ValueError("No paired near-mouth section in this orientation")
    bank = []
    rejects = Counter()
    evals = 0
    inv = np.linalg.inv(b.T)
    for j, target in enumerate(targets):
        for seed in seeds:
            h, q, n = _inverse(
                b, target, seed,
                limits=None if limits_for is None else limits_for(target),
                z_pocket=z_pocket,
            )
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


# ---- three-pad family (thumb opposing both index and middle, all three loaded) ----
# Added without changing the two-pad search: tail_bank, search and _inverse are untouched.

def three_pad_targets(first, other, spread_mm=8.0):
    """Thumb, index and middle pad targets (bench frame, m). The index and middle pads are placed on the opposing
    point, spread +/- spread_mm/2 along the tail (bench x), so the two opposing digits are loaded across the tail."""
    s = 0.5e-3 * float(spread_mm)
    other = np.asarray(other, float)
    return [np.asarray(first, float), other + np.array([s, 0.0, 0.0]), other - np.array([s, 0.0, 0.0])]


def three_pad_cost(pads, targets):
    """Sum of squared pad-to-target distances, thumb/index/middle in the order given (pads[0..2] = thumb, index, middle)."""
    pads = np.asarray(pads, float)
    return float(sum(np.sum((pads[i] - np.asarray(targets[i], float)) ** 2) for i in range(3)))


def solve_three_pad(pads_of, targets, limits, seed, penalty=None, maxiter=175, popsize=7):
    """Least-squares inverse for three pads over box limits (differential evolution, as _inverse).
    pads_of(x) -> (3, 3) pad positions for the 13-vector x (it may update the model as a side effect).
    penalty(x, pads) -> extra cost (joint-limit-safe penalties, clearance terms); optional.
    Returns (x, cost, nfev)."""
    def cost(x):
        pads = pads_of(x)
        val = three_pad_cost(pads, targets)
        if penalty is not None:
            val += penalty(x, pads)
        return val * 1e6
    result = differential_evolution(cost, limits, maxiter=maxiter, popsize=popsize, seed=seed, polish=True)
    return result.x, float(result.fun) / 1e6, result.nfev


def _inverse3(b, targets, seed, limits=None):
    """Three-pad inverse on the bench (no z-pocket term; the tail search runs with z_pocket off)."""
    ymax = np.floor((b.half[1] - 0.016) * 1000) / 1000

    def gen(x):
        h = np.r_[x[:3], np.roll(Rot.from_euler("xyz", x[3:6]).as_quat(), 1)]
        b.update(h, x[6:])
        return h, x[6:]

    def pads_of(x):
        gen(x)
        return b.d.geom_xpos[b.curr].copy()

    def penalty(x, pads):
        val = 0.0
        for p in pads:
            val += max(0, min(p[0] + 0.015, abs(p[1]) - ymax)) ** 2 * 20
        a, z = b.hits()
        hit = b.d.contact.dist[(a != 0) | (z != 5)]
        val += max(0, 0.001 - hit.min()) ** 2 * 14 if len(hit) else 0.0
        return val

    x, fun, nfev = solve_three_pad(pads_of, targets, DEFAULT_LIMITS if limits is None else limits, seed, penalty=penalty)
    h, q = gen(x)
    return h, q, nfev, float(np.sqrt(max(three_pad_cost(pads_of(x), targets), 0.0) / 3.0) * 1e3)   # residual: RMS pad error, mm


def tail3_approaches(angles_deg=(0, -10, 10, -20, 20)):
    """Hand motion directions (the convention of grasps._screen: the wrist starts behind pose0 along -approach): from above
    through the mouth (-z, the hand moves down), and from the two open sides (+/-y), each rotated about the tail axis
    (bench x) by the given angles."""
    out = []
    for base in ((0.0, 0.0, -1.0), (0.0, 1.0, 0.0), (0.0, -1.0, 0.0)):
        for ang in angles_deg:
            r = Rot.from_euler('x', ang, degrees=True).as_matrix() @ np.asarray(base, float)
            out.append(tuple(float(v) for v in r))
    return tuple(out)


TAIL3_ASSIGNMENTS = ('index_plus_x', 'index_minus_x')


def clip_tail_targets(targets, target_pair):
    """Clip the index/middle targets to the tail extent: the x range spanned by the section's two points, padded by 12 mm."""
    xs = [float(target_pair[0][0]), float(target_pair[1][0])]
    lo, hi = min(xs) - 0.012, max(xs) + 0.012
    out = []
    for t in targets:
        t = np.asarray(t, float).copy()
        t[0] = min(max(t[0], lo), hi)
        out.append(t)
    return out


def tail3_bank(b, seeds=SEEDS, max_sections=2, sections=None, approaches=None,
               offsets=(0.03, 0.06, 0.09, 0.12), spreads_mm=(6.0, 10.0, 14.0), assignments=TAIL3_ASSIGNMENTS):
    """Three-pad tail search: for each tail section, seed and spread, solve the thumb + index + middle inverse and keep the
    candidate when the open hand backs off along one approach. Returns (bank, rejects, evals); ids are '<pid>-tail3-...'."""
    if sections is None:
        sections = tail_sections(b)
    sections = sections[:max_sections]
    meta_by_target = {i: m for i, (_, m) in enumerate(sections)}
    bank, rejects, evals = [], Counter(), 0
    inv = np.linalg.inv(b.T)
    for j, (target, _) in enumerate(sections):
        first, other = target[0], target[1]
        approaches_j = tail3_approaches() if approaches is None else approaches
        for spread in spreads_mm:
          for asg in assignments:
            tg = three_pad_targets(first, other, spread)
            if asg == 'index_minus_x':                  # swapped: index at -x, middle at +x
                tg = [tg[0], tg[2], tg[1]]
            tg = clip_tail_targets(tg, target)
            for seed in seeds:
                h, q, n, resid = _inverse3(b, tg, seed, limits=tail_limits(target))
                evals += n
                shut = q.copy()
                shut[1:3] -= 0.22                  # thumb opposes
                shut[3:7] += 0.25                  # index and middle both close
                shut = np.clip(shut, b.limits[:, 0], b.limits[:, 1])
                checked, used = "no approach", None
                for u in approaches_j:
                    checked = _screen(b, h, q, shut, approach=u, offsets=offsets)
                    if not isinstance(checked, str):
                        used = [float(v) for v in u]
                        break
                if isinstance(checked, str):
                    rejects[checked] += 1
                    continue
                grade, hits = checked
                contacts = [
                    {
                        "digit": ["thumb", "index", "middle"][i - 2],
                        "closure_fraction": a,
                        "point_part_m": (inv[:3, :3] @ pt + inv[:3, 3]).tolist(),
                        "normal_part": (inv[:3, :3] @ d_).tolist(),
                    }
                    for i, (a, pt, d_) in hits.items()
                ]
                bank.append({
                    "id": f"{b.pid}-tail3-{j}-{int(spread)}-{asg}-{seed}",
                    "ik_residual_mm": round(resid, 3),
                    "assignment": asg,
                    "family": "tri",
                    "spread_mm": spread,
                    "section": meta_by_target[j],
                    "approach_clear": used,
                    "h_bench": h.tolist(),
                    "T_wrist_part": (np.linalg.inv(Tq(h)) @ b.T).tolist(),
                    "open": dict(zip(NAMES, q.tolist(), strict=True)),
                    "close": dict(zip(NAMES, shut.tolist(), strict=True)),
                    "quality": float(grade),
                    "approach_m": 0.08,
                    "contacts": contacts,
                    "validated": False,
                })
    return bank, rejects, evals
