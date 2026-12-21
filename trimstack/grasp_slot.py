"""Stroke-1 grasp candidates with rack clearance as a sampling objective (development; simulation only).

Extends the library sampler in grasps.py without editing it (its hash is part of the library artifact keys). The
library sampler centres the wrist roll on the sampled surface normal and uses the full synergy opening; on a narrow
slot that puts the open digits against the boards above and beside the part (NOTES 28-29). This sampler keeps the
library's straight +x approach (the only approach the planner follows), screen and quality, and adds:
- wrist roll drawn over the full circle (side and inverted pinches) as well as the library's normal-centred roll;
- narrower pre-shapes: the open posture moved toward the closed one by a drawn fraction;
- a configurable surface band into the opening (grasp points along the part's length near the mouth); unlike the
  library it has no z floor, a 4 mm lower edge in every mode and area-only weighting (no decay with depth);
- admission on the hand-to-rack distance over the approach and closure at the nominal seated pose, before any
  dynamic test.
climb() searches all seven open and close joints and has no quality floor beyond the screen's; opening_kept and
roll_mode describe the sample before the climb.
Inputs are the CAD mesh, mass properties, the rack layout and the released hand MJCF, through grasp_bench.Bench.
No part-specific constants and no grasp IDs. Candidates are written to a new bank; the live libraries are never
touched. Bench frame (grasp_bench.Bench): X into the rack, Y left, Z up, origin at the slot mouth centre.
"""
import argparse
import copy
import json
from collections import Counter
from pathlib import Path

import numpy as np

from .grasp_bench import NAMES, Bench, Rot, T, pose
from .grasps import _clearance, _geometry, _prioritize, _rerank, _screen, _synergies, _validate

ROLL_MODES = ('normal', 'uniform')
MODES = ('aligned', 'wide', 'tucked')


def sample(b, seed, count, mode, band_m=(0.004, 0.063), roll_mode='uniform', narrow=(1.0, 1.0)):
    """grasps._sample with the roll distribution, pre-shape narrowing and surface band as parameters. narrow is the
    range of the fraction of the synergy opening kept (1 = library opening)."""
    if roll_mode not in ROLL_MODES:
        raise ValueError('unknown roll mode')
    if mode not in MODES:
        raise ValueError('unknown synergy mode')
    rng = np.random.default_rng(seed)
    tight = mode == 'aligned'
    inv = np.linalg.inv(b.T)
    tri = b.triangles @ b.T[:3, :3].T + b.T[:3, 3]
    norm = b.normals @ b.T[:3, :3].T
    xyz = tri.mean(axis=1)
    area = np.linalg.norm(np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0]), axis=1)
    allow = (xyz[:, 0] < band_m[1]) & (xyz[:, 0] > band_m[0]) & (np.abs(norm[:, 0]) < 0.7)
    if not allow.any():
        return [], Counter({'no-surface-in-band': count})
    weights = area * allow
    j = rng.choice(len(xyz), count, p=weights / weights.sum())
    p = xyz[j]
    normal = norm[j] * rng.choice([-1.0, 1.0], count)[:, None]
    if roll_mode == 'normal':
        roll = np.arctan2(normal[:, 2], normal[:, 1]) + rng.normal(0, 0.27 if tight else 0.44, count)
    else:
        roll = rng.uniform(-np.pi, np.pi, count)
    opened, closed, pitch, yaw = _synergies(rng, count, mode)
    keep = rng.uniform(narrow[0], narrow[1], count)[:, None]
    opened = closed + keep * (opened - closed)
    R = Rot.from_euler('xyz', np.stack([roll, pitch, yaw], axis=1))
    mat = R.as_matrix()
    q = opened
    l = -0.0458 * np.sin(q[:, 1]) - 0.036 * np.sin(q[:, 1] + q[:, 2])
    u = 0.0163 + 0.0458 * np.cos(q[:, 1]) + 0.036 * np.cos(q[:, 1] + q[:, 2])
    pad = np.array([0.0645 + l * np.cos(q[:, 0]), u, -l * np.sin(q[:, 0])]).T
    anchored = p + mat[:, :, 1] * (rng.uniform(0.014, 0.027, count) if tight else rng.uniform(0.0134, 0.021, count))[:, None]
    wrist = anchored - R.apply(pad)
    poses = np.c_[wrist, np.roll(R.as_quat(), 1, axis=1)]
    lim = b.limits
    in_range = ((np.minimum(opened, closed) >= lim[:, 0]) & (np.maximum(opened, closed) <= lim[:, 1])).all(axis=1)
    out, reasons = [], Counter()
    for i in range(count):
        if not in_range[i]:
            reasons['joint-limit'] += 1
            continue
        checked = _screen(b, poses[i], opened[i], closed[i])
        if isinstance(checked, str):
            reasons[checked] += 1
            continue
        quality, ts = checked
        out.append({
            'id': f'{b.pid}-s{seed}-{i}',
            'T_part_hand': (inv @ T(mat[i], wrist[i])).tolist(),
            'open': dict(zip(NAMES, opened[i].tolist())), 'close': dict(zip(NAMES, closed[i].tolist())),
            'approach_m': 0.08, 'quality': float(quality), 'validated': False,
            'opening_kept': float(keep[i, 0]), 'roll_mode': roll_mode,
            'contacts': [{'digit': ['thumb', 'index', 'middle'][k - 2], 'closure_fraction': a,
                          'point_part_m': (inv[:3, :3] @ pt + inv[:3, 3]).tolist(),
                          'normal_part': (inv[:3, :3] @ nv).tolist()} for k, (a, pt, nv) in ts.items()],
        })
    return out, reasons


def admit(b, candidates, rack_min_m):
    """Hand-to-rack distance over the straight approach and the closure at the nominal seated pose (grasps._clearance);
    candidates below rack_min_m are dropped. Returns (kept, Counter of reasons)."""
    kept, reasons = [], Counter()
    for c in candidates:
        digits, rack = _clearance(b, c)
        if digits < 0:
            reasons['self-crossing'] += 1
            continue
        if rack < rack_min_m:
            reasons['rack-below-admission'] += 1
            continue
        kept.append(dict(c, sampled_rack_lower_mm=round(1000 * float(rack), 3),
                         sampled_digit_lower_mm=round(1000 * float(digits), 3)))
    return kept, reasons


def climb(b, c, rng, iters=300, step=(0.002, 0.03, 0.05)):
    """Local search from a screened candidate: random wrist (position, rotation) and digit (open and close) steps
    that keep the library screen passing (grasps._screen: opposed thumb and finger, no palm or rack contact while
    closing, clear straight approach) and raise the hand-to-rack distance over the approach and closure
    (grasps._clearance). Returns the best candidate found (the input when nothing improves)."""
    lim = b.limits
    best = copy.deepcopy(c)
    H0 = b.T @ np.asarray(c['T_part_hand'])
    best_gap = float(_clearance(b, c)[1])
    inv = np.linalg.inv(b.T)
    for _ in range(iters):
        H = b.T @ np.asarray(best['T_part_hand'])
        dR = Rot.from_rotvec(rng.normal(0, step[1], 3)).as_matrix()
        Hn = T(dR @ H[:3, :3], H[:3, 3] + rng.normal(0, step[0], 3))
        qo = np.clip(np.array([best['open'][k] for k in NAMES]) + rng.normal(0, step[2], 7), lim[:, 0], lim[:, 1])
        qc = np.clip(np.array([best['close'][k] for k in NAMES]) + rng.normal(0, step[2], 7), lim[:, 0], lim[:, 1])
        pose0 = np.r_[Hn[:3, 3], np.roll(Rot.from_matrix(Hn[:3, :3]).as_quat(), 1)]
        checked = _screen(b, pose0, qo, qc)
        if isinstance(checked, str):
            continue
        trial = dict(best, T_part_hand=(inv @ Hn).tolist(), open=dict(zip(NAMES, qo.tolist())),
                     close=dict(zip(NAMES, qc.tolist())), quality=float(checked[0]))
        digits, rack = _clearance(b, trial)
        if digits >= 0 and rack > best_gap:
            ts = checked[1]
            trial['contacts'] = [{'digit': ['thumb', 'index', 'middle'][k - 2], 'closure_fraction': a,
                                  'point_part_m': (inv[:3, :3] @ pt + inv[:3, 3]).tolist(),
                                  'normal_part': (inv[:3, :3] @ nv).tolist()} for k, (a, pt, nv) in ts.items()]
            best, best_gap = trial, float(rack)
    best['climb_start_rack_mm'] = round(1000 * float(_clearance(b, c)[1]), 3)
    best['wrist_shift_mm'] = round(1000 * float(np.linalg.norm((b.T @ np.asarray(best['T_part_hand']))[:3, 3] - H0[:3, 3])), 2)
    return best


ROBUST_OFFSETS_M = .004   # hand offsets (each axis, both signs) over which the admission distance must hold


def robust_rack(b, c, offset=ROBUST_OFFSETS_M):
    """Smallest hand-to-rack distance over the straight approach and the closure (as grasps._clearance) with the
    hand shifted by +-offset along each bench axis: a stand-in for the base and part estimate errors."""
    h0 = pose(b.T @ np.asarray(c['T_part_hand']))
    q, r = [np.array([c[k][j] for j in NAMES]) for k in ('open', 'close')]
    worst = np.inf
    for shift in [np.zeros(3)] + [s * offset * e for e in np.eye(3) for s in (-1, 1)]:
        for t in np.linspace(-1, 1, 11):
            p = h0.copy()
            p[:3] += shift
            p[0] += min(0, t) * c['approach_m']
            b.update(p, q + max(0, t) * (r - q))
            worst = min(worst, b.gap(b.rack_pairs))
    return float(worst)


def build(root, pid, slot, pool, seed, rack_min_m, iters=1500, restarts=2, cap=40, validate=True):
    """Climb every screened sample (restarts with independent streams), keep those whose robust rack distance
    reaches rack_min_m, then the library's own closure variants, wrist-moment and rack checks (grasps._geometry),
    cluster prioritisation (_prioritize), two-profile bench draws and stress cases (_validate) and the library
    score (_rerank). Returns a bank dict in the library format."""
    b = Bench(root, pid, spec={'source_slot': slot})
    b.settle()
    ids = [c['id'] for c in pool]
    if len(set(ids)) != len(ids):
        raise ValueError('duplicate candidate ids in the pool')
    rng = np.random.default_rng(seed)
    climbed, reasons = [], Counter()
    for c in pool:
        best = max((climb(b, c, rng, iters) for _ in range(restarts)), key=lambda x: float(_clearance(b, x)[1]))
        rob = robust_rack(b, best)
        if rob < rack_min_m:
            reasons['robust-rack-below-admission'] += 1
            continue
        climbed.append(dict(best, id=best['id'] + '-k', robust_rack_mm=round(1000 * rob, 3)))
    spec = {'source_slot': slot}
    geo, rejected = _geometry(b, climbed, spec)
    reasons.update(Counter('geometry:' + x['reason'] for x in rejected))
    kept = []
    for c in geo:   # the closure variants follow their own joint paths: measure each one
        rob = robust_rack(b, c)
        if rob < rack_min_m:
            reasons['variant-robust-rack-below-admission'] += 1
            continue
        kept.append(dict(c, robust_rack_mm=round(1000 * rob, 3)))
    geo = kept
    commands = _prioritize(geo, cap)
    reports = _validate(root, pid, spec, commands) if validate else []
    retained = _rerank(commands, reports) if validate else commands
    return dict(part=pid, slot=slot, seed=seed, rack_min_m=rack_min_m, robust_offset_m=ROBUST_OFFSETS_M,
                iters=iters, restarts=restarts, pool=len(pool), climbed_admitted=len(climbed),
                closure_commands=len(geo), bench_budget=len(commands), reasons=dict(reasons),
                status='bench short draws and stress, as the library' if validate else 'geometry only',
                candidates=retained, bench_reports=reports)


def generate(root, pid, slot, program, rack_min_m):
    b = Bench(root, pid, spec={'source_slot': slot})
    b.settle()
    cands, reasons = [], Counter()
    for seed, n, mode, roll_mode, k0, k1, band_hi in program:
        c, r = sample(b, seed, n, mode, (0.004, band_hi), roll_mode, (k0, k1))
        reasons.update({f'{seed}:{k}': v for k, v in r.items()})
        c, r = admit(b, c, rack_min_m)
        reasons.update({f'{seed}:{k}': v for k, v in r.items()})
        cands += c
    return dict(part=pid, slot=slot, rack_min_m=rack_min_m, program=[list(p) for p in program],
                T_bench_part=b.T.tolist(), candidates=cands, reasons=dict(reasons))


def admitted(root, pid, slot, sources, rack_min_m):
    """The stroke-1 set: every candidate from the sources (the live library and generated banks alike) whose robust
    rack distance reaches rack_min_m at the settled nominal pose. One criterion for all; no IDs are named."""
    b = Bench(root, pid, spec={'source_slot': slot})
    b.settle()
    seen, out, measured = set(), [], []
    for src in sources:
        if src.get('part_id', src.get('part', pid)) != pid:
            raise ValueError('source is for another part')
        for c in src['candidates']:
            if c['id'] in seen:
                raise ValueError('duplicate candidate id across sources')
            seen.add(c['id'])
            rob = robust_rack(b, c)
            measured.append([c['id'], round(1000 * rob, 3)])
            if rob >= rack_min_m:
                out.append(dict(c, robust_rack_mm=round(1000 * rob, 3)))
    return dict(part_id=pid, slot=slot, count=len(out), rack_min_m=rack_min_m, robust_offset_m=ROBUST_OFFSETS_M,
                source='grasp_slot.admitted', measured=measured, candidates=out)


def _claim(path):
    """Create the output file exclusively before any compute, so an existing bank is never overwritten."""
    out = Path(path)
    if not out.parent.is_dir():
        raise SystemExit('output directory does not exist')
    try:
        return open(out, 'x')
    except FileExistsError:
        raise SystemExit('refusing to overwrite an existing bank')


def main():
    ap = argparse.ArgumentParser(description='stroke-1 slot-clearance grasp candidates (dev)')
    sub = ap.add_subparsers(dest='cmd', required=True)
    g = sub.add_parser('sample', help='sample, screen and admit on the nominal rack distance')
    g.add_argument('--program', required=True,
                   help='seed:count:mode:roll_mode:keep_lo:keep_hi:band_hi, comma separated, distinct seeds')
    g.add_argument('--rack-min', type=float, default=0.005)
    k = sub.add_parser('build', help='climb, robust admission, closure variants, bench draws and rerank')
    k.add_argument('--pool', required=True, action='append', help='a sample output to pool (repeat)')
    k.add_argument('--seed', type=int, required=True)
    k.add_argument('--rack-min', type=float, required=True)
    k.add_argument('--iters', type=int, default=1500)
    k.add_argument('--restarts', type=int, default=2)
    k.add_argument('--cap', type=int, default=40)
    m = sub.add_parser('admit', help='stroke-1 set: robust rack admission over libraries and banks')
    m.add_argument('--source', required=True, action='append', help='a library or bank json (repeat)')
    m.add_argument('--rack-min', type=float, required=True)
    for x in (g, k, m):
        x.add_argument('root')
        x.add_argument('part')
        x.add_argument('slot')
        x.add_argument('out')
    a = ap.parse_args()
    if a.cmd == 'sample':
        program = []
        for x in a.program.split(','):
            s, n, mode, rm, k0, k1, bh = x.split(':')
            if mode not in MODES or rm not in ROLL_MODES:
                raise SystemExit('unknown mode in program')
            program.append((int(s), int(n), mode, rm, float(k0), float(k1), float(bh)))
        if len({p[0] for p in program}) != len(program):
            raise SystemExit('seeds must be distinct (they form the candidate ids)')
        run = lambda: generate(a.root, a.part, a.slot, program, a.rack_min)
    elif a.cmd == 'admit':
        sources = [json.loads(Path(p).read_text()) for p in a.source]
        run = lambda: admitted(a.root, a.part, a.slot, sources, a.rack_min)
    else:
        pool = []
        for p in a.pool:
            d = json.loads(Path(p).read_text())
            if d.get('part') != a.part or d.get('slot') != a.slot:
                raise SystemExit('pool file was sampled for another part or slot')
            pool += d['candidates']
        run = lambda: build(a.root, a.part, a.slot, pool, a.seed, a.rack_min, a.iters, a.restarts, a.cap)
    f = _claim(a.out)
    try:
        with f:
            res = run()
            f.write(json.dumps(res, indent=1))
    except BaseException:
        out = Path(a.out)   # only the empty file this run claimed; a partly written one is kept for inspection
        if out.stat().st_size == 0:
            out.unlink()
        raise
    print(len(res['candidates']), res.get('reasons', ''))


if __name__ == '__main__':
    main()
