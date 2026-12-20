"""Windowed grasp candidates for a partly pulled part (development; simulation only).

Extends the library sampler in grasps.py without editing it (its hash is part of the library artifact keys):
- the surface window is derived from the part's CAD, its centre of mass (com_m), the slot mouth plane and the pull
  d1, instead of the fixed near-mouth band;
- the approach direction is a parameter (bench frame: 'front' = +x into the rack, 'top' = -z downward), so the
  hand can reach a part section that already sits outside the mouth without pointing its fingers at the rack.

Inputs are the CAD mesh, mass properties, the rack layout and the released hand MJCF, through grasp_bench.Bench.
No part-specific constants. Candidates are written to a new bank; the live libraries are never touched.
Bench frame (grasp_bench.Bench): X into the rack, Y left, Z up, origin at the slot mouth centre.
"""
import argparse
import json
from collections import Counter
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation as Rot

import mujoco as mj

from .grasp_bench import NAMES, Bench, T, Tq
from .grasps import _synergies

APPROACH = {'front': np.array([1., 0., 0.]), 'top': np.array([0., 0., -1.]), 'bottom': np.array([0., 0., 1.])}


def approach_rotation(name):
    """Rotation taking the hand approach axis (+x in the hand frame) onto the bench approach direction."""
    a = APPROACH[name]
    if np.allclose(a, [1., 0., 0.]):
        return np.eye(3)
    v = np.cross([1., 0., 0.], a)
    ang = np.arccos(np.clip(a[0], -1., 1.))
    return Rot.from_rotvec(v / np.linalg.norm(v) * ang).as_matrix()


def window(b, com_band_m=.08, mouth_margin_m=.01):
    """Bench-x interval of part surface that is both within com_band_m of the CoM (along x) and at least
    mouth_margin_m outside the mouth plane (x < 0). Returns (lo, hi, x_com) or None if empty."""
    com = (b.T @ np.r_[np.asarray(b.meta['com_m'], float), 1.])[:3]
    lo, hi = com[0] - com_band_m, min(com[0] + com_band_m, -mouth_margin_m)
    return (float(lo), float(hi), float(com[0])) if hi > lo else None


def screen(b, pose0, openq, closeq, approach):
    """grasps._screen with the approach-clearance test taken along the given approach direction (library rules
    otherwise: palm contact during closing rejects the candidate; thumb plus a finger, opposition > 0.32)."""
    d = b.d

    def query(p, q):
        b.update(p, q)
        return b.hits()

    a, z = query(pose0, openq)
    if ((a == 0) & (z != 5)).any():
        return 'fixture'
    if (a > 0).any():
        return 'open-contact'
    for offset in (0.022, 0.044, 0.068):
        p = pose0.copy()
        p[:3] = pose0[:3] - offset * approach
        a, z = query(p, openq)
        if ((a != 0) | (z != 5)).any():
            return 'blocked-approach'
    touched = {}
    for t in (0.15, 0.30, 0.45, 0.60, 0.78, 1.0):
        a, z = query(pose0, openq + t * (closeq - openq))
        if ((a == 0) & (z != 5)).any():
            return 'closing-on-rack'
        if (a == 1).any():
            return 'palm-contact'
        for j in np.unique(a[a >= 2]):
            if j in touched:
                continue
            ids = np.flatnonzero(a == j)
            sel = ids[np.argmin(d.contact.dist[ids])]
            normal = d.contact.frame[sel, :3].copy()
            if b.groups[d.contact.geom[sel, 0]] == 5:
                normal = -normal
            touched[int(j)] = [float(t), d.contact.pos[sel].copy(), normal]
        if len(touched) == 3:
            break
    if not (2 in touched and len(touched) >= 2):
        return 'one-sided'
    fingers = [j for j in touched if j != 2]
    thumb = touched[2]
    opp = np.array([-(thumb[2] @ touched[j][2]) for j in fingers])
    if opp.max() < 0.32:
        return 'oblique'
    quality = 1.5 * opp.mean() + 0.5 * len(fingers) - np.std([t[0] for t in touched.values()])
    return float(quality), touched


def sample(b, seed, count, mode, region, approach_name):
    """grasps._sample with a derived surface window and a chosen approach direction."""
    rng = np.random.default_rng(seed)
    tight = mode == 'aligned'
    inv = np.linalg.inv(b.T)
    A = approach_rotation(approach_name)
    a_dir = APPROACH[approach_name]
    tri = b.triangles @ b.T[:3, :3].T + b.T[:3, 3]
    norm = b.normals @ b.T[:3, :3].T
    xyz = tri.mean(axis=1)
    area = np.linalg.norm(np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0]), axis=1)
    allow = (xyz[:, 0] > region[0]) & (xyz[:, 0] < region[1]) & (np.abs(norm @ a_dir) < 0.7)
    if not allow.any():
        return [], Counter({'no-surface-in-window': count})
    weights = area * allow
    j = rng.choice(len(xyz), count, p=weights / weights.sum())
    p = xyz[j]
    normal = norm[j] * rng.choice([-1.0, 1.0], count)[:, None]
    n_local = normal @ A                      # normal in the approach-aligned frame
    roll = np.arctan2(n_local[:, 2], n_local[:, 1]) + rng.normal(0, 0.27 if tight else 0.44, count)
    opened, closed, pitch, yaw = _synergies(rng, count, mode)
    R = Rot.from_matrix(A) * Rot.from_euler('xyz', np.stack([roll, pitch, yaw], axis=1))
    mat = R.as_matrix()
    q = opened
    l = -0.0458 * np.sin(q[:, 1]) - 0.036 * np.sin(q[:, 1] + q[:, 2])
    u = 0.0163 + 0.0458 * np.cos(q[:, 1]) + 0.036 * np.cos(q[:, 1] + q[:, 2])
    pad = np.array([0.0645 + l * np.cos(q[:, 0]), u, -l * np.sin(q[:, 0])]).T
    anchored = p + mat[:, :, 1] * (rng.uniform(0.014, 0.027, count) if tight else rng.uniform(0.0134, 0.021, count))[:, None]
    xyz_h = anchored - R.apply(pad)
    poses = np.c_[xyz_h, np.roll(R.as_quat(), 1, axis=1)]
    limits = b.limits
    in_range = ((np.minimum(opened, closed) >= limits[:, 0]) & (np.maximum(opened, closed) <= limits[:, 1])).all(axis=1)
    out, reasons = [], Counter()
    a_part = (inv[:3, :3] @ a_dir).tolist()
    for i in range(count):
        if not in_range[i]:
            reasons['joint-limit'] += 1
            continue
        checked = screen(b, poses[i], opened[i], closed[i], a_dir)
        if isinstance(checked, str):
            reasons[checked] += 1
            continue
        quality, ts = checked
        H = inv @ T(mat[i], xyz_h[i])
        pre = H.copy()
        pre[:3, 3] -= 0.08 * np.asarray(a_part)
        out.append({
            'id': f'{b.pid}-w{approach_name[0]}{seed}-{i}',
            'T_part_hand': H.tolist(), 'T_part_pregrasp': pre.tolist(),
            'open': dict(zip(NAMES, opened[i].tolist())), 'close': dict(zip(NAMES, closed[i].tolist())),
            'approach_m': 0.08, 'approach_part': a_part, 'approach_name': approach_name,
            'quality': quality, 'validated': False, 'grasp_class': 'pinch',
            'contacts': [{'digit': ['thumb', 'index', 'middle'][k - 2], 'closure_fraction': t0,
                          'point_part_m': (inv[:3, :3] @ pt + inv[:3, 3]).tolist()}
                         for k, (t0, pt, _) in ts.items()],
        })
    return out, reasons


# Palm-support (cradle) class. Hand-model facts used (read from the released MJCF): the digits curl toward hand +y,
# the palm pad's working face is the +y face of the palm geom, and the thumb closes toward it from +y.
PALM_FACE_Y = 0.017
PALM_X = (0.06, 0.11)
PALM_Z = 0.02
PALM_REACH_M = 0.010   # closed hand: palm-part surface distance at most this (the palm must be able to bear)


def palm_geoms(b):
    """Palm-pad geoms: collidable hand-body geoms whose bounding-box centre lies forward of PALM_X[0] in the hand
    frame (excludes the wrist housing, which is also group 1)."""
    m, out = b.m, []
    for g in np.flatnonzero(b.groups == 1):
        if m.geom_contype[g] == 0:
            continue
        R = np.empty(9)
        mj.mju_quat2Mat(R, m.geom_quat[g])
        centre = m.geom_pos[g] + R.reshape(3, 3) @ m.geom_aabb[g, :3]
        if centre[0] >= PALM_X[0]:
            out.append(int(g))
    if not out:
        raise RuntimeError('no palm-pad geom found')
    return out


def palm_pairs(b):
    palm = palm_geoms(b)
    part = [g for g in np.flatnonzero(b.groups == 5) if b.m.geom_contype[g] > 0]
    return [(i, j) for i in palm for j in part]


def exposed_below(tri, point, skip, eps=1e-4):
    """True if a vertical ray from point downward meets no other triangle of the mesh (the face is exterior from
    below, so a palm can reach it). Moller-Trumbore against all triangles; tri is (n, 3, 3) in bench frame."""
    o = point - np.array([0., 0., eps])
    d = np.array([0., 0., -1.])
    e1, e2 = tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0]
    h = np.cross(d, e2)
    a = np.einsum('ij,ij->i', e1, h)
    ok = np.abs(a) > 1e-12
    f = np.zeros_like(a)
    f[ok] = 1.0 / a[ok]
    s = o - tri[:, 0]
    u = f * np.einsum('ij,ij->i', s, h)
    q = np.cross(s, e1)
    v = f * (q @ d)
    t = f * np.einsum('ij,ij->i', e2, q)
    hit = ok & (u >= 0) & (v >= 0) & (u + v <= 1) & (t > eps)
    hit[skip] = False
    return not hit.any()


def screen_cradle(b, pose0, openq, closeq, retreat, palm_dir):
    """Cradle screen: open hand clear of rack and part, retreat path clear, closing sweep free of rack contact,
    palm within reach of the part, and at least one digit pushing against the palm (opposition > 0.32)."""
    d = b.d

    def query(p, q):
        b.update(p, q)
        return b.hits()

    a, z = query(pose0, openq)
    if ((a == 0) & (z != 5)).any():
        return 'fixture'
    if (a > 0).any():
        return 'open-contact'
    for offset in (0.022, 0.044, 0.068):
        p = pose0.copy()
        p[:3] = pose0[:3] + offset * retreat
        a, z = query(p, openq)
        if ((a != 0) | (z != 5)).any():
            return 'blocked-approach'
    touched, palm = {}, False
    for t in (0.15, 0.30, 0.45, 0.60, 0.78, 1.0):
        a, z = query(pose0, openq + t * (closeq - openq))
        if ((a == 0) & (z != 5)).any():
            return 'closing-on-rack'
        palm |= bool(((a == 1) & (z == 5)).any())
        for j in np.unique(a[(a >= 2) & (z == 5)]):
            if j in touched:
                continue
            ids = np.flatnonzero((a == j) & (z == 5))
            sel = ids[np.argmin(d.contact.dist[ids])]
            normal = d.contact.frame[sel, :3].copy()
            if b.groups[d.contact.geom[sel, 0]] == 5:
                normal = -normal
            touched[int(j)] = [float(t), d.contact.pos[sel].copy(), normal]
    if not touched:
        return 'no-digit'
    if b.gap(palm_pairs(b), PALM_REACH_M + 0.01) > PALM_REACH_M:
        return 'palm-out-of-reach'
    opp = {j: -(v[2] @ palm_dir) for j, v in touched.items()}
    if max(opp.values()) < 0.32:
        return 'no-digit-against-palm'
    quality = 1.5 * max(opp.values()) + 0.5 * sum(o > 0.32 for o in opp.values())
    return float(quality), touched, palm


def sample_cradle(b, seed, count, region):
    """Palm placed 2-8 mm under a downward-facing surface patch in the window (the face that can bear weight on
    the palm); hand azimuth about the face normal uniform; thumb raised when open, closing onto the top side."""
    rng = np.random.default_rng(seed)
    inv = np.linalg.inv(b.T)
    tri = b.triangles @ b.T[:3, :3].T + b.T[:3, 3]
    norm = b.normals @ b.T[:3, :3].T
    xyz = tri.mean(axis=1)
    area = np.linalg.norm(np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0]), axis=1)
    allow = (xyz[:, 0] > region[0]) & (xyz[:, 0] < region[1]) & (norm[:, 2] < -0.7)
    if not allow.any():
        return [], Counter({'no-downward-surface-in-window': count})
    weights = area * allow
    j = rng.choice(len(xyz), count, p=weights / weights.sum())
    lim = b.limits
    out, reasons = [], Counter()
    exposed = {}
    for i in range(count):
        p, n = xyz[j[i]], norm[j[i]] / np.linalg.norm(norm[j[i]])
        if j[i] not in exposed:
            exposed[j[i]] = exposed_below(tri, p, j[i])
        if not exposed[j[i]]:
            reasons['not-exterior'] += 1
            continue
        y = -n
        ref = np.array([1., 0., 0.]) if abs(y[0]) < 0.9 else np.array([0., 1., 0.])
        x0 = np.cross(y, ref)
        x0 /= np.linalg.norm(x0)
        ang = rng.uniform(0, 2 * np.pi)
        x = np.cos(ang) * x0 + np.sin(ang) * np.cross(y, x0)
        R = np.c_[x, y, np.cross(x, y)]
        palm_pt = np.array([rng.uniform(*PALM_X), PALM_FACE_Y, rng.uniform(-PALM_Z, PALM_Z)])
        wrist = p + n * rng.uniform(0.002, 0.008) - R @ palm_pt
        t0 = rng.uniform(lim[0, 0], lim[0, 1])
        opened = np.array([t0, 0., 0., 0., 0., 0., 0.])
        closed = np.array([t0, rng.uniform(lim[1, 0], 0.), rng.uniform(lim[2, 0], lim[2, 1]),   # thumb closes toward palm
                           *rng.uniform(0, 1, 2) * lim[3:5, 1], *rng.uniform(0, 1, 2) * lim[5:7, 1]])
        opened, closed = np.clip(opened, lim[:, 0], lim[:, 1]), np.clip(closed, lim[:, 0], lim[:, 1])
        pose0 = np.r_[wrist, np.roll(Rot.from_matrix(R).as_quat(), 1)]
        checked = screen_cradle(b, pose0, opened, closed, n, y)
        if isinstance(checked, str):
            reasons[checked] += 1
            continue
        quality, ts, palm = checked
        H = inv @ T(R, wrist)
        a_part = (inv[:3, :3] @ -n).tolist()
        pre = H.copy()
        pre[:3, 3] -= 0.08 * np.asarray(a_part)
        out.append({
            'id': f'{b.pid}-wc{seed}-{i}',
            'T_part_hand': H.tolist(), 'T_part_pregrasp': pre.tolist(),
            'open': dict(zip(NAMES, opened.tolist())), 'close': dict(zip(NAMES, closed.tolist())),
            'approach_m': 0.08, 'approach_part': a_part, 'approach_name': 'cradle',
            'quality': quality, 'validated': False, 'grasp_class': 'cradle', 'palm_touch_in_sweep': palm,
            'contacts': [{'digit': ['thumb', 'index', 'middle'][k - 2], 'closure_fraction': t1,
                          'point_part_m': (inv[:3, :3] @ pt + inv[:3, 3]).tolist()}
                         for k, (t1, pt, _) in ts.items()],
            'palm_point_part_m': (inv[:3, :3] @ (p) + inv[:3, 3]).tolist(),
        })
    return out, reasons


def settle_pulled(b, impratio=50.0, steps=3000, probe=1000):
    """Let the pulled part come to rest on the current rack with the hand parked away from it (Bench.settle parks
    the hand at the model origin, which is inside a pulled part). Updates b.T and b.rest to the pose after `steps`.
    Returns (residual speed, creep in mm over a further `probe` steps, drop in mm of the part origin): a part that
    is still creeping is reported, not hidden; one that fell (drop > 50 mm) raises."""
    m, d = b.m, b.d
    m.opt.impratio = impratio
    mj.mj_resetData(m, d)
    far = np.array([-0.9, 0., -0.5, 1., 0., 0., 0.])
    d.qpos[:7] = far
    d.qpos[b.qi] = b.qready
    for _ in range(steps):
        b.step(far, b.qready)
    z0 = float(b.T[2, 3])
    if not np.isfinite(d.qpos).all():
        raise RuntimeError('settle diverged')
    rest = d.qpos.copy()
    speed = float(np.abs(d.qvel[-6:]).max())
    for _ in range(probe):
        b.step(far, b.qready)
    creep = float(np.linalg.norm(d.qpos[-7:-4] - rest[-7:-4])) * 1000
    drop = (z0 - float(rest[-5])) * 1000
    if drop > 50 or not np.isfinite(d.qpos).all():
        raise RuntimeError(f'part fell or diverged while settling (drop {drop:.0f} mm)')
    d.qpos[:] = rest
    d.qvel[:] = 0
    mj.mj_forward(m, d)
    b.T = Tq(rest[-7:])
    b.rest = rest
    return speed, creep, drop


def generate(root, pid, slot, d1, program, approaches, com_band_m=.08, mouth_margin_m=.01):
    b = Bench(root, pid, spec={'source_slot': slot, 'setback_m': 0.006 - d1})
    residual = settle_pulled(b)   # (speed, creep_mm, drop_mm)
    region = window(b, com_band_m, mouth_margin_m)
    meta = dict(part=pid, slot=slot, d1_m=d1, com_band_m=com_band_m, mouth_margin_m=mouth_margin_m,
                region_bench_x=region, settle_residual_speed=residual, T_bench_part=b.T.tolist(), program=[list(p) for p in program], approaches=list(approaches))
    if region is None:
        return dict(meta, candidates=[], reasons={'empty-window': 1})
    cands, reasons = [], Counter()
    for name in approaches:
        for seed, n, mode in program:
            if name == 'cradle':
                c, r = sample_cradle(b, seed, n, region)
            else:
                c, r = sample(b, seed, n, mode, region, name)
            cands += c
            reasons.update({f'{name}:{k}': v for k, v in r.items()})
    com = (b.T @ np.r_[np.asarray(b.meta['com_m'], float), 1.])[:3]
    for c in cands:
        site = np.mean([x['point_part_m'] for x in c['contacts']], axis=0)
        site_bench = b.T[:3, :3] @ site + b.T[:3, 3]
        c['site_com_distance_m'] = float(abs(site_bench[0] - com[0]))   # along the pull axis
    return dict(meta, candidates=cands, reasons=dict(reasons))


def main():
    ap = argparse.ArgumentParser(description='windowed grasp candidates (dev)')
    ap.add_argument('root')
    ap.add_argument('part')
    ap.add_argument('slot')
    ap.add_argument('out')
    ap.add_argument('--d1', type=float, required=True)
    ap.add_argument('--approach', nargs='+', default=['front', 'top'], choices=sorted(APPROACH) + ['cradle'])
    ap.add_argument('--program', default='37:12000:aligned,83:100000:wide,123:140000:tucked')
    ap.add_argument('--com-band', type=float, default=.08)
    ap.add_argument('--mouth-margin', type=float, default=.01)
    a = ap.parse_args()
    program = [(int(s), int(n), m) for s, n, m in (x.split(':') for x in a.program.split(','))]
    res = generate(a.root, a.part, a.slot, a.d1, program, a.approach, a.com_band, a.mouth_margin)
    out = Path(a.out)
    if out.exists():
        raise SystemExit('refusing to overwrite an existing bank')
    out.write_text(json.dumps(res, indent=1))
    print(len(res['candidates']), res['reasons'], res['region_bench_x'])


if __name__ == '__main__':
    main()
