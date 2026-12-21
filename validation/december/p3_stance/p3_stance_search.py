"""Part3 off-shelf grasp: stance and posture search, planner only (development; gate pending). No dynamics.

For each part3 source slot (S25, S28), each generated off-shelf candidate (keyed by id and pull d1) at its settled pulled
pose, and each stance (base step dx, lateral dy, yaw about world z; pelvis height from the designed dock stances), the
script asks whether the right arm, with the waist (yaw, roll, pitch) as free IK joints inside the model limits minus
WAIST_MARGIN_RAD, can reach the candidate's pre-grasp and grasp and then withdraw the part fully out of the slot:

  1. necessary reach filter: the grasp wrist target must lie within R_MAX of the right shoulder for some waist in the grid;
  2. 10-joint IK (arm + waist) to the grasp from fixed seeds;
  3. straight approach pre-grasp -> grasp (arm IK with the waist held; if that fails, arm + waist IK, reported as
     approach_waist), continuity, planner static check (_Arm.ff: rack/self contact and
     lateral support) with the open hand, and with the closed hand at the grasp;
  4. withdraw with the part attached (IK as the approach, reported as withdraw_waist): lift up to WITHDRAW_LIFT_M (capped by the settled pose's clearance to
     the slot ceiling and other non-resting boxes, reported as lift_m), then -x until the part's far end is WITHDRAW_OUT_M outside
     the mouth; arm IK at WITHDRAW_DS_M steps, continuity, _Arm.ff with the part load at every knot;
  5. clearances (inside test, not motion.PartNear): robot (every collision geom except the right hand) to the part with
     the parity-signed PartSDF (part fixed at the estimate on the approach, attached on the withdraw); attached part to
     the source-rack boxes (box SDF on CAD samples; boxes the part touches at rest are reported separately); right hand
     and arm to the rack (mj_geomDistance); fore-aft centre of mass inside the feet (the planner checks lateral only).
     Joint margins are reported, not gated (the IK keeps the waist 0.05 rad and the arm 0.012 rad inside the limits).

The legs of a designed dock stance are kept (feet move with the base, as stance_probe does). Heights below the deepest
designed dock heights (0.7842, 0.7416, 0.6719, 0.6217 m) are solved with trimstack.crouch.crouch_legs from the deepest
design stance and labelled 'extrapolated'. hand_rack_mm covers every right-side body (arm, hand and right leg).
Not checked: the closed hand against the part (it is meant to touch), the torso move from the dock posture to the
searched waist, and the stroke(s) that bring the part to the pull d1.
Inputs: the design tree (TRIM_ROOT via trimstack.job.ROOT), the candidate file, and the settled-pose file. No
simulator state; the settled part poses come from the floating-hand bench settle (evaluation of the pulled pose).

Usage: python -B p3_stance_search.py CANDIDATES.json SETTLED.json OUT.jsonl --slot S25 --z 0.6719,0.6217
       --dx .. --dy .. --yaw .. [--shard i --nshards n]
"""
import argparse
import json
import re
import sys
import time
from pathlib import Path

import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation as Rot

sys.path.insert(0, str(Path(__file__).resolve().parents[3]))
import trimstack.motion as M  # noqa: E402
from trimstack.job import ROOT  # noqa: E402
from trimstack.shelf_regrasp import PartClearance, PART_CLEAR_M, RACK_REST_M, _box_sdf  # noqa: E402

ARM_Q, WAIST_Q = slice(36, 43), slice(19, 22)
ARM_V, WAIST_V = slice(35, 42), slice(18, 21)
WAIST_MARGIN_RAD = .05
CLAMP_RAD = .012                  # arm clamp, as _Arm.solve
DESIGN_Z = {0.7842: 'S15', 0.7416: 'S19', 0.6719: 'S25', 0.6217: 'S28'}   # designed dock stances (legs) by height
N_APPROACH = 9
WITHDRAW_LIFT_M = .010            # at most; capped per pose at the rest clearance to non-resting boxes - LIFT_GAP_M
LIFT_GAP_M = .002
WITHDRAW_DS_M = .010
WITHDRAW_OUT_M = .030
STEP_RAD = .28                    # continuity, as the planner
RACK_REST_TOL_M = -.003           # boxes touched at rest: a graze up to 3 mm is reported, not refused
COM_MARGIN_M = .01
REACH_SLACK_M = .08               # added to the reach bound: waist-grid resolution (<= ~43 mm) + sampled-rmax error
HAND_PART_MIN_M = 0.              # open hand to the part on the approach (the closed hand is meant to touch it)
N_SEEDS = 8
SEED = 20261221
# Approach family (--approach-family cone; pre-registered in NOTE.md, section "Approach family for wc37-2415")
APPROACH_L_M = (0.02, 0.04, 0.06)     # pre-grasp length
CONE_TILT_DEG = 25.                   # half-angle of the tilt cone about the candidate's own approach axis
TILT_L_M = 0.04                      # amendment A1: pre-grasp length of the tilted variants
AZIMUTHS_DEG = (0, 90, 180, 270)          # amendment A1: 4 azimuths; 0 = the cone direction closest to world -x
SOLS_TOP = 1                          # amendment A1: best grasp solution only (widest joint margin)


def _unit(v):
    v = np.asarray(v, float)
    return v / np.linalg.norm(v)


def family_variants():
    """The 51 approach variants in the fixed order they are tried: straight (3), tilted one segment (24), tilted two
    segments (24). Each is (length L, tilt deg, azimuth deg or None, segments)."""
    out = [dict(L=L, tilt=0., az=None, seg=1) for L in APPROACH_L_M]
    # amendment A1: tilted variants at one length (TILT_L_M), so the count is 3 + 4 + 4 = 11
    out += [dict(L=TILT_L_M, tilt=CONE_TILT_DEG, az=az, seg=1) for az in AZIMUTHS_DEG]
    out += [dict(L=TILT_L_M, tilt=CONE_TILT_DEG, az=az, seg=2) for az in AZIMUTHS_DEG]
    return out


def cone_dir(d, az_deg, tilt_deg):
    """Unit vector tilted tilt_deg from d, at azimuth az_deg about d measured from the projection of world -x."""
    d = _unit(d)
    g = np.array([-1., 0., 0.])
    b1 = g - (g @ d) * d
    if np.linalg.norm(b1) < 1e-6:                     # d along -x: use +y as the reference
        e = np.array([0., 1., 0.])
        b1 = e - (e @ d) * d
    b1 = _unit(b1)
    b2 = np.cross(d, b1)
    t, p = np.radians(tilt_deg), np.radians(az_deg)
    return np.cos(t) * d + np.sin(t) * (np.cos(p) * b1 + np.sin(p) * b2)


def pre_points(H, d, v, n=N_APPROACH):
    """Wrist targets from the grasp position H outward to the pre-grasp, for variant v. The last point is the pre-grasp.
    The straight variant of length L ends at H + L d (the candidate's own approach axis d)."""
    H, d, L = np.asarray(H, float), _unit(d), v['L']
    if v['tilt'] == 0:
        return [H + L * d * s for s in np.linspace(0, 1, n)[1:]]
    u = cone_dir(d, v['az'], v['tilt'])
    if v['seg'] == 1:
        return [H + L * u * s for s in np.linspace(0, 1, n)[1:]]
    # amendment A1: outward from the grasp, first L/2 along d, then L/2 along u; the final move into the grasp is along d
    m, a = n // 2 + 1, L / 2
    W1 = H + a * d
    return [H + a * d * s for s in np.linspace(0, 1, m)[1:]] + [W1 + a * u * s for s in np.linspace(0, 1, m)[1:]]


def tail_stage(r):
    """Failure class of a rejected tail: 'stage / kind' for approach, close and withdraw; 'clearance / name' otherwise."""
    f = r.get('failure') or ''
    head, _, rest = f.partition(':')
    if head in ('approach', 'close', 'withdraw'):
        return '%s / %s' % (head, ' : '.join(p.strip() for p in rest.split(':'))[:70])
    return 'clearance / %s' % re.sub(r'\s*-?\d+\.\d+ mm', '', f).split(';')[0].strip()



def stance_qpos(q, dx, dy, yaw_deg):
    """Move the floating base by (dx, dy) in world and yaw about world z (as stance_probe)."""
    q = np.asarray(q, float).copy()
    q[0] += dx
    q[1] += dy
    R = Rot.from_quat(np.roll(q[3:7], -1))
    q[3:7] = np.roll((Rot.from_euler('z', yaw_deg, degrees=True) * R).as_quat(), 1)
    return q


def stance_at_height(root, slot, z):
    """Dock stance at pelvis height z: the designed dock stance of that height (legs, waist), at the slot's base x, y.
    Other heights: legs re-solved from the deepest designed stance with its ankles held (extrapolation)."""
    base = M.dock_qpos(root, slot)
    key = min(DESIGN_Z, key=lambda h: abs(h - z))
    if abs(key - z) < 1e-4:
        q = M.dock_qpos(root, DESIGN_Z[key])
        q[:2] = base[:2]
        q[3:7] = base[3:7]
        return q, False
    from trimstack.crouch import ankle_anchors, crouch_legs
    arm = M._Arm(root)
    q = M.dock_qpos(root, DESIGN_Z[0.6217])
    q[:2] = base[:2]
    q[3:7] = base[3:7]
    return crouch_legs(arm, q, z, ankle_anchors(arm, q)), True


def limits(m, qs, margin):
    lo, hi = [], []
    for j in range(m.njnt):
        a = int(m.jnt_qposadr[j])
        if qs.start <= a < qs.stop:
            lo.append(m.jnt_range[j, 0] + margin)
            hi.append(m.jnt_range[j, 1] - margin)
    return np.array(lo), np.array(hi)


def signed_min(part, pts, check=None):
    """PartSDF.min_signed with the parity sign resolved at any distance below PartSDF.SIGN_M (this base revision's
    min_signed leaves distances under PART_CLEAR_M unsigned). Part frame points; +inf when none is near the part.
    check=None ray-tests every point nearer than SIGN_M (nearest first, stops at the first inside one), so a thin wall
    sliced by the hand cannot read as a small positive distance."""
    keep = np.all((pts >= part.lo) & (pts <= part.hi), axis=1)
    if not keep.any():
        return np.inf
    near = pts[keep]
    d, _ = part.tree.query(near)
    order = np.argsort(d)
    for k in (order if check is None else order[:check]):
        if d[k] >= part.SIGN_M:
            break
        if part.inside(near[k]):
            return -float(d[k])
    return float(d.min())


def signed_min_gated(part, pts, check=None):
    """signed_min with the parity inside test run only for points inside the box of the CAD triangles (amendment A2).
    The part is a watertight mesh and every triangle lies in that box, so a point outside the box is outside the part:
    its inside test is false and the returned value is the same unsigned distance signed_min returns. Same arguments
    and result as signed_min, with fewer inside tests. (The sample set part.V is not the mesh and is not used here.)"""
    keep = np.all((pts >= part.lo) & (pts <= part.hi), axis=1)
    if not keep.any():
        return np.inf
    near = pts[keep]
    d, _ = part.tree.query(near)
    lo_v, hi_v = part.tmin.min(0), part.tmax.max(0)     # the triangle box: every mesh triangle lies in it
    inbox = np.all((near >= lo_v) & (near <= hi_v), axis=1)
    order = np.argsort(d)
    for k in (order if check is None else order[:check]):
        if d[k] >= part.SIGN_M:
            break
        if inbox[k] and part.inside(near[k]):
            return -float(d[k])
    return float(d.min())


class InsideIndex:
    """Amendment A3: PartSDF.inside (ray parity, three rays) for many points at once. The candidate triangles of each
    ray come from a 2-D grid on the ray's own projection.

    A hit of the ray from a point p along d (the Moller-Trumbore test in PartSDF.inside) needs p to project, along d,
    into the triangle's projection. The grid therefore holds each triangle in the cells covered by its projected box
    on a basis (b1, b2) orthogonal to d, padded by PAD_M; a point is looked up with its own projection (p.b1, p.b2).
    Every triangle that can hit is a candidate. The original predicate `sel` (the tol band) is then applied to the
    candidates exactly as in PartSDF.inside: it is not removed, so the set of counted hits is the original one. The
    Moller-Trumbore expressions and the 2-of-3 parity vote are those of PartSDF.inside, evaluated per (point,
    candidate) pair. A pair within BOUNDARY_EPS of a decision boundary (u, v, 1-u-v, t), or with |a| within 1e-14 of the
    near-parallel threshold 1e-12, sends its point to PartSDF.inside itself.
    The cell index floor((x - origin) / CELL_M) is monotone in x, so a candidate's cell always contains the point."""
    BOUNDARY_EPS = 1e-9
    PAD_M = 1e-9
    CELL_M = .005

    def __init__(self, part):
        self.part = part
        self.basis, self.grids = [], []
        for axis, d in enumerate(part.RAYS):
            dn = np.asarray(d, float) / np.linalg.norm(d)
            ek = np.eye(3)[int(np.argmin(np.abs(dn)))]
            b1 = np.cross(dn, ek)
            b1 /= np.linalg.norm(b1)
            b2 = np.cross(dn, b1)
            self.basis.append((b1, b2))
            corners = [part.v0, part.v0 + part.e1, part.v0 + part.e2]
            qs = np.stack([np.stack([c @ b1, c @ b2], axis=1) for c in corners], axis=0)   # (3, T, 2)
            mn = qs.min(0) - self.PAD_M
            mx = qs.max(0) + self.PAD_M
            origin = mn.min(0)
            c0 = np.floor((mn - origin) / self.CELL_M).astype(np.int64)
            c1 = np.floor((mx - origin) / self.CELL_M).astype(np.int64)
            ny = int(c1[:, 1].max()) + 1
            nx = int(c1[:, 0].max()) + 1
            keys, tris = [], []
            for i in range(int((c1[:, 0] - c0[:, 0]).max()) + 1):
                for j in range(int((c1[:, 1] - c0[:, 1]).max()) + 1):
                    tri = np.nonzero((c0[:, 0] + i <= c1[:, 0]) & (c0[:, 1] + j <= c1[:, 1]))[0]
                    keys.append((c0[tri, 0] + i) * ny + (c0[tri, 1] + j))
                    tris.append(tri)
            keys, tris = np.concatenate(keys), np.concatenate(tris)
            order = np.argsort(keys, kind='stable')
            self.grids.append((origin, nx, ny, keys[order], tris[order]))

    def candidates(self, axis, pt):
        """Sorted triangle ids whose projection along the ray may contain the projection of pt (a superset)."""
        origin, nx, ny, keys, tris = self.grids[axis]
        b1, b2 = self.basis[axis]
        cx = int(np.floor((pt @ b1 - origin[0]) / self.CELL_M))
        cy = int(np.floor((pt @ b2 - origin[1]) / self.CELL_M))
        if cx < 0 or cy < 0 or cx >= nx or cy >= ny:
            return tris[:0]
        key = cx * ny + cy
        lo, hi = np.searchsorted(keys, key, 'left'), np.searchsorted(keys, key, 'right')
        return np.sort(tris[lo:hi])

    def inside_many(self, pts):
        """Boolean array: PartSDF.inside of each row of pts (same decisions as the original test)."""
        part = self.part
        pts = np.asarray(pts, float).reshape(-1, 3)
        n = len(pts)
        votes = np.zeros(n, int)
        fallback = np.zeros(n, bool)
        e = self.BOUNDARY_EPS
        for axis, d in enumerate(part.RAYS):
            o = [i for i in range(3) if i != axis]
            cands = [self.candidates(axis, p) for p in pts]
            lens = np.array([len(c) for c in cands], dtype=np.int64)
            if lens.sum() == 0:
                continue
            pidx = np.repeat(np.arange(n), lens)
            tid = np.concatenate(cands)
            P = pts[pidx]
            sel = np.all((part.tmin[tid][:, o] <= P[:, o] + part.tol) & (part.tmax[tid][:, o] >= P[:, o] - part.tol),
                         axis=1)
            pidx, tid, P = pidx[sel], tid[sel], P[sel]
            if len(tid) == 0:
                continue
            e1, e2, v0 = part.e1[tid], part.e2[tid], part.v0[tid]
            h = np.cross(d, e2)
            a = np.einsum('ij,ij->i', e1, h)
            ok_a = np.abs(a) > 1e-12                           # the original's near-parallel filter
            fallback[pidx[np.abs(np.abs(a) - 1e-12) < 1e-14]] = True
            bad_a = ~ok_a
            f = 1. / np.where(bad_a, 1., a)
            s = P - v0
            u = f * np.einsum('ij,ij->i', s, h)
            qv = np.cross(s, e1)
            v = f * (qv @ d)                                   # the original's expression, row by row
            t = f * np.einsum('ij,ij->i', e2, qv)
            # v carries a rounding error of about eps * |qv| * |d| / |a| (the division by a magnifies it), so the band
            # for v widens with that bound; only pairs with small |a| and v near 0 go to the fallback.
            v_band = e + 8 * np.finfo(float).eps * np.linalg.norm(qv, axis=1) * np.linalg.norm(d) \
                / np.abs(np.where(bad_a, 1., a))
            amb = (np.abs(u) < e) | (np.abs(v) < v_band) | (np.abs(u + v - 1) < e) | (np.abs(t - 1e-9) < e)
            fallback[pidx[amb]] = True
            hits = (u >= 0) & (v >= 0) & (u + v <= 1) & (t > 1e-9) & ~bad_a
            votes += np.bincount(pidx, weights=hits, minlength=n).astype(np.int64) % 2
        out = votes >= 2
        for k in np.nonzero(fallback)[0]:
            out[k] = part.inside(pts[k])
        return out

    def inside(self, pt):
        return bool(self.inside_many(np.asarray(pt, float)[None])[0])


def inside_index(part):
    """The InsideIndex of a PartSDF, built once per part object."""
    idx = getattr(part, '_a3_index', None)
    if idx is None:
        idx = InsideIndex(part)
        part._a3_index = idx
    return idx


def signed_min_fast(part, pts, check=None):
    """signed_min_gated (A2) with the inside tests of the near points answered together by InsideIndex.inside_many
    (A3). Same result: the sequential loop returns -d of the first point, in nearest-first order, that lies inside
    among the points with d < SIGN_M (and inside the triangle box); otherwise the unsigned minimum. The batch
    evaluates the same points, so it returns the same first point."""
    keep = np.all((pts >= part.lo) & (pts <= part.hi), axis=1)
    if not keep.any():
        return np.inf
    near = pts[keep]
    d, _ = part.tree.query(near)
    lo_v, hi_v = part.tmin.min(0), part.tmax.max(0)     # the triangle box: every mesh triangle lies in it
    inbox = np.all((near >= lo_v) & (near <= hi_v), axis=1)
    order = np.argsort(d)
    ks = order if check is None else order[:check]
    ks = ks[(d[ks] < part.SIGN_M) & inbox[ks]]
    if len(ks) == 0:
        return float(d.min())
    ins = inside_index(part).inside_many(near[ks])
    if ins.any():
        return -float(d[ks[int(np.argmax(ins))]])
    return float(d.min())


def rvec(R):
    return Rot.from_matrix(R).as_rotvec()


def solve10(arm, seed, p, R, iters=200):
    """Damped least squares over the right arm and the waist, both clamped (arm CLAMP_RAD, waist WAIST_MARGIN_RAD)."""
    m, d = arm.m, arm.d
    lo = np.r_[limits(m, ARM_Q, CLAMP_RAD)[0], limits(m, WAIST_Q, WAIST_MARGIN_RAD)[0]]
    hi = np.r_[limits(m, ARM_Q, CLAMP_RAD)[1], limits(m, WAIST_Q, WAIST_MARGIN_RAD)[1]]
    qi = list(range(36, 43)) + list(range(19, 22))
    cols = list(range(35, 42)) + list(range(18, 21))
    d.qpos[:] = seed
    d.qpos[qi] = np.clip(d.qpos[qi], lo, hi)
    J = np.empty((6, m.nv))
    for _ in range(iters):
        mj.mj_kinematics(m, d)
        mj.mj_comPos(m, d)
        err = p - d.xpos[arm.hand]
        om = rvec(R @ d.xmat[arm.hand].reshape(3, 3).T)
        if np.linalg.norm(err) < 2e-4 and np.linalg.norm(om) < 2e-3:
            return d.qpos.copy()
        mj.mj_jacBody(m, d, J[:3], J[3:], arm.hand)
        A = J[:, cols].copy()
        A[3:] *= .14
        e = np.r_[err, .14 * om]
        q = d.qpos[qi]
        for _ in range(10):
            dq = A.T @ np.linalg.solve(A @ A.T + 1.8e-4 * np.eye(6), e)
            stuck = ((q <= lo + 1e-9) & (dq < 0)) | ((q >= hi - 1e-9) & (dq > 0))
            if not np.any(stuck & np.any(A != 0, axis=0)):
                break
            A[:, stuck] = 0
        if np.linalg.norm(dq) < 1e-7:
            break
        d.qpos[qi] = np.clip(q + dq * (.18 / max(.18, np.max(np.abs(dq)))), lo, hi)
    raise M.Unreachable('wrist IK (arm + waist)')


def reach_radius(arm, q, n=3000, seed=0):
    """Largest right-shoulder-pitch to wrist distance over the arm joint box: random starts, then coordinate ascent
    (a numerical bound, reported with the result)."""
    m, d = arm.m, arm.d
    lo, hi = arm.ranges
    sh = m.body('right_shoulder_pitch_link').id
    rng = np.random.default_rng(seed)

    def dist(a):
        d.qpos[:] = q
        d.qpos[ARM_Q] = a
        mj.mj_kinematics(m, d)
        return float(np.linalg.norm(d.xpos[arm.hand] - d.xpos[sh]))
    best = max(((dist(a), a) for a in lo + (hi - lo) * rng.uniform(size=(n, 7))), key=lambda t: t[0])
    v, a = best
    step = .2
    while step > 1e-4:
        improved = False
        for j in range(7):
            for s in (step, -step):
                b = a.copy()
                b[j] = np.clip(b[j] + s, lo[j], hi[j])
                w = dist(b)
                if w > v + 1e-9:
                    v, a, improved = w, b, True
        if not improved:
            step /= 2
    return v


class Checker:
    keep_paths = False              # --export: keep the joint knots of passing tails (off by default)

    def __init__(self, root, slot, visual, mass, com):
        self.root, self.slot = Path(root), slot
        self.arm = M._Arm(self.root)
        self.clear = PartClearance(self.arm, visual)
        from trimstack.shelf_regrasp import PartSDF
        self.clear.part = PartSDF(visual)
        self.S = self.clear.part.V[::max(1, len(self.clear.part.V) // 3000)]
        self.mass, self.com = float(mass), np.asarray(com, float)
        m = self.arm.m
        self.rack = [g for g in range(m.ngeom) if (m.geom(g).name or '').startswith('source_')
                     and (m.geom_contype[g] or m.geom_conaffinity[g])]
        self.rack_boxes = [g for g in self.rack if m.geom_type[g] == 6]
        hand = {b for b in range(m.nbody) if m.body(b).name.startswith('right_')}
        self.right = [g for g in range(m.ngeom) if m.geom_bodyid[g] in hand and (m.geom_contype[g] or m.geom_conaffinity[g])]
        self.feet = [g for g in range(m.ngeom) if m.body(m.geom_bodyid[g]).name.endswith('ankle_roll_link')
                     and (m.geom_contype[g] or m.geom_conaffinity[g])]
        self.sh = m.body('right_shoulder_pitch_link').id
        # right hand and wrist surface samples (motion._Arm.finger_points), for the open hand against the part
        self.hand_bodies = tuple(sorted(m.body(b).name for b in range(m.nbody)
                                        if m.body(b).name.startswith('right_hand') or m.body(b).name == 'right_wrist_yaw_link'))
        self.seeds = np.random.default_rng(SEED).uniform(size=(N_SEEDS, 10))

    def fk(self, q):
        d = self.arm.d
        d.qpos[:] = q
        mj.mj_kinematics(self.arm.m, d)
        H = np.eye(4)
        H[:3, :3] = d.xmat[self.arm.hand].reshape(3, 3)
        H[:3, 3] = d.xpos[self.arm.hand]
        return H

    def margins(self, q):
        m = self.arm.m
        la, ha = limits(m, ARM_Q, 0.)
        lw, hw = limits(m, WAIST_Q, 0.)
        return np.r_[np.minimum(q[ARM_Q] - la, ha - q[ARM_Q]), np.minimum(q[WAIST_Q] - lw, hw - q[WAIST_Q])]

    def reach_ok(self, q_stance, targets, rmax, grid):
        """Necessary condition: some waist in the grid puts every target within rmax of the right shoulder.
        Returns (ok, smallest worst-target distance over the grid)."""
        d, m = self.arm.d, self.arm.m
        best = np.inf
        for w in grid:
            d.qpos[:] = q_stance
            d.qpos[WAIST_Q] = w
            mj.mj_kinematics(m, d)
            s = d.xpos[self.sh]
            best = min(best, max(float(np.linalg.norm(t - s)) for t in targets))
        return best <= rmax, best

    def robot_part(self, q, T):
        Ti = np.linalg.inv(T)
        return min(self.clear.part.min_signed(pts @ Ti[:3, :3].T + Ti[:3, 3]) for _, pts in self.clear._points(q))

    def hand_rack(self, q):
        d, m = self.arm.d, self.arm.m
        d.qpos[:] = q
        mj.mj_kinematics(m, d)
        ft = np.zeros(6)
        return min(mj.mj_geomDistance(m, d, g, r, .05, ft) for g in self.right for r in self.rack)

    def resting(self, T_part):
        """Rack boxes the settled part touches (within RACK_REST_M). The rack is static: any robot qpos will do."""
        P0 = self.S @ T_part[:3, :3].T + T_part[:3, 3]
        d = self.arm.d
        return {g for g in self.rack_boxes
                if float(_box_sdf(P0, d.geom_xpos[g], d.geom_xmat[g].reshape(3, 3), self.arm.m.geom_size[g]).min())
                <= RACK_REST_M}

    def part_rack(self, T, resting):
        P = self.S @ T[:3, :3].T + T[:3, 3]
        d = self.arm.d
        rest, other = np.inf, np.inf
        for g in self.rack_boxes:
            v = float(_box_sdf(P, d.geom_xpos[g], d.geom_xmat[g].reshape(3, 3), self.arm.m.geom_size[g]).min())
            if g in resting:
                rest = min(rest, v)
            else:
                other = min(other, v)
        return rest, other

    def com_foreaft(self, q, part_com=None):
        """Signed distance (m) of the whole-body COM x (with the held part at part_com, world) inside the feet's x
        extent (both feet; negative = outside)."""
        m, d = self.arm.m, self.arm.d
        d.qpos[:] = q
        mj.mj_kinematics(m, d)
        mj.mj_comPos(m, d)
        cx = float(d.subtree_com[self.arm.pelvis][0])
        if part_com is not None:
            M_ = float(m.body_subtreemass[self.arm.pelvis])
            cx = (M_ * cx + self.mass * float(part_com[0])) / (M_ + self.mass)
        xs = []
        for g in self.feet:
            c, h = d.geom_xpos[g], m.geom_aabb[g]
            R = d.geom_xmat[g].reshape(3, 3)
            for sx in (-1, 1):
                for sy in (-1, 1):
                    for sz in (-1, 1):
                        xs.append((c + R @ (h[:3] + h[3:] * np.array([sx, sy, sz])))[0])
        return min(cx - min(xs), max(xs) - cx)

    def check(self, q_stance, T_part, cand, rmax, grid):
        """Full check of one (stance, candidate). Returns a result dict; 'ok' only if every check passes."""
        arm = self.arm
        H = T_part @ np.asarray(cand['T_part_hand'], float)
        Hp = T_part @ np.asarray(cand['T_part_pregrasp'], float)
        out = dict(ok=False)
        ok, dmin = self.reach_ok(q_stance, [H[:3, 3]], rmax + REACH_SLACK_M, grid)   # grasp only: the waist may move on the approach
        out['reach_m'] = round(dmin, 4)
        if not ok:
            out['failure'] = 'reach filter'
            return out
        try:
            open_q, shut_q = arm.fingers_q(cand['open']), arm.fingers_q(cand['close'])
        except M.Unreachable:
            out['failure'] = 'finger limit'
            return out
        if np.linalg.norm(rvec(Hp[:3, :3] @ H[:3, :3].T)) > 1e-3:
            out['failure'] = 'pre-grasp rotation differs from the grasp (not supported)'
            return out
        sols = self._grasp_sols(q_stance, H, open_q)
        if not sols:
            out['failure'] = 'grasp: wrist IK (arm + waist)'
            return out
        last = None
        for qg in sols:
            r = self._tail(qg, H, Hp, T_part, open_q, shut_q)
            if r['ok']:
                out.update(r)
                return out
            last = r
        out.update(last)
        out['n_ik_solutions'] = len(sols)
        return out

    def _grasp_sols(self, q_stance, H, open_q):
        """Grasp wrist solutions (arm + waist) from the fixed seeds, widest joint margin first."""
        arm = self.arm
        lo_a, hi_a = arm.ranges
        lo_w, hi_w = limits(arm.m, WAIST_Q, WAIST_MARGIN_RAD)
        sols = []
        for k in range(N_SEEDS + 1):
            s = q_stance.copy()
            s[-7:] = open_q
            if k:
                s[ARM_Q] = lo_a + (hi_a - lo_a) * self.seeds[k - 1, :7]
                s[WAIST_Q] = lo_w + (hi_w - lo_w) * self.seeds[k - 1, 7:]
            try:
                sols.append(solve10(arm, s, H[:3, 3], H[:3, :3]))
            except M.Unreachable:
                continue
        sols.sort(key=lambda q: -self.margins(q).min())
        return sols

    def check_family(self, q_stance, T_part, cand, rmax, grid, tails=None):
        """Approach family for one (stance, candidate): the same reach filter, grasp solutions and tail checks as check();
        only the pre-grasp waypoints change (family_variants, in order). Returns the first passing variant and grasp
        solution, else a failure summary with counts by stage. tails, if a list, collects every tail tried."""
        arm = self.arm
        H = T_part @ np.asarray(cand['T_part_hand'], float)
        Hp = T_part @ np.asarray(cand['T_part_pregrasp'], float)
        out = dict(ok=False)
        ok, dmin = self.reach_ok(q_stance, [H[:3, 3]], rmax + REACH_SLACK_M, grid)
        out['reach_m'] = round(dmin, 4)
        if not ok:
            out['failure'] = 'reach filter'
            return out
        try:
            open_q, shut_q = arm.fingers_q(cand['open']), arm.fingers_q(cand['close'])
        except M.Unreachable:
            out['failure'] = 'finger limit'
            return out
        if np.linalg.norm(rvec(Hp[:3, :3] @ H[:3, :3].T)) > 1e-3:
            out['failure'] = 'pre-grasp rotation differs from the grasp (not supported)'
            return out
        sols = self._grasp_sols(q_stance, H, open_q)
        if not sols:
            out['failure'] = 'grasp: wrist IK (arm + waist)'
            return out
        d = _unit(Hp[:3, 3] - H[:3, 3])
        tally, n = {}, 0
        for v in family_variants():
            pre = pre_points(H[:3, 3], d, v)
            for k, qg in enumerate(sols[:SOLS_TOP]):
                r = self._tail(qg, H, Hp, T_part, open_q, shut_q, pre=pre)
                n += 1
                if tails is not None:
                    tails.append(dict(variant=v, sol=k, ok=bool(r['ok']), failure=r.get('failure')))
                if r['ok']:
                    out.update(r)
                    out.update(variant=v, sol=k, tails=n, n_ik_solutions=len(sols))
                    return out
                key = tail_stage(r)
                tally[key] = tally.get(key, 0) + 1
        out.update(failure='family: no variant passed', tails=n, n_ik_solutions=len(sols), tail_counts=tally)
        return out

    def _path(self, q0, targets, R):
        """Knots [q0, ...] through the wrist targets at rotation R: arm-only IK with the waist held first; if that fails,
        arm + waist IK from the same start. Returns (knots, waist_moved). The fingers of q0 are kept."""
        arm = self.arm
        for waist in (False, True):
            q, out = q0.copy(), [q0.copy()]
            try:
                for p in targets:
                    q = solve10(arm, q, p, R) if waist else arm.solve(q, p, R)
                    q[-7:] = q0[-7:]
                    out.append(q.copy())
                return out, waist
            except M.Unreachable:
                continue
        raise M.Unreachable('wrist IK (arm, then arm + waist)')

    def _tail(self, qg, H, Hp, T_part, open_q, shut_q, pre=None):
        """Approach, close, withdraw and clearances for one grasp solution. pre: wrist targets from the grasp outward to
        the pre-grasp (family variants); None keeps the candidate's straight 8 cm approach to Hp."""
        arm = self.arm
        r = dict(ok=False, waist=np.round(qg[WAIST_Q], 4).tolist())
        stage = 'approach'
        if pre is None:
            pre = [(1 - u) * Hp[:3, 3] + u * H[:3, 3] for u in np.linspace(1, 0, N_APPROACH)[1:]]
        try:
            # approach: from the grasp solution back to the pre-grasp, then reversed
            back, r['approach_waist'] = self._path(qg, pre, H[:3, :3])
            appr = back[::-1]
            if np.max(np.abs(np.diff(np.asarray(appr)[:, 19:43], axis=0))) > STEP_RAD:
                raise M.Unreachable('discontinuous')
            for a in appr:
                arm.ff(a)
            stage = 'close'
            shut = appr[-1].copy()
            shut[-7:] = shut_q
            arm.ff(shut)
            # withdraw: attached part, lift then -x until the far end is out
            stage = 'withdraw'
            H_ph = np.linalg.inv(np.asarray(T_part, float)) @ H
            H_ph = np.linalg.inv(H_ph)          # hand -> part
            V = self.clear.part.V
            far = float((V @ T_part[:3, :3].T + T_part[:3, 3])[:, 0].max())
            run = max(far, 0.) + WITHDRAW_OUT_M
            self.arm.d.qpos[:] = qg
            mj.mj_kinematics(self.arm.m, self.arm.d)
            resting = self.resting(T_part)
            lift = float(np.clip(self.part_rack(T_part, resting)[1] - LIFT_GAP_M, 0., WITHDRAW_LIFT_M))
            r['lift_m'] = round(lift, 4)
            pts = [H[:3, 3] + np.array([0, 0, lift]) * u for u in np.linspace(0, 1, 3)[1:]]
            n = max(2, int(np.ceil(run / WITHDRAW_DS_M)))
            pts += [H[:3, 3] + np.array([-run * u, 0, lift]) for u in np.linspace(0, 1, n + 1)[1:]]
            wd, r['withdraw_waist'] = self._path(shut, pts, H[:3, :3])
            if np.max(np.abs(np.diff(np.asarray(wd)[:, 19:43], axis=0))) > STEP_RAD:
                raise M.Unreachable('discontinuous')
            for a in wd:
                Tp = self.fk(a) @ H_ph
                arm.ff(a, self.mass, Tp[:3, :3] @ self.com + Tp[:3, 3])
        except M.Unreachable as exc:
            r['failure'] = ('%s: %s' % (stage, exc))[:100]
            return r
        # clearances
        Ti = np.linalg.inv(T_part)
        hp = min(signed_min_fast(self.clear.part, self.arm.finger_world(a, self.hand_bodies) @ Ti[:3, :3].T + Ti[:3, 3])
                 for a in appr)
        rp = min([self.robot_part(a, T_part) for a in appr] + [self.robot_part(a, self.fk(a) @ H_ph) for a in wd[1:]])
        hr = min(self.hand_rack(a) for a in appr + wd)
        prs = [self.part_rack(self.fk(a) @ H_ph, resting) for a in wd[1:]]
        pr_rest, pr_other = min(p[0] for p in prs), min(p[1] for p in prs)
        com = min([self.com_foreaft(a) for a in appr]
                  + [self.com_foreaft(a, (self.fk(a) @ H_ph)[:3, :3] @ self.com + (self.fk(a) @ H_ph)[:3, 3]) for a in wd])
        # joint margins are reported, not gated: the IK already keeps the waist 0.05 rad and the arm 0.012 rad inside limits
        mg = np.min([self.margins(a) for a in appr + wd], axis=0)
        wq = np.asarray(appr + wd)[:, WAIST_Q]
        r['waist_path_min'], r['waist_path_max'] = np.round(wq.min(0), 4).tolist(), np.round(wq.max(0), 4).tolist()
        mm = lambda v: round(1e3 * v, 2) if np.isfinite(v) else None     # None: nothing near (strict JSON)
        r.update(hand_part_open_mm=mm(hp), robot_part_mm=mm(rp), hand_rack_mm=mm(hr),
                 part_rack_resting_mm=mm(pr_rest), part_rack_other_mm=mm(pr_other),
                 com_foreaft_mm=round(1e3 * com, 1), margin_min_rad=round(float(mg.min()), 4),
                 margins_rad=np.round(mg, 3).tolist(), withdraw_m=round(run, 3))
        fails = []
        if rp < PART_CLEAR_M:
            fails.append('robot-part %.1f mm' % (1e3 * rp))
        if hp < HAND_PART_MIN_M:
            fails.append('open hand-part %.1f mm' % (1e3 * hp))
        if hr < 0:
            fails.append('hand-rack %.1f mm' % (1e3 * hr))
        if pr_other < 0:
            fails.append('part-rack %.1f mm' % (1e3 * pr_other))
        if pr_rest < RACK_REST_TOL_M:
            fails.append('part-resting-rack %.1f mm' % (1e3 * pr_rest))
        if com < COM_MARGIN_M:
            fails.append('COM fore-aft %.1f mm' % (1e3 * com))
        r['ok'] = not fails
        r['failure'] = '; '.join(fails) or None
        if r['ok'] and self.keep_paths:
            r['path'] = dict(approach=[a.copy() for a in appr], close=shut.copy(),
                             withdraw=[a.copy() for a in wd[1:]], lift_m=r['lift_m'])
        return r


JOINT_BLOCKS = dict(legs=slice(7, 19), waist=slice(19, 22), right_arm=slice(36, 43), right_hand=slice(43, 50))
EXPORT_TITLE = 'Part3 wc37-2415 planner export (planner only; development; gate pending; not an extraction claim)'


def joint_knot(q):
    """One qpos vector as named blocks (qpos indices: legs 7:19, waist 19:22, right arm 36:43, right hand 43:50)."""
    q = np.asarray(q, float)
    return {k: [float(x) for x in q[s]] for k, s in JOINT_BLOCKS.items()}


def export_entry(row, path, q_stance, rack_pos):
    """One export entry from a passing row and its kept path. Uses planner outputs only: the stance, the cone variant
    (index in family_variants), the joint knots, and margins. The base is given in the world and relative to the source
    rack origin (translation only, as scene.json)."""
    xyz = [float(x) for x in np.asarray(q_stance, float)[0:3]]
    return dict(
        stance=dict(dx=row['dx'], dy=row['dy'], yaw_deg=row['yaw'], z_m=row['z'], extrapolated=row['extrapolated']),
        base_pose_world=dict(xyz=xyz, quat_wxyz=[float(x) for x in np.asarray(q_stance, float)[3:7]]),
        base_xyz_rack=[xyz[i] - float(rack_pos[i]) for i in range(3)],
        cone_variant=dict(index=family_variants().index(row['variant']), **row['variant']),
        grasp_solution=row['sol'],
        approach_pre_to_grasp=[joint_knot(q) for q in path['approach']],
        close=joint_knot(path['close']),
        withdraw_after_close=[joint_knot(q) for q in path['withdraw']],
        lift_m=path['lift_m'],
        margins={k: row[k] for k in ('hand_part_open_mm', 'robot_part_mm', 'hand_rack_mm', 'part_rack_resting_mm',
                                     'part_rack_other_mm', 'com_foreaft_mm', 'margin_min_rad', 'waist_path_min',
                                     'waist_path_max')})


def finish_export(entry, cand, slot, z, T_settle):
    """Add the candidate block and the labelled planner input (bench-settle part pose, not a runtime quantity)."""
    entry['candidate'] = dict(id=cand['id'], d1_m=cand['d1_m'], slot=slot, z_m=z)
    entry['planner_input_not_for_runtime'] = dict(part_pose_bench_settle_T=np.asarray(T_settle, float).tolist())
    return entry


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('candidates')
    ap.add_argument('settled')
    ap.add_argument('out')
    fl = lambda s: [float(x) for x in s.split(',')]
    ap.add_argument('--slot', default='S25')
    ap.add_argument('--z', type=fl, default=[0.6719, 0.6217])
    ap.add_argument('--dx', type=fl, default=[0.])
    ap.add_argument('--dy', type=fl, default=[0.])
    ap.add_argument('--yaw', type=fl, default=[0.])
    ap.add_argument('--only', default=None, help='comma list of id@d1 to restrict candidates')
    ap.add_argument('--shard', type=int, default=0)
    ap.add_argument('--nshards', type=int, default=1)
    ap.add_argument('--approach-family', choices=['straight', 'cone'], default='straight')
    ap.add_argument('--stances', default=None, help='JSON list of [dx, dy, yaw]: restrict the grid to these stances')
    ap.add_argument('--family-log', default=None, help='cone: one line per tail tried')
    ap.add_argument('--export', default=None, help='write a JSON of the passing rows (joint knots, base, variant); off by default')
    a = ap.parse_args()
    if a.export and a.approach_family != 'cone':
        ap.error('--export needs --approach-family cone (the export records the cone variant)')
    if a.export and a.nshards != 1:
        ap.error('--export needs --nshards 1 (each shard would overwrite the export file)')
    if a.export and Path(a.out).exists() and Path(a.out).stat().st_size > 0:
        ap.error('--export needs a new --out file: remove or rename --out to re-run with --export')
    only_stances = None
    if a.stances:
        only_stances = {(round(float(x), 4), round(float(y), 4), round(float(w), 2))
                        for x, y, w in json.loads(Path(a.stances).read_text())}
    cands = json.loads(Path(a.candidates).read_text())['candidates']
    if a.only:
        keep = set(a.only.split(','))
        cands = [c for c in cands if '%s@%.3f' % (c['id'], c['d1_m']) in keep]
    settled = json.loads(Path(a.settled).read_text())
    scene = json.loads((Path(ROOT) / 'scene.json').read_text())
    part = next(p for p in scene['parts'] if p['id'] == 'part3')
    ck = Checker(ROOT, a.slot, Path(ROOT) / part['visual'], part['mass_kg'], part['com_m'])
    ck.keep_paths = bool(a.export)
    rack_pos = next(r['pos'] for r in scene['racks'] if r['id'] == 'source') if a.export else None
    exports = []
    lw, hw = limits(ck.arm.m, WAIST_Q, WAIST_MARGIN_RAD)
    grid = [np.array([y, r, p]) for y in np.linspace(lw[0], hw[0], 21) for r in np.linspace(lw[1], hw[1], 9)
            for p in np.linspace(lw[2], hw[2], 9)]
    done = set()
    if Path(a.out).exists():
        for line in open(a.out):
            try:
                j = json.loads(line)
            except ValueError:
                continue
            done.add((j['slot'], j['z'], j['dx'], j['dy'], j['yaw'], j['candidate'], j['d1'], j.get('family', 'straight')))
    k = -1
    rmax_cache = {}
    flog = open(a.family_log, 'a') if a.family_log else None
    with open(a.out, 'a') as fh:
        for z in a.z:
            q_base, extrap = stance_at_height(ROOT, a.slot, z)
            if z not in rmax_cache:
                rmax_cache[z] = reach_radius(ck.arm, q_base)
            rmax = rmax_cache[z]
            for dx in a.dx:
                for dy in a.dy:
                    for yaw in a.yaw:
                        k += 1
                        if k % a.nshards != a.shard:
                            continue
                        if only_stances is not None and (round(dx, 4), round(dy, 4), round(yaw, 2)) not in only_stances:
                            continue
                        q_st = stance_qpos(q_base, dx, dy, yaw)
                        for c in cands:
                            key = (a.slot, z, dx, dy, yaw, c['id'], c['d1_m'], a.approach_family)
                            if key in done:
                                continue
                            s = settled.get('%s/%.3f' % (a.slot, c['d1_m']))
                            t0 = time.time()
                            row = dict(slot=a.slot, z=z, extrapolated=extrap, dx=dx, dy=dy, yaw=yaw, candidate=c['id'],
                                       d1=c['d1_m'], cls=c.get('grasp_class'), rmax_m=round(rmax, 4))
                            if '%s/%.3f' % (a.slot, c['d1_m']) not in settled:
                                row.update(ok=False, failure='no settled pose in the input')
                            elif s is None:
                                row.update(ok=False, failure='part falls at this pull')
                            elif a.approach_family == 'cone':
                                tails = []
                                row.update(ck.check_family(q_st, np.asarray(s['T'], float), c, rmax, grid, tails=tails))
                                for t in (tails if flog else []):
                                    flog.write(json.dumps(dict(slot=a.slot, z=z, dx=dx, dy=dy, yaw=yaw,
                                                               candidate=c['id'], d1=c['d1_m'], **t)) + '\n')
                                if flog:
                                    flog.flush()
                            else:
                                row.update(ck.check(q_st, np.asarray(s['T'], float), c, rmax, grid))
                            row['s'] = round(time.time() - t0, 2)
                            row['family'] = a.approach_family
                            path = row.pop('path', None)
                            fh.write(json.dumps(row) + '\n')
                            if path is not None:
                                exports.append(finish_export(export_entry(row, path, q_st, rack_pos), c, a.slot, z,
                                                             s['T']))
                            fh.flush()
    if a.export:
        doc = dict(title=EXPORT_TITLE,
                   status='planner only; development; gate pending; no engine run; not an extraction claim. '
                          'Knots, lift, withdraw length and margins are solved against the bench-settle part pose '
                          '(planner_input_not_for_runtime), so they are a planned reference, not a runtime command',
                   planner_source='validation/december/p3_stance/p3_stance_search.py (nominal CAD and rack geometry, '
                                  'and the bench-settle part pose named below)',
                   joint_blocks={k: [v.start, v.stop] for k, v in JOINT_BLOCKS.items()},
                   units='m, rad, deg; wrist and base poses as listed. Left arm and left hand (qpos 22:36) are not '
                          'exported: they are held at the stance values of the planner',
                   entries=exports)
        Path(a.export).write_text(json.dumps(doc, indent=1, allow_nan=False) + '\n')


if __name__ == '__main__':
    main()
