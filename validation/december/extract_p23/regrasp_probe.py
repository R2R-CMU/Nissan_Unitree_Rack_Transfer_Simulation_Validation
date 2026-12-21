"""Planner-only probe of the part2 S07 regrasp after the shelf_regrasp smoke (development; gate pending). No dynamics.

Option 1, body-clearing withdraw at the 0.50 m regrasp: the planner's withdraw is replaced by a parameterised one
  (lateral drift away from the body, and a yaw / roll of the hand ramped in from an onset fraction of the withdraw).
Option 2, regrasp at smaller pulls (0.36-0.45 m) with the near-CoM bank, from the dock stance or the reached stance.
Option 3, far-end (library end) grasp carried out from 0.50 m: off-support moment against the candidate's payload limit.

Every plan is scored along the whole path (part at the estimate up to the grip check, attached to the hand from
the lift on) on:
  robot-part clearance: every robot collision geometry except the right hand to the part CAD (signed, m)
  part-rack clearance: part CAD samples to the source-rack boxes (signed, m)
  out: rear face x at the end of the withdraw (< -0.01 m is out of the rack)
The planner (trimstack.motion.Pick, unedited apart from the swapped tail in option 1) supplies IK, continuity,
rack/self collision and static torque checks.

Inputs (development store, not committed): the smoke run folder (estimate at the 0.50 m image and the reached
stance; the base is the policy's estimate, joints and attitude are the plant's at that image), the near-CoM bank and
the part2 library. Option 2 part poses are bench-settled poses (truth), as in stance_probe.py.

Usage: python -B regrasp_probe.py RUN_DIR BANK.json LIBRARY.json OUT.json [--quick]
"""
import argparse
import json
import sys
import time
from pathlib import Path

import mujoco as mj
import numpy as np
from scipy.spatial import cKDTree

sys.path.insert(0, str(Path(__file__).resolve().parents[3]))
sys.path.insert(0, str(Path(__file__).resolve().parent))
import trimstack.motion as M  # noqa: E402
from trimstack.grasps import rank  # noqa: E402
from trimstack.job import ROOT  # noqa: E402
from trimstack.policy import cad_path  # noqa: E402
from trimstack.shelf_regrasp import PartClearance  # noqa: E402
from trimstack.vision import _cad  # noqa: E402

SLOT, PID = 'S07', 'part2'
KEYS = ('id T_part_hand open close approach_m quality validated closure_allowance_rad sampled_rack_lower_mm '
        'sort_score bench_full cluster max_payload_moment_Nm').split()
ORIG_TAIL = M._Arm._tail


def rz(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.]])


def rx(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[1., 0, 0], [0, c, -s], [0, s, c]])


def make_tail(lat_m, yaw_deg, roll_deg, onset, lat_frac=1., pivot='hand'):
    """Planner tail with a lateral drift (-y, away from the body at S07) completed by lat_frac of the withdraw, and a
    yaw / roll of the part ramped in from onset, about the hand or about the part point at the rack mouth."""
    def tail(self, q, start, p, R, point, part, candidate, lift_m, pull_m):
        path = []
        long_pull = pull_m > .30
        duration = 2.70 if long_pull else .95
        span = np.linspace(0., 1., 75 if long_pull else 12)
        pivot0 = np.array([0., p[1], p[2]]) if pivot == 'mouth' else np.asarray(p, float).copy()
        delta = [[-pull_m * u, self.dy * min(1., u * (4. if long_pull else 1.)) - lat_m * min(1., u / lat_frac),
                  lift_m] for u in span]
        for name, seconds, relative in [
                ('lift', .6, [[0., 0., dz] for dz in np.linspace(0., lift_m, 9 if long_pull else 8)]),
                ('withdraw', duration, delta)]:
            track = []
            for ri, dp in enumerate(relative):
                u = ri / (len(relative) - 1)
                if long_pull and name == 'withdraw':
                    q[19:22] = start[19:22] * (1. - u) + u * self.exit_torso
                s = 0. if name == 'lift' else float(np.clip((u - onset) / max(1e-9, 1. - onset), 0., 1.))
                s = (3. - 2. * s) * s * s
                pitch = self.pitch * (u if name == 'lift' else 1.)
                c, si = np.cos(pitch), np.sin(pitch)
                Q = rz(np.radians(yaw_deg) * s) @ rx(np.radians(roll_deg) * s)
                Rw = Q @ np.array([[c, 0, si], [0, 1., 0], [-si, 0, c]]) @ R
                xyz = pivot0 + np.asarray(dp) + Q @ (np.asarray(p) - pivot0)
                q = self.solve(q, xyz, Rw)
                track.append(q.copy())
            if np.max(np.abs(np.diff(track, axis=0))) > .28:
                raise M.Unreachable('discontinuous ' + name)
            mass = .45 * part['mass_kg']
            masses = np.linspace(0, mass, len(track)) if name == 'lift' else np.full(len(track), mass)
            path.append((name, seconds, *self.bank(track, masses, point + np.asarray(relative))))
        if long_pull:
            path.append(self.turn_trim(q, part, candidate))
        path.append(('hold for visual check', 7. if long_pull else .42, path[-1][2][-1:], path[-1][3][-1:]))
        return path
    return tail


ORIG_PLAN = M._Arm.plan
TORSO = {}


def plan_torso(self, start, *args):
    """Planner plan() with the regrasp torso (waist yaw, roll, pitch) and the withdraw exit torso overridden."""
    if TORSO:
        start[19:22] = TORSO['ready']
        self.stance = [float(x) for x in TORSO['ready']]
        self.exit_torso = np.asarray(TORSO['exit'], float)
    return ORIG_PLAN(self, start, *args)


M._Arm.plan = plan_torso


class ExactNear:
    """Signed distance to the part for scoring. Magnitude: nearest of 110k CAD surface samples (part frame). Sign: ray
    parity against the CAD triangles (watertight STL), majority of three skewed rays, evaluated only for the points
    nearest the surface. trimstack.motion.PartNear signs by the single nearest sample normal, which flips on this
    thin-walled part (seen -25.4 mm where parity gives +1.0 mm), so it is not used for the ranking here."""
    RAYS = np.array([[1., .013, .007], [.011, 1., .017], [.009, .019, 1.]])

    def __init__(self, V, triangles):
        self.tree = cKDTree(V)
        self.lo, self.hi = V.min(0) - M.CLEAR_PRUNE_M, V.max(0) + M.CLEAR_PRUNE_M
        v0 = triangles[:, 0]
        self.v0, self.e1, self.e2 = v0, triangles[:, 1] - v0, triangles[:, 2] - v0
        self.tmin, self.tmax = triangles.min(1), triangles.max(1)
        self.span = float(np.max(V.max(0) - V.min(0)))

    def inside(self, pt):
        votes = 0
        for axis, d in enumerate(self.RAYS):
            # Triangles the ray can reach: the ray drifts by at most 0.02 * span off its axis inside the part box.
            o = [i for i in range(3) if i != axis]
            tol = .02 * self.span + 1e-4
            sel = np.all((self.tmin[:, o] <= pt[o] + tol) & (self.tmax[:, o] >= pt[o] - tol), axis=1)
            e1, e2, v0 = self.e1[sel], self.e2[sel], self.v0[sel]
            h = np.cross(d, e2)
            a = np.einsum('ij,ij->i', e1, h)
            ok = np.abs(a) > 1e-12
            f = 1. / a[ok]
            s_ = pt - v0[ok]
            u = f * np.einsum('ij,ij->i', s_, h[ok])
            qv = np.cross(s_, e1[ok])
            v = f * (qv @ d)
            t = f * np.einsum('ij,ij->i', e2[ok], qv)
            votes += int(((u >= 0) & (v >= 0) & (u + v <= 1) & (t > 1e-9)).sum() % 2)
        return votes >= 2

    def min_signed(self, pts, check=4):
        """Minimum signed distance of pts (part frame); +inf when none is inside the pruning box."""
        keep = np.all((pts >= self.lo) & (pts <= self.hi), axis=1)
        if not keep.any():
            return np.inf
        d, _ = self.tree.query(pts[keep])
        best = float(d.min())
        for k in np.argsort(d)[:check]:
            if d[k] < .015 and self.inside(pts[keep][k]):
                return -float(d[k])
        return best


class Scorer:
    """Part-frame trees built once; robot and rack distances per waypoint."""

    def __init__(self, arm):
        self.arm = arm
        self.pc = PartClearance(arm, cad_path(ROOT, SLOT))
        V, N, _ = _cad(cad_path(ROOT, SLOT))
        raw = np.fromfile(cad_path(ROOT, SLOT), offset=84, dtype=[('n', '<f4', (3,)), ('v', '<f4', (3, 3)), ('a', '<u2')])
        self.part = ExactNear(V, raw['v'].astype(float))   # part frame
        self.samples = V[np.linspace(0, len(V) - 1, 4000).astype(int)]
        m, d = arm.m, arm.d
        d.qpos[:] = M.observe_qpos(ROOT, SLOT)
        mj.mj_kinematics(m, d)
        self.boxes = [(d.geom_xpos[g].copy(), d.geom_xmat[g].reshape(3, 3).copy(), m.geom_size[g].copy(), m.geom(g).name)
                      for g in range(m.ngeom) if (m.geom(g).name or '').startswith('source_') and m.geom_type[g] == 6]

    def rack_sdf(self, P):
        best = np.full(len(P), np.inf)
        name = None
        for c, R, h, n in self.boxes:
            loc = np.abs((P - c) @ R) - h
            out = np.linalg.norm(np.maximum(loc, 0), axis=1) + np.minimum(loc.max(1), 0)
            if out.min() < best.min():
                name = n
            best = np.minimum(best, out)
        return best, name

    def score(self, pick, T):
        arm = self.arm
        base = pick.initial_qpos[:7]
        H_ph = np.linalg.inv(np.asarray(pick.candidate['T_part_hand'], float))
        attached = False
        res = dict(robot_part_m=np.inf, robot_part_where=None, part_rack_m=np.inf, part_rack_where=None, rear_end_m=None,
                   phase_min={}, rack_min={})
        for name, _, angles, _ in pick.path:
            attached = attached or name == 'lift'
            for a in angles[::2] if len(angles) > 2 else angles:
                q = np.empty(50)
                q[:7] = base
                q[7:][arm.order] = a
                arm.d.qpos[:] = q
                mj.mj_kinematics(arm.m, arm.d)
                if attached:
                    H = np.eye(4)
                    H[:3, :3] = arm.d.xmat[arm.hand].reshape(3, 3)
                    H[:3, 3] = arm.d.xpos[arm.hand]
                    Tp = H @ H_ph
                else:
                    Tp = np.asarray(T, float)
                Ti = np.linalg.inv(Tp)
                for g, pts in self.pc._points(q):
                    dmin = self.part.min_signed(pts @ Ti[:3, :3].T + Ti[:3, 3])
                    res['phase_min'][name] = round(min(res['phase_min'].get(name, 9.), dmin), 4)
                    if dmin < res['robot_part_m']:
                        res.update(robot_part_m=dmin, robot_part_where=f'{self.pc.names[g]} in {name}')
                if attached:
                    P = self.samples @ Tp[:3, :3].T + Tp[:3, 3]
                    sd, n = self.rack_sdf(P)
                    for c, Rb, h, nb in self.boxes:
                        loc = np.abs((P - c) @ Rb) - h
                        v = float((np.linalg.norm(np.maximum(loc, 0), axis=1) + np.minimum(loc.max(1), 0)).min())
                        if v < .02:
                            res['rack_min'][nb] = round(min(res['rack_min'].get(nb, 9.), v), 4)
                    if sd.min() < res['part_rack_m']:
                        res.update(part_rack_m=float(sd.min()), part_rack_where=f'{n} in {name}')
                    if name == 'withdraw':
                        res['rear_end_m'] = float(P[:, 0].max())
        return res


def plan(T, options, q, **kw):
    try:
        p = M.Pick(ROOT, SLOT, T, options, start=q, keep_left_arm=True, **kw)
    except (M.Unreachable, ValueError) as e:
        return None, [str(e)[:60]]
    return (p if p.candidate is not None else None), [f"{r['id']}: {r['reason'][:60]}" for r in p.rejected]


def row(scorer, T, options, q, label, **kw):
    t0 = time.time()
    p, rej = plan(T, options, q, **kw)
    out = dict(label, ok=p is not None, rejected=rej)
    if p is not None:
        out.update(candidate=p.candidate['id'], **scorer.score(p, T))
        out['clear_10mm'] = bool(out['robot_part_m'] >= .010)
        out['out'] = bool(out['rear_end_m'] is not None and out['rear_end_m'] < -.01)
    out['s'] = round(time.time() - t0, 1)
    for k in ('robot_part_m', 'part_rack_m', 'rear_end_m'):
        if isinstance(out.get(k), float):
            out[k] = round(out[k], 4)
    print(json.dumps(out), flush=True)
    return out


def shifted(T, dy=0., yaw_deg=0.):
    """Estimate perturbation: world y shift and yaw about the part origin."""
    T = np.asarray(T, float).copy()
    T[:3, :3] = rz(np.radians(yaw_deg)) @ T[:3, :3]
    T[1, 3] += dy
    return T


def refine(scorer, bank, T50, qs, rows):
    """Option 1 grid (regrasp torso, front-loaded lateral shift), each plan re-run with the estimate perturbed by its
    observed error scale (+-3 mm in y, +-0.5 deg yaw); rows are ranked by the worst case."""
    from stance_probe import settled_world
    # (waist yaw, waist roll), lateral shift (m), front-loaded fraction, mouth-pivot yaw (deg)
    grid = [(None, 0., 0., 0.)] + [((wy, 0.), lat, .15, 0.) for wy in (-.2, -.3, -.4, -.5) for lat in (0., .02, .03)] + \
        [((wy, 0.), .02, .15, 6.) for wy in (-.3, -.4, -.5)]
    for torso, lat, frac, yaw in grid:
        if torso is None:
            TORSO.clear()
        else:
            TORSO.update(ready=[torso[0], torso[1], 0.], exit=[torso[0] - .2, torso[1], 0.])
        M._Arm._tail = make_tail(lat, yaw, 0., 0., lat_frac=max(frac, 1e-3), pivot='mouth') if (lat or yaw) else ORIG_TAIL
        label = dict(torso='planner default' if torso is None else [torso[0], torso[1], 0.], lat_m=lat, lat_frac=frac,
                     mouth_yaw_deg=yaw)
        r = row(scorer, T50, rank(bank, T50, limit=8), qs, dict(option='1 withdraw', d1=.50, stance='reached', **label),
                pull_m=.365)
        worst, rack = [], []
        for dy, eyaw in ((.003, 0.), (-.003, 0.), (0., .5), (0., -.5)):
            Tp = shifted(T50, dy, eyaw)
            rp = row(scorer, Tp, rank(bank, Tp, limit=8), qs,
                     dict(option='1 robustness', est_dy_m=dy, est_yaw_deg=eyaw, **label), pull_m=.365)
            worst.append(rp.get('robot_part_m') if rp['ok'] else None)
            rack.append(rp)
            rows.append(rp)
        r['worst_robot_part_m'] = None if (None in worst or not r['ok']) else min(worst + [r['robot_part_m']])
        # Part-rack excluding the two contacts already present at rest (upper shelf and the +y cheek; RESTING).
        r['worst_part_rack_new_m'] = min([v for x in rack + [r] for k, v in x.get('rack_min', {}).items()
                                          if k not in RESTING] or [None]) if r['ok'] else None
        rows.append(r)
    # Option 2 again with the best option 1 path family.
    for d1 in (.36, .40, .45):
        T, tilt, drop = settled_world(PID, SLOT, d1)
        if T is None:
            continue
        rear = float((scorer.samples @ T[:3, :3].T + T[:3, 3])[:, 0].max())
        for name, q0 in (('dock', M.observe_qpos(ROOT, SLOT)), ('reached', qs)):
            for wy in (-.2, -.3):
                for lat in (.025, .035):
                    TORSO.update(ready=[wy, 0., 0.], exit=[wy - .2, 0., 0.])
                    M._Arm._tail = make_tail(lat, 0., 0., 0., lat_frac=.15)
                    rows.append(row(scorer, T, rank(bank, T, limit=8), q0.copy(),
                                    dict(option='2 smaller pull + body-clearing', d1=d1, settled_tilt_deg=round(tilt, 2),
                                         stance=name, torso=[wy, 0., 0.], lat_m=lat, lat_frac=.15,
                                         pull_m=round(min(.54, rear + .02), 3)), pull_m=min(.54, rear + .02)))


ORIG_TURN = M._Arm.turn_trim
RESTING = ('source_row1_shelf', 'source_cheek1_1')   # part already within 0.5 mm of these at the estimate


def smaller(scorer, bank, lib, qs, rows):
    """Options 2 and 3: every near-CoM bank and library candidate on its own at settled pulls 0.36-0.50 m, from the
    dock (observe posture, dx 0 / -0.05 / -0.10 m) and the reached stance, with the planner torso and with the
    body-clearing torso and front-loaded lateral shift. A plan refused only for the turning trim is re-planned with
    the turn skipped and scored through the end of the withdraw (labelled turn_skipped)."""
    from stance_probe import settled_world
    part = M._layout(ROOT)[2][PID]
    mass, com = float(part['mass_kg']), np.asarray(part['com_m'], float)
    cands = [('near-CoM', c) for c in bank['candidates']] + [('library', c) for c in lib['candidates']]
    for d1 in (.36, .40, .45, .50):
        T, tilt, drop = settled_world(PID, SLOT, d1)
        if T is None:
            rows.append(dict(option='2/3', d1=d1, ok=False, rejected=['part falls off the shelf in the bench settle']))
            continue
        rear = float((scorer.samples @ T[:3, :3].T + T[:3, 3])[:, 0].max())
        pull = min(.54, rear + .02)
        starts = [('dock', dx, M.observe_qpos(ROOT, SLOT)) for dx in (0., -.05, -.10)] + [('reached', 0., qs)]
        for src, c in cands:
            H = np.asarray(c['T_part_hand'], float)
            hand_x = float((T @ H)[0, 3])
            lever = float(np.linalg.norm(com - H[:3, 3]))
            base = dict(option='2 smaller pull' if d1 < .5 else '3 at 0.50', d1=d1, settled_tilt_deg=round(tilt, 2),
                        source=src, grasp=c['id'], hand_x_m=round(hand_x, 3), lever_m=round(lever, 3),
                        moment_Nm=round(mass * 9.81 * lever, 3), pull_m=round(pull, 3))
            for name, dx, q0 in starts:
                q = q0.copy()
                q[0] += dx
                for variant in ('planner', 'body-clearing'):
                    if variant == 'planner':
                        TORSO.clear()
                        M._Arm._tail = ORIG_TAIL
                    else:
                        TORSO.update(ready=[-.2, 0., 0.], exit=[-.4, 0., 0.])
                        M._Arm._tail = make_tail(.035, 0., 0., 0., lat_frac=.15)
                    lab = dict(base, stance=name, dx=dx, variant=variant)
                    r = row(scorer, T, [c], q, lab, pull_m=pull)
                    if not r['ok'] and any('turning trim' in x for x in r['rejected']):
                        M._Arm.turn_trim = lambda self, q_, part_, cand_: ('turn skipped', .1, *self.bank([q_]))
                        try:
                            r = row(scorer, T, [c], q, dict(lab, turn_skipped=True), pull_m=pull)
                        finally:
                            M._Arm.turn_trim = ORIG_TURN
                    rows.append(r)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('run')
    ap.add_argument('bank')
    ap.add_argument('library')
    ap.add_argument('out')
    ap.add_argument('--quick', action='store_true')
    ap.add_argument('--refine', action='store_true', help='fine grid around the body-clearing withdraw only')
    ap.add_argument('--smaller', action='store_true', help='option 2 and 3 per candidate (near-CoM bank and library)')
    a = ap.parse_args()
    run = Path(a.run)
    st = json.loads((run / 'shelf_stages.json').read_text())
    pol = st['policy']
    T50 = np.array([e for e in pol if e.get('event') == 'pulled estimate'][-1]['T_world_part'])
    se = [e for e in pol if e.get('event') == 'stance estimate'][0]
    qs = np.load(run / 'trajectory.npz')['final_qpos'][:50].copy()
    qs[:2], qs[2] = se['centred_xy'], se['centred_z']
    def public(path):
        cands = [{k: c[k] for k in KEYS if k in c} for c in json.loads(Path(path).read_text())['candidates']]
        return dict(count=len(cands), part_id=PID, candidates=cands)
    bank, lib = public(a.bank), public(a.library)
    hold = M.Pick(ROOT, SLOT, None, [], start=qs)
    scorer = Scorer(hold.arm)
    rear50 = float((scorer.samples @ T50[:3, :3].T + T50[:3, 3])[:, 0].max())
    rows = []
    if a.smaller:
        try:
            smaller(scorer, bank, lib, qs, rows)
        finally:
            M._Arm._tail = ORIG_TAIL
            M._Arm.turn_trim = ORIG_TURN
            TORSO.clear()
        Path(a.out).write_text(json.dumps(dict(label='development; gate pending; planner only, no dynamics',
                                               margin_m=.010, rows=rows), indent=1))
        return
    if a.refine:
        try:
            refine(scorer, bank, T50, qs, rows)
        finally:
            M._Arm._tail = ORIG_TAIL
            TORSO.clear()
        Path(a.out).write_text(json.dumps(dict(label='development; gate pending; planner only, no dynamics',
                                               rear_at_050_m=round(rear50, 4), margin_m=.010, rows=rows), indent=1))
        return
    try:
        # Option 1: body-clearing withdraw at 0.50 m from the reached stance: torso (regrasp and exit) and path.
        paths = [dict(lat_m=0., yaw_deg=0., roll_deg=0., onset=0.),
                 dict(lat_m=.04, yaw_deg=0., roll_deg=0., onset=0., lat_frac=.15),
                 dict(lat_m=0., yaw_deg=8., roll_deg=0., onset=0., pivot='mouth'),
                 dict(lat_m=.03, yaw_deg=6., roll_deg=0., onset=0., lat_frac=.15, pivot='mouth')]
        rolls = (-.3, 0., .15) if a.quick else (-.3, -.15, 0., .15)
        for wy in (0., -.2, -.4):
            for wr in rolls:
                for ey in (0., -.2):
                    for kw in paths:
                        TORSO.update(ready=[wy, wr, 0.], exit=[wy + ey, wr, 0.])
                        M._Arm._tail = make_tail(**kw)
                        rows.append(row(scorer, T50, rank(bank, T50, limit=8), qs,
                                        dict(option='1 withdraw', d1=.50, stance='reached', torso=[wy, wr, 0.],
                                             exit_torso=[wy + ey, wr, 0.], **kw), pull_m=.365))
        TORSO.clear()
        M._Arm._tail = ORIG_TAIL
        # Option 2: smaller pulls with settled poses, from the dock (observe posture) and the reached stance.
        from stance_probe import settled_world
        for d1 in (.36, .40, .45):
            T, tilt, drop = settled_world(PID, SLOT, d1)
            if T is None:
                rows.append(dict(option='2 smaller pull', d1=d1, ok=False, rejected=['part falls']))
                continue
            rear = float((scorer.samples @ T[:3, :3].T + T[:3, 3])[:, 0].max())
            pull = min(.54, rear + .02)
            starts = [('dock', M.observe_qpos(ROOT, SLOT))] + [('reached', qs)]
            for name, q0 in starts:
                for dx in ((0., -.05, -.10) if name == 'dock' else (0.,)):
                    q = q0.copy()
                    q[0] += dx
                    for lat, yaw, onset in ((0., 0., 0.), (.05, 20., .8)):
                        M._Arm._tail = make_tail(lat, yaw, 0., onset)
                        rows.append(row(scorer, T, rank(bank, T, limit=8), q,
                                        dict(option='2 smaller pull', d1=d1, settled_tilt_deg=round(tilt, 2),
                                             stance=name, dx=dx, lat_m=lat, yaw_deg=yaw, onset=onset,
                                             pull_m=round(pull, 3)), pull_m=pull))
            M._Arm._tail = ORIG_TAIL
        # Option 3: library end grasps carried out from 0.50 m; off-support moment from the CAD mass centre.
        part = M._layout(ROOT)[2][PID]
        mass, com = float(part['mass_kg']), np.asarray(part['com_m'], float)
        ranked = rank(lib, T50, limit=len(lib['candidates']))
        for c in ranked[:6]:
            hand = np.asarray(c['T_part_hand'], float)[:3, 3]
            arm_m = float(np.linalg.norm((com - hand)[:2]))   # horizontal lever with the part level (part frame xy)
            r = row(scorer, T50, [c], qs, dict(option='3 end grasp out', d1=.50, stance='reached', grasp=c['id']),
                    pull_m=min(.54, rear50 + .02))
            r.update(lever_m=round(arm_m, 3), moment_Nm=round(mass * 9.81 * arm_m, 3),
                     max_payload_moment_Nm=c.get('max_payload_moment_Nm'))
            rows.append(r)
    finally:
        M._Arm._tail = ORIG_TAIL
        TORSO.clear()
    Path(a.out).write_text(json.dumps(dict(label='development; gate pending; planner only, no dynamics',
                                           rear_at_050_m=round(rear50, 4), margin_m=.010, rows=rows), indent=1))


if __name__ == '__main__':
    main()
