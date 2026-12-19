"""Kinematic reach study (no physics) for a (part family, slot) pair: wrist IK at the final insert pose, a base (pelvis
x, z) grid, and a depth sweep of the gripped end from outside the mouth to the required trailing end X.

Per candidate: set_in_hand(inv(T_part_hand)) (convention checked by wrist_convention_check.py). The part is placed in the
slot at the given rotation (euler XYZ, deg) with its trailing end at --x-req mm; z is the bottom-rest (default) or the slot centre.
For each base in the grid the final wrist pose is solved from the D01 dock seed. If it solves, the trailing end is
swept outward from --x-req to --x-start (IK seeded from the final pose, joint-jump guard 0.28 rad). A base is chosen only if
open and closed sweeps keep hand-rack >= --clear and part-rack >= 0 over every step from --x-start to --x-req.
Origin: slot centre (y_c, z_c) as the planner's targets(); x from the trailing end.
Usage: python -B tools/insert_study/part_slot_reach.py --root R --worktree W --part part3 --slot D13 --euler 0 0 0 --lib LIB --out DIR
"""
import argparse, json, sys
from pathlib import Path
import numpy as np, mujoco as mj

ap = argparse.ArgumentParser()
ap.add_argument('--root', required=True)
ap.add_argument('--worktree', required=True)
ap.add_argument('--part', required=True)
ap.add_argument('--slot', required=True)
ap.add_argument('--euler', nargs=3, type=float, default=[0., 0., 0.])
ap.add_argument('--lib', required=True)
ap.add_argument('--ids', default='')
ap.add_argument('--x-req', type=float, default=6.0, help='required trailing (gripped) end x, mm')
ap.add_argument('--x-start', type=float, default=-300.0)
ap.add_argument('--step', type=float, default=10.0)
ap.add_argument('--clear', type=float, default=5.0)
ap.add_argument('--bx', default='-0.60,-0.55,-0.50,-0.45,-0.40')
ap.add_argument('--bz', default='0.60,0.66,0.72,0.78')
ap.add_argument('--z-mode', choices=['bottom', 'slot'], default='bottom',
                help='bottom: lowest point 2 mm above the floor (physical rest); slot: origin on the slot centre z_c')
ap.add_argument('--out', required=True)
a = ap.parse_args()
sys.path.insert(0, a.worktree)
from trimstack.insert_plan import InsertPlanner
from trimstack.insert_bench import DOCK_BASE
from trimstack.motion import dock_qpos, Unreachable

ROOT = a.root
qe = np.empty(4)
mj.mju_euler2Quat(qe, np.radians(a.euler), 'XYZ')
R = np.empty(9); mj.mju_quat2Mat(R, qe); R = R.reshape(3, 3)
cands = json.loads(Path(a.lib).read_text())['candidates']
if a.ids:
    want = a.ids.split(',')
    cands = [c for c in cands if c['id'] in want]


def pair_name(m, g, r):
    return '%s/%s vs %s/%s' % (m.geom(g).name or g, m.body(m.geom_bodyid[g]).name,
                               m.geom(r).name or r, m.body(m.geom_bodyid[r]).name)


def closest_pair(P, q):
    d = P.arm.d
    d.qpos[:] = q
    mj.mj_kinematics(P.m, d)
    best = (1e9, None)
    z = np.zeros(6)
    for g in P.hand_geoms:
        for r in P.rack_geoms:
            dist = mj.mj_geomDistance(P.m, d, g, r, 0.05, z)
            if dist < best[0]:
                best = (dist, (g, r))
    return best


def origin_for(P, X_trail_mm):
    u = P.hull_V @ R.T
    # planner convention: part origin on the slot centre line (y_c, z_c); trailing end at X_trail_mm
    z = P.z_c if a.z_mode == 'slot' else P.floor_z + 0.002 - u[:, 2].min()
    return np.array([X_trail_mm * 1e-3 - u[:, 0].min(), P.y_c, z])


def seed_for(base):
    # the D01 dock posture (arm, torso, fingers, and its own base y and quaternion); base x and z are the grid values
    q = dock_qpos(ROOT, 'D01')
    q[0], q[2] = base[0], base[2]
    return q


def sweep_one(P, base, q_fin, finger_spec, xs):
    """Outward sweep from the required pose q_fin (X = x_req) to xs[0] (outside). Each step is an IK solve seeded
    from the previous step. A step passes when the IK solves, the joint step is <= 0.28 rad (same guard as
    _ik_track), the hand-rack clearance is >= clear and the part-rack distance is >= 0 (no penetration).
    clear_from_mm: smallest X such that every step in [X, x_req] passes (the insertion path from outside must
    pass every step from xs[0]; the sweep reports the contiguous pass from the required end)."""
    try:
        fq = P.arm.fingers_q(finger_spec)
    except Unreachable:
        return dict(finger_limit=True)
    qi = q_fin.copy()
    qi[-7:] = fq
    steps, binding_at_fail = [], None
    passed = {}
    for X in xs[::-1]:                     # from x_req outward
        Rw2, pw2 = None, None
        pw2, Rw2 = P._wrist_for_part(R, origin_for(P, X))
        q_prev = qi.copy()
        try:
            qi = P._solve_near(qi, pw2, Rw2)
            qi[-7:] = fq
            jump = float(np.abs(qi[36:43] - q_prev[36:43]).max())
            if jump > 0.28:
                raise Unreachable('joint jump %.3f' % jump)
        except Unreachable as exc:
            steps.append((round(float(X), 1), None, str(exc)[:40]))
            passed[round(float(X), 1)] = False
            qi = q_prev
            continue
        d_hand = float(P._hand_rack(qi))
        d_part, _ = P._clearance(qi)
        ok = (d_hand * 1e3 >= a.clear) and (d_part >= 0.0)
        passed[round(float(X), 1)] = ok
        steps.append((round(float(X), 1), round(d_hand * 1e3, 2), round(d_part * 1e3, 2)))
        if not ok and binding_at_fail is None:
            binding_at_fail = pair_name(P.m, *closest_pair(P, qi)[1]) if d_hand * 1e3 < a.clear else 'part-rack'
    steps.reverse()
    # smallest X with every step in [X, x_req] passing
    clear_from = None
    for X in sorted(passed.keys(), reverse=True):
        if passed[X]:
            clear_from = X
        else:
            break
    return dict(steps=steps, clear_from_mm=clear_from, first_fail_binding=binding_at_fail,
                reaches_x_req=bool(passed.get(round(float(a.x_req), 1), False)))


def run_candidate(c):
    res = dict(id=c['id'], part=a.part, slot=a.slot, euler_deg=a.euler, x_req_mm=a.x_req, grid=[], chosen_base=None)
    xs = np.append(np.arange(a.x_start, a.x_req - 1e-6, a.step), a.x_req)
    for bx in [float(v) for v in a.bx.split(',')]:
        for bz in [float(v) for v in a.bz.split(',')]:
            base = dock_qpos(ROOT, 'D01')[:7].copy(); base[0] = bx; base[2] = bz
            P = InsertPlanner(ROOT, a.slot, base, part_id=a.part)
            P.set_in_hand(np.linalg.inv(np.asarray(c['T_part_hand'], float)))
            pw, Rw = P._wrist_for_part(R, origin_for(P, a.x_req))
            row = dict(bx=bx, bz=bz)
            try:
                q_fin = P._solve_near(seed_for(base), pw, Rw)
                row['final_ik'] = True
            except Unreachable as exc:
                row['final_ik'] = False
                row['final_err'] = str(exc)[:80]
                res['grid'].append(row)
                continue
            row['open'] = sweep_one(P, base, q_fin, c['open'], xs)
            row['close'] = sweep_one(P, base, q_fin, c['close'], xs)
            res['grid'].append(row)
            x0 = round(float(xs[0]), 1)
            if (row['open'].get('reaches_x_req') and row['close'].get('reaches_x_req')
                    and row['open'].get('clear_from_mm') == x0 and row['close'].get('clear_from_mm') == x0):
                res['chosen_base'] = [bx, bz]
                return res
    return res


out = Path(a.out); out.mkdir(parents=True, exist_ok=True)
allres = []
for c in cands:
    r = run_candidate(c)
    allres.append(r)
    n_ik = sum(1 for g in r['grid'] if g.get('final_ik'))
    print(c['id'], 'final-IK bases %d/%d' % (n_ik, len(r['grid'])), 'chosen', r['chosen_base'], flush=True)
(out / ('reach_%s_%s.json' % (a.part, a.slot))).write_text(json.dumps(allres, indent=1, default=float))
print('done', flush=True)
