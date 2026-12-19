"""F1 kinematic check (no physics): re-grasp of the hanging tail with a tail-region grasp (library/grasps.generate
family 37-8290: contacts at CAD x -203 and -176 mm). The part pose is a PLANNING STAND-IN: the tail-down rest (release at
trailing end -90, elevation 16.6 deg, lowest point 132 mm under the floor, from the release-map record) and the flat
pose with the trailing end at -20 mm. The grasp wrist-part transform is inferred with H from the 66784 reference, as in
candidate_depth_sweep. Steps: IK at the tail-down pose; a slide path that lifts the part to flat and moves the trailing
end to -20 mm with the grasp held; per step the hand-to-rack clearance (planner geometry).
Usage: python -B tools/insert_study/tail_regrasp.py <candidate-id> ..."""
import json, sys
import numpy as np, mujoco as mj
from trimstack.insert_bench import DOCK_BASE, hold_truth, CANDIDATE_LIB
from trimstack.engine import scene_for, model
from trimstack.job import ROOT
from trimstack.insert_plan import InsertPlanner, ROT_X_90, _rot_y_world
from trimstack.motion import Unreachable

LIB = json.loads(CANDIDATE_LIB.read_text())['candidates']
REF = next(c for c in LIB if c['id'] == 'part1-83-66784-c80')
q_hold, T_truth = hold_truth(model(scene_for('S15', 'standard', True, ROOT)))
H = T_truth @ np.array(REF['T_part_hand'])
P = InsertPlanner(ROOT, 'D01', DOCK_BASE, torso_align=np.array([-0.2, 0., 0.]), torso_end=np.array([0.85, 0.30, 0.40]), z_c=1.17)
segs = P.plan(q_hold, T_truth, REF, push=None, squeeze=0.3, raise_order='pitch', stop_insert=True, place=True,
              open_order='thumb_last', lean_wall=False, release_mode='open')
ins = next(s for s in segs if s[0] == 'insert')
q0 = np.asarray(q_hold, float).copy()
q0[7:50][P.arm.order] = np.asarray(ins[2][-1], float)
q0[:7] = P.base
floor = P.floor_z
y = -0.24
ELEV = np.radians(16.6)


import os
LIFT_DONE_X = float(os.environ.get('LIFT_DONE_X_MM', '-20'))   # the lift completes at this trailing-end x (schedule)


def part_at(t):
    """t=0 tail-down rest (trailing end -90 mm, lowest 132 mm under the floor), t=1 flat with trailing end at -20 mm.
    LIFT_DONE_X_MM sets where the elevation reaches zero along the path (default: at the end, -20 mm)."""
    x_t = -90.0 + 70.0 * t
    u = min(1.0, max(0.0, (x_t - (-90.0)) / (LIFT_DONE_X - (-90.0))))
    elev = (1 - u) * ELEV
    R = _rot_y_world(-elev) @ ROT_X_90
    W = P.hull_V @ R.T
    x_tail = -0.090 + t * 0.070
    low = (floor - 0.132) * (1 - u) + floor * u
    o = np.array([x_tail - W[:, 0].min(), y, low - W[:, 2].min()])
    return o, R


for cid in sys.argv[1:]:
    c = next(x for x in LIB if x['id'] == cid) if any(x['id'] == cid for x in LIB) else None
    if c is None:
        try:
            from trimstack.grasps import generate
        except Exception:
            pass
        print(json.dumps(dict(id=cid, error='not in library file')), flush=True)
        continue
    T_wp = H @ np.linalg.inv(np.array(c['T_part_hand']))
    P.set_in_hand(T_wp)
    closed = P.arm.fingers_q(c['close'])
    rec = dict(id=cid, contacts_cad_x_mm=[round(1e3 * k['point_part_m'][0], 1) for k in c['contacts']])
    # the wrist must hold the grasp at the tail-down pose: part pose -> wrist via the grasp transform
    o0, R0 = part_at(0.0)
    qs0 = q0.copy(); qs0[-7:] = closed
    try:
        pw, Rw = P._wrist_for_part(R0, o0)
        q = P._solve_near(qs0, pw, Rw)
    except Unreachable as e:
        rec.update(tail_down_ik=False, why=str(e)[:120])
        print(json.dumps(rec), flush=True)
        continue
    rec['tail_down_ik'] = True
    rec['tail_down_hand_rack_mm'] = round(1e3 * float(P._hand_rack(q)), 2)
    path = []
    for t in np.linspace(0, 1, 15):
        o, R = part_at(t)
        try:
            pw, Rw = P._wrist_for_part(R, o)
            q = P._solve_near(q, pw, Rw)
        except Unreachable as e:
            rec['slide_fail_at_t'] = round(float(t), 3)
            rec['slide_fail'] = str(e)[:80]
            break
        path.append(round(1e3 * float(P._hand_rack(q)), 2))
        if path[-1] == min(path) and path[-1] < 5.0:
            P.arm.d.qpos[:] = q
            mj.mj_kinematics(P.m, P.arm.d)
            best = (1e9, None)
            for g in P.hand_geoms:
                for r in P.rack_geoms:
                    dd = mj.mj_geomDistance(P.m, P.arm.d, g, r, 0.05, np.zeros(6))
                    if dd < best[0]:
                        best = (dd, (g, r))
            g, r = best[1]
            rec['binding_pair_at_min'] = '%s (%s) vs %s (%s) at t=%.2f, x_tail_mm=%.0f' % (
                P.m.geom(g).name or g, P.m.body(P.m.geom_bodyid[g]).name, P.m.geom(r).name or r,
                P.m.body(P.m.geom_bodyid[r]).name, t, 1e3 * (-0.090 + t * 0.070))
    rec['path_hand_rack_mm'] = path
    rec['path_min_hand_rack_mm'] = min(path) if path else None
    rec['t_reached'] = round(float(t), 3) if path else None
    print(json.dumps(rec), flush=True)
