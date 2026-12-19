"""Kinematic study (no physics): for each destination slot, plan 66784's insert stop, sweep the wrist along +x in 10 mm
steps, and report the open-hand limit (last depth with >= 5 mm hand-to-rack clearance), the hand-rack pair that sets
it, and the closed-grip limit. Usage: python -B tools/insert_study/depth_binding.py D01 [D02 ...]
Needs TRIM_ROOT, TRIM_MODELS, MUJOCO_GL=egl, PYTHONPATH=<worktree>."""
import json, sys
import numpy as np, mujoco as mj
from trimstack.insert_bench import DOCK_BASE, hold_truth, CANDIDATE_LIB, dest_slots
from trimstack.engine import scene_for, model
from trimstack.job import ROOT
from trimstack.insert_plan import InsertPlanner, ROT_X_90
from trimstack.motion import Unreachable

CID = 'part1-83-66784-c80'
cand = next(c for c in json.loads(CANDIDATE_LIB.read_text())['candidates'] if c['id'] == CID)
q_hold, T_truth = hold_truth(model(scene_for('S15', 'standard', True, ROOT)))   # 66784 is the reference hold


def pair_name(m, g, r):
    return '%s (body %s) vs %s (body %s)' % (m.geom(g).name or 'geom%d' % g, m.body(m.geom_bodyid[g]).name,
                                             m.geom(r).name or 'geom%d' % r, m.body(m.geom_bodyid[r]).name)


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


# Slots other than D01 are swept from the D01 stop posture with the insertion base shifted by the slot offset
# (same grasp, same rack model: the rack is shared, so the cheek that binds is read from the same geometry).
dests = [a for a in sys.argv[1:] if a.startswith('D')] or ['D01']
P = InsertPlanner(ROOT, 'D01', DOCK_BASE, torso_align=np.array([-0.2, 0., 0.]), torso_end=np.array([0.85, 0.30, 0.40]), z_c=1.17)
slot_pos = {k: np.asarray(v['pos'], float) for k, v in dest_slots(ROOT).items()}
segs = P.plan(q_hold, T_truth, cand, push=None, squeeze=0.3, raise_order='pitch', stop_insert=True, place=True,
              open_order='thumb_last', lean_wall=False, release_mode='open')
ins = next(s for s in segs if s[0] == 'insert')
q_stop = np.asarray(q_hold, float).copy()
q_stop[7:50][P.arm.order] = np.asarray(ins[2][-1], float)
q_stop[:7] = P.base
o_stop = P._part_pose(q_stop)[:3, 3].copy()
for dest in dests:
    rec = dict(dest=dest)
    shift = slot_pos[dest] - slot_pos['D01']
    o = o_stop + shift
    q = q_stop.copy()
    closed = q[-7:].copy()
    opened = P.arm.fingers_q(cand['open'])
    rec.update(planned=True, shift_mm=np.round(1e3 * shift, 1).tolist(), stop_origin_mm=np.round(1e3 * o, 1).tolist(),
               trailing_end_x_mm=round(1e3 * (o[0] + P.lo[0]), 1))
    qcur = q.copy()
    for dx in np.arange(0.0, 0.2001, 0.01):
        try:
            qcur = P._solve_near(qcur, *P._wrist_for_part(ROT_X_90, o + np.array([dx, 0., 0.])))
        except Unreachable:
            rec.setdefault('ik_limit_mm', round(1e3 * dx))
            break
        qo = qcur.copy(); qo[-7:] = opened
        qc = qcur.copy(); qc[-7:] = closed
        ro = 1e3 * P._hand_rack(qo)
        rc = 1e3 * P._hand_rack(qc)
        if ro < 5.0 and 'open_limit_mm' not in rec:
            if dx == 0.0:
                rec['open_limit_mm'] = 'blocked at stop'     # open clearance already below 5 mm at the stop
            else:
                rec['open_limit_mm'] = round(1e3 * (dx - 0.01))
            dist, (g, r) = closest_pair(P, qo)
            rec['binding_pair_open'] = pair_name(P.m, g, r)
            rec['binding_clearance_mm'] = round(1e3 * dist, 2)
        if rc < 5.0 and 'closed_limit_mm' not in rec:
            rec['closed_limit_mm'] = 'blocked at stop' if dx == 0.0 else round(1e3 * (dx - 0.01))
            dist, (g, r) = closest_pair(P, qc)
            rec['binding_pair_closed'] = pair_name(P.m, g, r)
        if 'open_limit_mm' in rec and 'closed_limit_mm' in rec:
            break
    print(json.dumps(rec), flush=True)
