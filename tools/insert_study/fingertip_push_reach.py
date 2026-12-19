# Scratch/tool: fingertip push reach. Index pad sphere (geom pad_index, r=12 mm) is driven to just behind the trailing
# end-face patch as the trailing end moves +x; wrist IK per step; reports rack clearance of the whole hand.
import json, sys
import numpy as np, mujoco as mj
from trimstack.insert_bench import DOCK_BASE, hold_truth, CANDIDATE_LIB
from trimstack.engine import scene_for, model
from trimstack.job import ROOT
from trimstack.insert_plan import InsertPlanner, ROT_X_90
from trimstack.motion import Unreachable
cid = sys.argv[1] if len(sys.argv) > 1 else 'part1-83-66784-c80'
lib = json.loads(CANDIDATE_LIB.read_text())['candidates']
c = next(x for x in lib if x['id'] == cid)
P = InsertPlanner(ROOT, 'D01', DOCK_BASE, torso_align=np.array([-0.2, 0., 0.]), torso_end=np.array([0.85, 0.30, 0.40]), z_c=1.17)
q_hold, T_truth = hold_truth(model(scene_for('S15', 'standard', True, ROOT)))
ref = next(x for x in lib if x['id'] == 'part1-83-66784-c80')
H = T_truth @ np.array(ref['T_part_hand'])
T_wp = H @ np.linalg.inv(np.array(c['T_part_hand']))
segs = P.plan(q_hold, T_wp, c, push=None, squeeze=0.3, raise_order='pitch', stop_insert=True, place=True, open_order='thumb_last', lean_wall=False, release_mode='open')
ins = [s for s in segs if s[0] == 'insert'][0]
q0 = np.asarray(q_hold, float).copy(); q0[7:50][P.arm.order] = np.asarray(ins[2][-1], float); q0[:7] = P.base
o = P._part_pose(q0)[:3, 3].copy()
# patch centre (part body frame) -> world at the stop origin
pc = np.asarray(P.patch[0], float)     # patch centre, part body frame (end_patch returns (centroid, area))
print('patch centre local (mm)', np.round(1e3 * pc, 1).tolist(), flush=True)
pad_g = next(g for g in range(P.m.ngeom) if P.m.geom(g).name == 'pad_index')
r_pad = float(P.m.geom_size[pad_g][0])
mj.mj_kinematics(P.m, P.arm.d)
# index-pad centre in wrist frame, at the stop posture (wrist frame fixed while the pusher is set)
closed = q0[-7:].copy()
shape = closed.copy(); shape[:] = closed
shape_open_index = P.arm.fingers_q(c['open'])
# index extended: index joints from the open posture, thumb and middle stay closed
names = [P.m.joint(i).name for i in range(P.m.njnt)]
fing = list(P.arm.fingers)
for k, nm in enumerate(fing):
    if 'index' in nm:
        shape[k] = shape_open_index[k]
q = q0.copy(); q[-7:] = shape
p_w, R_w = P._fk(q)
print('stop wrist/pad check: pad centre world (mm)', np.round(1e3 * P.arm.d.geom_xpos[pad_g], 1).tolist(), flush=True)
t_end_stop = o[0] + P.lo[0]
Rw_fixed = R_w.copy()
rows = []
q_cur = q.copy()
for t in list(np.arange(t_end_stop, 0.0, 0.005)) + [0.0, 0.003, 0.006]:
    o_t = np.array([t - P.lo[0], o[1], o[2]])     # part origin when the trailing end is at t (y, z unchanged)
    tgt = o_t + ROT_X_90 @ pc
    tgt[0] = t - r_pad - 0.002                      # pad sphere centre just behind the trailing end face (2 mm), y/z of the patch
    try:
        # pad offset from the wrist in the current posture (fixed in the wrist frame)
        p_cur, R_cur = P._fk(q_cur)
        pad_c = P.arm.d.geom_xpos[pad_g].copy()
        off = R_cur.T @ (pad_c - p_cur)
        p_target_w = tgt - R_cur @ off
        q_cur = P._solve_near(q_cur, p_target_w, R_cur)
    except Unreachable as e:
        rows.append(dict(t_mm=round(1e3 * t, 1), ik='fail'))
        break
    P.arm.d.qpos[:] = q_cur
    mj.mj_kinematics(P.m, P.arm.d)
    rack = 1e3 * P._hand_rack(q_cur)
    hp = 1e3 * float(P._hand_part(q_cur, (o_t, ROT_X_90)))     # hand (except the pad contact) to the part
    pad_err = 1e3 * np.linalg.norm(P.arm.d.geom_xpos[pad_g] - tgt)
    rows.append(dict(t_mm=round(1e3 * t, 1), rack_clear_mm=round(rack, 1), pad_err_mm=round(float(pad_err), 1), hand_part_mm=round(hp, 2)))
    print(json.dumps(rows[-1]), flush=True)
mx = [r['t_mm'] for r in rows if 'rack_clear_mm' in r and r['rack_clear_mm'] >= 3.0]
print(json.dumps(dict(candidate=cid, stop_trailing_end_mm=round(1e3 * t_end_stop, 1),
                      max_trailing_end_mm_with_3mm_clear=max(mx) if mx else None,
                      reached_plus6=bool(any(r.get('t_mm') == 6.0 and r.get('rack_clear_mm', -1) >= 3.0 for r in rows)), min_rack_clear_mm=min(r.get('rack_clear_mm', 1e9) for r in rows if 'rack_clear_mm' in r), hand_part_mm_last=rows[-1].get('hand_part_mm'))))
