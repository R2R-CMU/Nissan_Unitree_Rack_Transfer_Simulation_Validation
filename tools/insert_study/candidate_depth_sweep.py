# Kinematic study tool (no physics). Wrist-part transform inferred from the library hand frame with H calibrated on 66784; see the report.
# Scratch/tool: per-candidate insertion-depth sweep. Wrist-part transform per candidate is inferred from the library
# hand frame with a fixed hand-in-wrist offset H calibrated on candidate 66784 (H = T_truth @ T_part_hand).
# Reports: insert-stop posture, bottom-face trailing pad x, trailing end x, and hand-rack clearance vs depth.
import json, sys
import numpy as np
from trimstack.insert_bench import DOCK_BASE, hold_truth, CANDIDATE_LIB
from trimstack.engine import scene_for, model
from trimstack.job import ROOT
from trimstack.insert_plan import InsertPlanner, ROT_X_90
from trimstack.motion import Unreachable
ids = sys.argv[1:] or None
lib = json.loads(CANDIDATE_LIB.read_text())['candidates']
P = InsertPlanner(ROOT, 'D01', DOCK_BASE, torso_align=np.array([-0.2, 0., 0.]), torso_end=np.array([0.85, 0.30, 0.40]), z_c=1.17)
q_hold, T_truth = hold_truth(model(scene_for('S15', 'standard', True, ROOT)))
ref = next(c for c in lib if c['id'] == 'part1-83-66784-c80')
H = T_truth @ np.array(ref['T_part_hand'])
np.set_printoptions(precision=3, suppress=True)
print('H (hand in wrist, inferred)', H.round(3).tolist(), flush=True)
V = np.asarray(P.hull_V)
for c in lib:
    if ids and c['id'] not in ids:
        continue
    rec = dict(id=c['id'], flags={k: c.get(k) for k in ('validated', 'scope', 'bench_full', 'bench_robust', 'bench_short', 'adverse_pass', 'sampled_rack_lower_mm', 'sampled_digit_lower_mm', 'max_payload_moment_Nm', 'clear_draw_m')})
    try:
        T_wp = H @ np.linalg.inv(np.array(c['T_part_hand']))
        segs = P.plan(q_hold, T_wp, c, push=None, squeeze=0.3, raise_order='pitch', stop_insert=True, place=True,
                      open_order='thumb_last', lean_wall=False, release_mode='open')
        ins = [s for s in segs if s[0] == 'insert'][0]
        q_stop = np.asarray(q_hold, float).copy()
        mot = np.asarray(ins[2][-1], float)
        q_stop[7:50][P.arm.order] = mot
        q_stop[:7] = P.base
        o = P._part_pose(q_stop)[:3, 3].copy()
        W = o + V @ ROT_X_90.T
        zb = W[:, 2].min()
        bottom = W[W[:, 2] < zb + 0.002]
        rec.update(stop_origin_x_mm=round(1e3 * o[0], 1), trailing_end_x_mm=round(1e3 * W[:, 0].min(), 1),
                   trailing_pad_x_mm=round(1e3 * bottom[:, 0].min(), 1), planned=True)
        closed = q_stop[-7:].copy(); opened = P.arm.fingers_q(c['open'])
        qcur = q_stop.copy(); rows = []
        for dx in np.arange(0.0, 0.2001, 0.01):
            try:
                qcur = P._solve_near(qcur, *P._wrist_for_part(ROT_X_90, o + np.array([dx, 0., 0.])))
            except Unreachable:
                break
            qc = qcur.copy(); qc[-7:] = closed; qo = qcur.copy(); qo[-7:] = opened
            rows.append((round(1e3 * dx), round(1e3 * P._hand_rack(qc), 1), round(1e3 * P._hand_rack(qo), 1)))
        ok_c = [r[0] for r in rows if r[1] >= 5.]; ok_o = [r[0] for r in rows if r[2] >= 5.]
        rec.update(max_depth_closed_5mm_mm=max(ok_c) if ok_c else None, max_depth_open_5mm_mm=max(ok_o) if ok_o else None,
                   trailing_pad_x_at_open_limit_mm=round(rec['trailing_pad_x_mm'] + (max(ok_o) if ok_o else 0), 1))
    except Unreachable as e:
        rec.update(planned=False, why=str(e)[:160])
    except Exception as e:
        rec.update(planned=False, why='error %s: %s' % (type(e).__name__, str(e)[:160]))
    print(json.dumps(rec), flush=True)
