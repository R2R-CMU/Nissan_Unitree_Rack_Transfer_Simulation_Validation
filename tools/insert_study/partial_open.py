"""A1 kinematic (no physics): hand-to-rack clearance at a release depth as the fingers open from the closed grip (alpha 0)
to the candidate's open posture (alpha 1). Wrist follows the part origin along +x from the planner's stop posture
(trailing end -113 mm) to each depth. Reports the largest alpha with >= 5 mm clearance per depth, and the binding pair.
Usage: python -B tools/insert_study/partial_open.py [depths_mm...]   (needs TRIM_ROOT, TRIM_MODELS, MUJOCO_GL=egl, PYTHONPATH)"""
import json, sys
import numpy as np, mujoco as mj
from trimstack.insert_bench import DOCK_BASE, hold_truth, CANDIDATE_LIB
from trimstack.engine import scene_for, model
from trimstack.job import ROOT
from trimstack.insert_plan import InsertPlanner, ROT_X_90
from trimstack.motion import Unreachable

CID = 'part1-83-66784-c80'
cand = next(c for c in json.loads(CANDIDATE_LIB.read_text())['candidates'] if c['id'] == CID)
q_hold, T_truth = hold_truth(model(scene_for('S15', 'standard', True, ROOT)))
P = InsertPlanner(ROOT, 'D01', DOCK_BASE, torso_align=np.array([-0.2, 0., 0.]), torso_end=np.array([0.85, 0.30, 0.40]), z_c=1.17)
segs = P.plan(q_hold, T_truth, cand, push=None, squeeze=0.3, raise_order='pitch', stop_insert=True, place=True,
              open_order='thumb_last', lean_wall=False, release_mode='open')
ins = next(s for s in segs if s[0] == 'insert')
q0 = np.asarray(q_hold, float).copy()
q0[7:50][P.arm.order] = np.asarray(ins[2][-1], float)
q0[:7] = P.base
o = P._part_pose(q0)[:3, 3].copy()
closed = q0[-7:].copy()
opened = np.asarray(P.arm.fingers_q(cand['open']), float)
depths = [float(a) for a in sys.argv[1:]] or [0, 10, 23, 33, 43, 50]
print(json.dumps(dict(stop_trailing_end_mm=round(1e3 * (o[0] + P.lo[0]), 1))), flush=True)
for dmm in depths:
    dx = dmm * 1e-3
    try:
        qw = P._solve_near(q0, *P._wrist_for_part(ROT_X_90, o + np.array([dx, 0., 0.])))
    except Unreachable as e:
        print(json.dumps(dict(depth_mm=dmm, ik=False)), flush=True)
        continue
    best_alpha, rows = None, []
    for a in np.linspace(0, 1, 11):
        qa = qw.copy()
        qa[-7:] = (1 - a) * closed + a * opened
        c = 1e3 * float(P._hand_rack(qa))
        rows.append((round(float(a), 1), round(c, 1)))
        if c >= 5.0:
            best_alpha = float(a)
    rec = dict(depth_mm=dmm, trailing_end_mm=round(1e3 * (o[0] + dx + P.lo[0]), 1), ik=True,
               max_alpha_clear_5mm=best_alpha, clearance_by_alpha=rows)
    print(json.dumps(rec), flush=True)
