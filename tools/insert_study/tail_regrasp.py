"""F1 kinematic check (no physics). Tail re-grasp with a tail-region grasp from the library/grasps.generate family
(validated ids 37-8290-c42/c80/c120 from the library file; contacts CAD x -203 and -176 mm). The grasp wrist-part transform
is inferred with H from the 66784 reference (as in candidate_depth_sweep). Part poses are INTERPOLATED BETWEEN TWO SAVED
PHYSICS REST POSES from the release map (trailing end -90 mm tail-down rest; trailing end -20 mm rest), nominal seed; not a
free pivot model. Per step: hand-to-rack clearance and PART-to-rack clearance (planner geometry), and the binding pair.
Usage: python -B tools/insert_study/tail_regrasp.py <candidate-id> ...   (needs TRIM_ROOT, TRIM_MODELS, MUJOCO_GL=egl)
Set RELEASE_MAP_JSON to the release_map.json used for the rest poses (required; no default). Candidates: TRIM_CANDIDATE_LIB (required)."""
import json, os, sys
from pathlib import Path
import numpy as np, mujoco as mj
from trimstack.insert_bench import DOCK_BASE, hold_truth, CANDIDATE_LIB
from trimstack.engine import scene_for, model
from trimstack.job import ROOT
from trimstack.insert_plan import InsertPlanner, ROT_X_90
from trimstack.motion import Unreachable

LIB = json.loads(CANDIDATE_LIB.read_text())['candidates']
REF = next(c for c in LIB if c['id'] == 'part1-83-66784-c80')
if not os.environ.get('RELEASE_MAP_JSON'):
    raise SystemExit('RELEASE_MAP_JSON must be set to a release_map.json (no workstation default path)')
RM = json.loads(Path(os.environ['RELEASE_MAP_JSON']).read_text())


def rest_pose(x_mm):
    case = next(c for c in RM['cases'] if c['tilt'] == 'roll90' and abs(c['trailing_end_x_mm'] - x_mm) < 1e-6)
    run = next(r for r in case['runs'] if r.get('seed') is None)
    return np.asarray(run['final_pose_m_wxyz'], float)


REST_A, REST_B = rest_pose(-90.0), rest_pose(-20.0)


def part_at(t):
    """Position lerp and quaternion lerp (normalised) between the two physics rest poses (world frame, absolute qpos)."""
    qa, qb = REST_A[3:7], REST_B[3:7]
    if np.dot(qa, qb) < 0:
        qb = -qb
    q = (1 - t) * qa + t * qb
    q = q / np.linalg.norm(q)
    r = np.empty(9)
    mj.mju_quat2Mat(r, q)
    p = (1 - t) * REST_A[:3] + t * REST_B[:3]
    return p, r.reshape(3, 3)


q_hold, T_truth = hold_truth(model(scene_for('S15', 'standard', True, ROOT)))
H = T_truth @ np.array(REF['T_part_hand'])
P = InsertPlanner(ROOT, 'D01', DOCK_BASE, torso_align=np.array([-0.2, 0., 0.]), torso_end=np.array([0.85, 0.30, 0.40]), z_c=1.17)
segs = P.plan(q_hold, T_truth, REF, push=None, squeeze=0.3, raise_order='pitch', stop_insert=True, place=True,
              open_order='thumb_last', lean_wall=False, release_mode='open')
ins = next(s for s in segs if s[0] == 'insert')
q0 = np.asarray(q_hold, float).copy()
q0[7:50][P.arm.order] = np.asarray(ins[2][-1], float)
q0[:7] = P.base

for cid in sys.argv[1:]:
    c = next((x for x in LIB if x['id'] == cid), None)
    if c is None:
        print(json.dumps(dict(id=cid, error='not in the library file')), flush=True)
        continue
    T_wp = H @ np.linalg.inv(np.array(c['T_part_hand']))
    P.set_in_hand(T_wp)
    closed = np.asarray(P.arm.fingers_q(c['close']), float)
    rec = dict(id=cid, contacts_cad_x_mm=[round(1e3 * k['point_part_m'][0], 1) for k in c['contacts']])
    o0, R0 = part_at(0.0)
    qs = q0.copy()
    qs[-7:] = closed
    try:
        q = P._solve_near(qs, *P._wrist_for_part(R0, o0))
    except Unreachable as e:
        rec.update(tail_down_ik=False, why=str(e)[:120])
        print(json.dumps(rec), flush=True)
        continue
    rec.update(tail_down_ik=True, steps=[])
    worst = None
    for t in np.linspace(0, 1, 11):
        o, R = part_at(t)
        try:
            q = P._solve_near(q, *P._wrist_for_part(R, o))
        except Unreachable as e:
            rec.update(slide_ik_fail_at_t=round(float(t), 2), why=str(e)[:80])
            break
        hand = 1e3 * float(P._hand_rack(q))
        part = float(P.part_rack_detail(q, (o, R))['dist_mm'])     # already in mm
        P.arm.d.qpos[:] = q
        mj.mj_kinematics(P.m, P.arm.d)
        best = (1e9, None)
        if hand < 5.0:
            for g in P.hand_geoms:
                for r in P.rack_geoms:
                    dd = mj.mj_geomDistance(P.m, P.arm.d, g, r, 0.05, np.zeros(6))
                    if dd < best[0]:
                        best = (dd, (g, r))
            g, r = best[1]
            pair = '%s (%s) vs %s (%s)' % (P.m.geom(g).name or g, P.m.body(P.m.geom_bodyid[g]).name,
                                           P.m.geom(r).name or r, P.m.body(P.m.geom_bodyid[r]).name)
        else:
            pair = None
        rec['steps'].append(dict(t=round(float(t), 2), tail_x_mm=round(1e3 * float((P.hull_V @ R.T + o)[:, 0].min()), 1),
                                 hand_rack_mm=round(hand, 2), part_rack_mm=round(part, 2), binding_hand_pair=pair))
    hr = [s_['hand_rack_mm'] for s_ in rec['steps']]
    rec['min_hand_rack_mm'] = min(hr) if hr else None
    rec['min_part_rack_mm'] = min(s_['part_rack_mm'] for s_ in rec['steps']) if rec['steps'] else None
    print(json.dumps(rec), flush=True)
