"""F3 kinematic check (no physics). Palm/wrist under the hanging tail of part1, with the part at the PHYSICS rest poses
saved by release_map.py (trailing end -90 mm tail-down rest; trailing end -20 mm rest; nominal seed). Two studies:
  grid  (default): wrist targets (x, z relative to floor) x wrist pitch about world y at the -90 rest; IK from the planner's
        stop posture; hand-to-part (tail) and hand-to-rack clearance per target.
  push  (--push): the wrist follows x from -0.12 m to -0.02 m at the -20 rest with palm height floor-0.05 (pitch 45 deg);
        reports IK success, hand-to-rack and part-to-rack clearance per step, and the binding hand pair.
Usage: python -B tools/insert_study/palm_under_tail.py [--push]   (needs TRIM_ROOT, TRIM_MODELS, MUJOCO_GL=egl)"""
import json, os, sys
from pathlib import Path
import numpy as np, mujoco as mj
from trimstack.insert_bench import DOCK_BASE, hold_truth, CANDIDATE_LIB
from trimstack.engine import scene_for, model
from trimstack.job import ROOT
from trimstack.insert_plan import InsertPlanner, PUSH_PITCHES_DEG, _rot_y_world
from trimstack.motion import Unreachable

PUSH = '--push' in sys.argv
if not os.environ.get('RELEASE_MAP_JSON'):
    raise SystemExit('RELEASE_MAP_JSON must be set to a release_map.json (no workstation default path)')
RM = json.loads(Path(os.environ['RELEASE_MAP_JSON']).read_text())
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
closed = q0[-7:].copy()
p_w0, R_w0 = P._fk(q0)
floor = P.floor_z


def rest(x_mm):
    case = next(c for c in RM['cases'] if c['tilt'] == 'roll90' and abs(c['trailing_end_x_mm'] - x_mm) < 1e-6)
    run = next(r for r in case['runs'] if r.get('seed') is None)
    f = np.asarray(run['final_pose_m_wxyz'], float)
    r = np.empty(9)
    mj.mju_quat2Mat(r, f[3:7])
    return f[:3], r.reshape(3, 3)


def pair(q):
    P.arm.d.qpos[:] = q
    mj.mj_kinematics(P.m, P.arm.d)
    best = (1e9, None)
    for g in P.hand_geoms:
        for r_ in P.rack_geoms:
            dd = mj.mj_geomDistance(P.m, P.arm.d, g, r_, 0.05, np.zeros(6))
            if dd < best[0]:
                best = (dd, (g, r_))
    g, r_ = best[1]
    return '%s (%s) vs %s (%s)' % (P.m.geom(g).name or g, P.m.body(P.m.geom_bodyid[g]).name,
                                   P.m.geom(r_).name or r_, P.m.body(P.m.geom_bodyid[r_]).name)


if PUSH:
    o, R = rest(-20.0)
    Rp = _rot_y_world(np.radians(45)) @ R_w0
    qc = q0.copy()
    qc[-7:] = closed
    rows = []
    for xw in np.arange(-0.12, -0.0199, 0.01):
        try:
            qc = P._solve_near(qc, np.array([xw, p_w0[1], floor - 0.05]), Rp)
        except Unreachable:
            rows.append(dict(x_w_mm=round(1e3 * xw), ik='fail', joint_note='wrist IK fails at this x'))
            break
        rows.append(dict(x_w_mm=round(1e3 * xw), ik='ok', hand_rack_mm=round(1e3 * float(P._hand_rack(qc)), 2),
                         part_rack_mm=round(float(P.part_rack_detail(qc, (o, R))['dist_mm']), 2),
                         hand_part_mm=round(1e3 * float(P._hand_part(qc, (o, R))), 2)))
    print(json.dumps(dict(study='push at -20 rest', wrist_rows=rows)), flush=True)
    sys.exit(0)

o, R = rest(-90.0)
rows = []
for xw in [-0.14, -0.12, -0.10, -0.08, -0.06, -0.04, -0.02]:
    for dz in [-0.16, -0.14, -0.12, -0.10, -0.08]:
        for pitch in PUSH_PITCHES_DEG:
            R_t = _rot_y_world(np.radians(pitch)) @ R_w0
            qs = q0.copy()
            qs[-7:] = closed
            try:
                qq = P._solve_near(qs, np.array([xw, p_w0[1], floor + dz]), R_t)
            except Unreachable:
                rows.append(dict(x_w_mm=round(1e3 * xw), z_rel_floor_mm=round(1e3 * dz), pitch=pitch, ik=False))
                continue
            rows.append(dict(x_w_mm=round(1e3 * xw), z_rel_floor_mm=round(1e3 * dz), pitch=pitch, ik=True,
                             hand_part_mm=round(1e3 * float(P._hand_part(qq, (o, R))), 2),
                             hand_rack_mm=round(1e3 * float(P._hand_rack(qq)), 2),
                             part_rack_mm=round(float(P.part_rack_detail(qq, (o, R))['dist_mm']), 2)))
ok = [r for r in rows if r['ik']]
print(json.dumps(dict(study='palm under -90 rest', ik_ok=len(ok), ik_total=len(rows))), flush=True)
for r in ok:
    print(json.dumps(r), flush=True)
