"""F3 kinematic check (no physics). Palm/wrist under the hanging tail of part1 at the tail-down rest (release at trailing
end -90 mm, long-axis elevation 16.6 deg, lowest point 132 mm under the floor: the release-map record, used here as a
PLANNING STAND-IN built from the CAD box and those numbers, not from sim body poses). Grid over wrist targets outside the
mouth (x < 0) and wrist pitch about world y; IK from the planner's stop posture; reports IK success, hand-to-part and
hand-to-rack clearance per target. Usage: python -B tools/insert_study/palm_under_tail.py"""
import json
import numpy as np, mujoco as mj
from trimstack.insert_bench import DOCK_BASE, hold_truth, CANDIDATE_LIB
from trimstack.engine import scene_for, model
from trimstack.job import ROOT
from trimstack.insert_plan import InsertPlanner, ROT_X_90, PUSH_PITCHES_DEG, _rot_y_world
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
closed = q0[-7:].copy()
p_w0, R_w0 = P._fk(q0)
floor = P.floor_z
y_part = -0.2475 + 0.0075     # D01 slot centre (lean walls at -0.315 and -0.18); part held at the slot centre line
ELEV = np.radians(16.6)


def part_pose(x_tail, lowest_z, elev):
    """Long axis tilted so the trailing end is the lowest end: R = Ry(-elev) @ ROT_X_90 (planning stand-in)."""
    R = _rot_y_world(-elev) @ ROT_X_90
    v = P.hull_V
    W = v @ R.T
    o = np.array([x_tail - W[:, 0].min(), y_part, lowest_z - W[:, 2].min()])
    return o, R


o_tail, R_tail = part_pose(-0.090, floor - 0.132, ELEV)
pose_tail = (o_tail, R_tail)
lead_z = (P.hull_V @ R_tail.T + o_tail)[:, 2].max()
print(json.dumps(dict(stand_in='tail-down rest, release X=-90, elev 16.6 deg, lowest 132 mm under floor',
                      origin_mm=np.round(1e3 * o_tail, 1).tolist(), leading_top_z_mm=round(1e3 * (lead_z - floor), 1),
                      tail_x_mm=round(1e3 * (P.hull_V @ R_tail.T + o_tail)[:, 0].min(), 1))), flush=True)
rows = []
import sys
XW = [float(a) for a in sys.argv[1:]] or [-0.10, -0.08, -0.06, -0.04, -0.02]
for xw in XW:
    for dz in [-0.16, -0.14, -0.12, -0.10, -0.08]:
        zw = floor + dz
        for pitch in PUSH_PITCHES_DEG:
            R_t = _rot_y_world(np.radians(pitch)) @ R_w0
            pw = np.array([xw, p_w0[1], zw])
            q = q0.copy()
            q[-7:] = closed
            try:
                qs = P._solve_near(q, pw, R_t)
            except Unreachable:
                rows.append(dict(x_w_mm=round(1e3 * xw), z_rel_floor_mm=round(1e3 * dz), pitch=pitch, ik=False))
                continue
            rows.append(dict(x_w_mm=round(1e3 * xw), z_rel_floor_mm=round(1e3 * dz), pitch=pitch, ik=True,
                             hand_part_mm=round(1e3 * float(P._hand_part(qs, pose_tail)), 2),
                             hand_rack_mm=round(1e3 * float(P._hand_rack(qs)), 2)))
ok = [r for r in rows if r['ik']]
print(json.dumps(dict(ik_ok=len(ok), ik_total=len(rows))), flush=True)
for r in ok[:200]:
    print(json.dumps(r), flush=True)
