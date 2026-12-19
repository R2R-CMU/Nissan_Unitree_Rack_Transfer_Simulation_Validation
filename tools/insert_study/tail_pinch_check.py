"""Tail pinch search and kinematic check at the tail-down rest pose (part1, D01, no physics).

Step 1: trimstack.grasp_pinch.tail_bank searches two-pad inverse grasps on the CAD tail band (x <= -211 mm, down to the
extreme trailing end) at the physics rest pose (trailing end -90 mm, roll 90, nominal seed; release_map_rest_poses.json).
The search bench has no fixture geoms (spec no_rack); its frame is world minus the D01 slot centre.
Step 2: each candidate is transferred to the insert planner (D01 rack, arm IK): the wrist-to-part transform is taken
from the bench (translation invariant), the part is put at the rest pose, the wrist is solved by IK from the planner's
insert-end posture, and hand-rack and part-rack clearance are measured with the open and the closed fingers.
Pad-to-surface distance is measured in the bench at each digit's contact closure.

Usage: python -B tools/insert_study/tail_pinch_check.py OUT.json [--seeds N] [--sections N]
  OUT.json must not exist. Needs TRIM_ROOT, TRIM_MODELS, MUJOCO_GL=egl."""
import argparse, json, sys
from pathlib import Path
import numpy as np, mujoco as mj
from trimstack.insert_bench import DOCK_BASE, hold_truth, CANDIDATE_LIB
from trimstack.engine import scene_for, model
from trimstack.job import ROOT
from trimstack.insert_plan import InsertPlanner
from trimstack.motion import Unreachable
from trimstack.grasp_pinch import SEEDS, tail_bank, tail3_bank, tail_bench, tail_sections, pad_surface_mm
from trimstack.grasp_bench import NAMES

RM_REST = Path(__file__).resolve().parents[2] / 'validation' / 'insert_tail_study' / 'release_map_rest_poses.json'
REF = 'part1-83-66784-c80'


def rest_pose(x_mm=-90.0):
    rm = json.loads(RM_REST.read_text())
    case = next(c for c in rm['cases'] if c['tilt'] == 'roll90' and abs(c['trailing_end_x_mm'] - x_mm) < 1e-6)
    run = next(r for r in case['runs'] if r.get('seed') is None)
    return np.asarray(run['final_pose_m_wxyz'], float)


def slot_centre(name='D01'):
    scene = json.loads((ROOT / 'scene.json').read_text())
    s = next(x for x in scene['racks'][1]['slots'] if x['id'] == name)
    return np.asarray(s['pos'], float)


def planner_setup():
    """Insert planner for D01 with the posture at the insertion end (the seed for the arm IK), as in tail_regrasp."""
    cand = next(c for c in json.loads(CANDIDATE_LIB.read_text())['candidates'] if c['id'] == REF)
    q_hold, T_truth = hold_truth(model(scene_for('S15', 'standard', True, ROOT)))
    P = InsertPlanner(ROOT, 'D01', DOCK_BASE, torso_align=np.array([-0.2, 0., 0.]),
                      torso_end=np.array([0.85, 0.30, 0.40]), z_c=1.17)
    segs = P.plan(q_hold, T_truth, cand, push=None, squeeze=0.3, raise_order='pitch', stop_insert=True, place=True,
                  open_order='thumb_last', lean_wall=False, release_mode='open')
    ins = next(s for s in segs if s[0] == 'insert')
    q0 = np.asarray(q_hold, float).copy()
    q0[7:50][P.arm.order] = np.asarray(ins[2][-1], float)
    q0[:7] = P.base
    return P, q0


def binding(P, q):
    """Closest hand geom to rack geom at posture q (name pair) when it is within 5 mm."""
    P.arm.d.qpos[:] = q
    mj.mj_kinematics(P.m, P.arm.d)
    best = (1e9, None)
    for g in P.hand_geoms:
        for r in P.rack_geoms:
            dd = mj.mj_geomDistance(P.m, P.arm.d, g, r, 0.05, np.zeros(6))
            if dd < best[0]:
                best = (dd, (g, r))
    g, r = best[1]
    return '%s (%s) vs %s (%s)' % (P.m.geom(g).name or g, P.m.body(P.m.geom_bodyid[g]).name,
                                   P.m.geom(r).name or r, P.m.body(P.m.geom_bodyid[r]).name)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('out', type=Path)
    ap.add_argument('--seeds', type=int, default=4)
    ap.add_argument('--sections', type=int, default=4)
    ap.add_argument('--family', choices=['pair', 'tri'], default='pair', help='pair: two-pad search (default, unchanged); tri: thumb + index + middle family')
    a = ap.parse_args()
    if a.out.exists():
        sys.exit('choose a new output file')
    centre = slot_centre('D01')
    rest = rest_pose(-90.0)
    b = tail_bench(ROOT, 'part1', rest, centre)
    z_low = float((b.verts @ b.T[:3, :3].T + b.T[:3, 3])[:, 2].min() + centre[2])
    secs = tail_sections(b)
    rec = dict(scope='tail pinch search at the -90 mm physics rest pose (part1, D01, roll 90, nominal seed); '
                     'kinematic, bench (no fixture) search, planner IK and clearance',
               rest_world_m_wxyz=[round(float(x), 6) for x in rest], slot_centre_m=centre.tolist(),
               rest_lowest_world_m=round(z_low, 5), tail_sections_found=len(secs),
               section_x_cad_mm=sorted({round(m['x_cad_mm'], 1) for _, m in secs}, reverse=True),
               seeds=list(SEEDS[:a.seeds]), sections_searched=a.sections)
    if a.family == 'tri':
        rec['family'] = 'tri'          # recorded only for the new family, so the default output is unchanged
    print(json.dumps({k: rec[k] for k in ('rest_lowest_world_m', 'tail_sections_found', 'section_x_cad_mm')}), flush=True)
    if a.family == 'tri':
        bank, rejects, evals = tail3_bank(b, seeds=SEEDS[:a.seeds], max_sections=a.sections, sections=secs)
    else:
        bank, rejects, evals = tail_bank(b, seeds=SEEDS[:a.seeds], max_sections=a.sections, sections=secs)
    rec.update(evals=evals, rejects=dict(rejects), bank_size=len(bank))
    print('bank', len(bank), dict(rejects), flush=True)

    P, q0 = planner_setup()
    o_w = rest[:3].copy()          # the rest pose is already in the world frame
    R_w = np.empty(9)
    mj.mju_quat2Mat(R_w, rest[3:7])
    R_w = R_w.reshape(3, 3)

    rows = []
    for c in bank:
        row = dict(id=c['id'], section=c['section'], quality=round(c['quality'], 3),
                   approach_clear=c['approach_clear'], T_wrist_part=c['T_wrist_part'],
                   open=c['open'], close=c['close'],
                   contacts_cad_x_mm=[round(1e3 * k['point_part_m'][0], 1) for k in c['contacts']],
                   contact_digits=[k['digit'] for k in c['contacts']])
        try:
            row['pad_surface_mm'] = pad_surface_mm(b, c)
        except Exception as exc:          # recorded, not hidden
            row['pad_surface_mm'] = 'error: %s' % str(exc)[:80]
        P.set_in_hand(np.asarray(c['T_wrist_part'], float))
        qo = q0.copy()
        qo[-7:] = P.arm.fingers_q(c['open'])
        try:
            qo = P._solve_near(qo, *P._wrist_for_part(R_w, o_w))
        except Unreachable as exc:
            row.update(ik_ok=False, why=str(exc)[:100])
            rows.append(row)
            continue
        qc = qo.copy()
        qc[-7:] = P.arm.fingers_q(c['close'])
        hand_open = 1e3 * float(P._hand_rack(qo))
        hand_closed = 1e3 * float(P._hand_rack(qc))
        part_open = float(P.part_rack_detail(qo, (o_w, R_w))['dist_mm'])
        part_closed = float(P.part_rack_detail(qc, (o_w, R_w))['dist_mm'])
        row.update(ik_ok=True, hand_rack_open_mm=round(hand_open, 2), hand_rack_closed_mm=round(hand_closed, 2),
                   part_rack_open_mm=round(part_open, 2), part_rack_closed_mm=round(part_closed, 2),
                   binding_open=binding(P, qo) if hand_open < 5.0 else None,
                   binding_closed=binding(P, qc) if hand_closed < 5.0 else None,
                   clears_5mm=bool(hand_open >= 5.0 and hand_closed >= 5.0))
        rows.append(row)
        print(json.dumps({k: row.get(k) for k in ('id', 'ik_ok', 'hand_rack_open_mm', 'hand_rack_closed_mm',
                                                   'part_rack_closed_mm')}), flush=True)
    rec['candidates'] = rows
    a.out.parent.mkdir(parents=True, exist_ok=True)
    with open(a.out, 'x') as fh:
        json.dump(rec, fh, indent=1)
    print('wrote', a.out, flush=True)


if __name__ == '__main__':
    main()
