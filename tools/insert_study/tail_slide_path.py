"""Tail slide path, kinematic check (no physics), part1 at D01: from the -90 mm tail-down rest to the -20 mm trailing end.

Held by a tail pinch candidate from tail_pinch_check.py (its rows carry T_wrist_part, open, close). The part keeps the
rest orientation (roll 90, no pivot). Each step moves the trailing end toward -20 mm along world +x and, where the part
would touch the rack, raises the origin by the smallest vertical lift (0.5 mm steps) that gives part-rack clearance
>= the contact tolerance. That lift is reported; the path is a kinematic envelope, not a dynamics solution.

Per step: arm IK from the previous posture (joint jump <= 0.28 rad), part-rack clearance (planner geometry), hand-rack
clearance with the grasp closed and with the fingers open (both >= 5 mm; distances are capped at 50 mm in the planner),
and the binding pair when a hand clearance is below 5 mm. The path stops at the first failing step.

Sampling: 81 samples (about 1 mm of trailing-end travel each). Between samples the path is NOT checked; the
result is a sampled envelope, not a continuous-path certificate.
Usage: python -B tools/insert_study/tail_slide_path.py PINCH.json OUT.json [--candidate ID] [--steps N]
  OUT.json must not exist. Needs TRIM_ROOT, TRIM_MODELS, MUJOCO_GL=egl."""
import argparse, json, sys
from pathlib import Path
import mujoco as mj
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import tail_pinch_check as TP
from trimstack.motion import Unreachable
from trimstack.insert_plan import PART_QUERY_M
from trimstack.grasp_pinch import NAMES

PART_TOL_MM = -0.05   # part-rack gate: the physics rest sits in contact at -0.01 mm; anything below -0.05 mm is penetration
HAND_MIN_MM = 5.0
JUMP_MAX = 0.28
LIFT_STEP_M = 0.0005
LIFT_MAX_M = 0.15
X_END_MM = -20.0


def part_rack_mm(P, p, R):
    return 1e3 * float(P._pieces_dist(P.arm.d, P.rack_geoms, PART_QUERY_M, (p, R))[0])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('pinch', type=Path)
    ap.add_argument('out', type=Path)
    ap.add_argument('--candidate', default=None)
    ap.add_argument('--steps', type=int, default=81)
    a = ap.parse_args()
    if a.out.exists():
        sys.exit('choose a new output file')
    pinch = json.loads(a.pinch.read_text())
    rows = [r for r in pinch['candidates'] if r.get('ik_ok') and 'T_wrist_part' in r]
    if a.candidate:
        rows = [r for r in rows if r['id'] == a.candidate]
    if not rows:
        sys.exit('no candidate with IK at the rest pose')

    P, q0 = TP.planner_setup()
    verts = np.asarray(P.hull_V, float)
    rest = TP.rest_pose(-90.0)
    p0 = rest[:3].copy()                      # world frame
    R0 = np.empty(9)
    mj.mju_quat2Mat(R0, rest[3:7])
    R0 = R0.reshape(3, 3)
    X0 = 1e3 * float((verts @ R0.T + p0)[:, 0].min())
    dx = (X_END_MM - X0) * 1e-3
    print(json.dumps(dict(trailing_end_rest_mm=round(X0, 2), dx_mm=round(1e3 * dx, 2))), flush=True)

    out = []
    for row in rows:
        P.set_in_hand(np.asarray(row['T_wrist_part'], float))
        close = P.arm.fingers_q(row['close'])
        opened = P.arm.fingers_q(row['open'])
        q = q0.copy()
        rec = dict(id=row['id'], steps=[], stopped_at=None)
        for k, t in enumerate(np.linspace(0.0, 1.0, a.steps)):
            # smallest lift with part-rack >= tolerance (the rest contact at t = 0 needs none)
            lift = 0.0
            while part_rack_mm(P, p0 + np.array([t * dx, 0.0, lift]), R0) < PART_TOL_MM:
                lift += LIFT_STEP_M
                if lift > LIFT_MAX_M:
                    break
            p = p0 + np.array([t * dx, 0.0, lift])
            step = dict(t=round(float(t), 3), trailing_end_mm=round(1e3 * float((verts @ R0.T + p)[:, 0].min()), 2),
                        lift_mm=round(1e3 * lift, 2))
            if lift > LIFT_MAX_M:
                step.update(ok=False, fails=['part-rack: no lift up to %.0f mm' % (1e3 * LIFT_MAX_M)])
                rec['steps'].append(step); rec['stopped_at'] = k; break
            try:
                qs = q.copy(); qs[-7:] = close
                q_new = P._solve_near(qs, *P._wrist_for_part(R0, p))
            except Unreachable as exc:
                step.update(ok=False, fails=['wrist IK: %s' % str(exc)[:80]])
                rec['steps'].append(step); rec['stopped_at'] = k; break
            jump = float(np.abs(q_new[36:43] - q[36:43]).max())
            q = q_new
            qc = q.copy(); qc[-7:] = close
            qo = q.copy(); qo[-7:] = opened
            part = part_rack_mm(P, p, R0)
            hc = 1e3 * float(P._hand_rack(qc))
            ho = 1e3 * float(P._hand_rack(qo))
            step.update(part_rack_mm=round(part, 2), hand_rack_closed_mm=round(hc, 2), hand_rack_open_mm=round(ho, 2),
                        jump_rad=round(jump, 3))
            if hc < HAND_MIN_MM:
                step['binding_closed'] = TP.binding(P, qc)
            if ho < HAND_MIN_MM:
                step['binding_open'] = TP.binding(P, qo)
            fails = []
            # step 0 is the first solve from the insertion-end seed (not a path step): its jump is reported, not gated
            if k > 0 and jump > JUMP_MAX:
                fails.append('joint jump')
            if hc < HAND_MIN_MM:
                fails.append('hand-rack closed')
            if ho < HAND_MIN_MM:
                fails.append('hand-rack open')
            step.update(ok=not fails, fails=fails)
            rec['steps'].append(step)
            print(row['id'], json.dumps(step), flush=True)
            if fails:
                rec['stopped_at'] = k
                break
        rec['path_complete'] = rec['stopped_at'] is None
        ok = [s for s in rec['steps'] if 'part_rack_mm' in s]
        if ok:
            rec['min_part_rack_mm'] = min(s['part_rack_mm'] for s in ok)
            rec['min_hand_rack_closed_mm'] = min(s['hand_rack_closed_mm'] for s in ok)
            rec['min_hand_rack_open_mm'] = min(s['hand_rack_open_mm'] for s in ok)
            rec['max_lift_mm'] = max(s['lift_mm'] for s in rec['steps'])
        rec['reached_trailing_end_mm'] = rec['steps'][-1]['trailing_end_mm'] if rec['steps'] else None
        out.append(rec)
        print(row['id'], 'complete' if rec['path_complete'] else 'stopped at step %s' % rec['stopped_at'], flush=True)

    doc = dict(scope='tail slide path, part1 at D01, fixed rest orientation (roll 90), lift only where needed; '
                     'kinematic envelope, planner IK and clearance, no physics',
               gates=dict(part_rack_mm_min=PART_TOL_MM, hand_rack_mm_min=HAND_MIN_MM, joint_jump_rad_max=JUMP_MAX,
                          lift_step_mm=LIFT_STEP_M * 1e3, lift_max_mm=LIFT_MAX_M * 1e3),
               trailing_end_rest_mm=round(X0, 2), trailing_end_target_mm=X_END_MM, candidates=out)
    a.out.parent.mkdir(parents=True, exist_ok=True)
    with open(a.out, 'x') as fh:
        json.dump(doc, fh, indent=1)
    print('wrote', a.out, flush=True)


if __name__ == '__main__':
    main()
