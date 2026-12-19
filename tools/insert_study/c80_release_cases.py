"""Free-settle cases at the planned c80 release pose (KINEMATIC: planner pose, no simulation).

For a trailing-end setback and part roll about the slot axis, plan the insert (stop disabled) and take the
part pose at the last insert posture (the pose the part is released from). Writes a --cases-json for free_settle.py:
pos_bench_m = world origin minus the slot centre (pinch JSON), quat_wxyz from the part rotation.
Usage: c80_release_cases.py OUT_CASES.json --pinch PINCH.json --setbacks -55.9 --rolls 0 -6
"""
import argparse, json, sys
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation as Rot
from trimstack.insert_bench import hold_truth, model, scene_for, CANDIDATE_LIB, DOCK_BASE, ROOT
from trimstack.insert_plan import InsertPlanner, N_INSERT, SETBACK_M
from trimstack.motion import Unreachable


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument('out', type=Path)
    ap.add_argument('--pinch', type=Path, required=True, help='JSON with slot_centre_m (bench frame origin)')
    ap.add_argument('--setbacks', type=float, nargs='+', required=True)
    ap.add_argument('--rolls', type=float, nargs='+', default=[0.0, -6.0])
    ap.add_argument('--grasp', default='part1-83-66784-c80', help='library grasp id; in-hand = inv(T_part_hand) (filter convention)')
    ap.add_argument('--open-frac', type=float, default=1.0, help='insert-mode release: fraction of the grip-to-open travel')
    ap.add_argument('--retract-reverse', action='store_true', help='reversed insert-track retract')
    ap.add_argument('--hold', choices=['nominal', 'truth'], default='nominal', help='in-hand: library nominal or the recorded hold')
    a = ap.parse_args(argv)
    if a.out.exists():
        sys.exit('choose a new output file')
    centre = np.asarray(json.loads(a.pinch.read_text())['slot_centre_m'], float)
    cand = next(c for c in json.loads(CANDIDATE_LIB.read_text())['candidates'] if c['id'] == a.grasp)
    pl = InsertPlanner(ROOT, 'D01', DOCK_BASE, torso_align=np.array([-0.2, 0., 0.]),
                       torso_end=np.array([0.85, 0.30, 0.40]), z_c=1.1232)
    q_hold, T_truth = hold_truth(model(scene_for('S15', 'standard', True, ROOT)))
    T_wp = np.linalg.inv(np.asarray(cand['T_part_hand'], float)) if a.hold == 'nominal' else T_truth
    planned = round(SETBACK_M * 1e3, 2)
    cases = []
    for roll in a.rolls:
        for s in a.setbacks:
            calls = []
            orig = pl._ik_track
            def spy(q, poses, torso=None, _orig=orig):
                out = _orig(q, poses, torso)
                calls.append(out)
                return out
            pl._ik_track = spy
            try:
                pl.plan(q_hold, T_wp, cand, stop_insert=True, place=False, insert_depth_m=(s - planned) * 1e-3,
                        stop_m=-1.0, part_roll_deg=roll, open_frac=a.open_frac, retract_reverse=a.retract_reverse)
            except Unreachable:
                print('plan fails (release/other): roll %g setback %g: %s' % (roll, s, pl.report.get('failure')))
            finally:
                pl._ik_track = orig
            ins = [c for c in calls if len(c) == N_INSERT]
            if len(ins) != 1:
                print('no insert posture: roll %g setback %g' % (roll, s))
                continue
            T = pl._part_pose(np.asarray(ins[0][-1], float))
            pos = T[:3, 3] - centre
            x, y, z, w = Rot.from_matrix(T[:3, :3]).as_quat()
            cases.append(dict(name='%s_s%+.1f_roll%+g' % (a.grasp, s, roll), pos_bench_m=[round(float(v), 6) for v in pos],
                              quat_wxyz=[round(float(w), 6), round(float(x), 6), round(float(y), 6), round(float(z), 6)],
                              setback_mm=s, roll_deg=roll))
    a.out.write_text(json.dumps(cases, indent=1))
    print('wrote', a.out, len(cases), 'cases')


if __name__ == '__main__':
    main()
