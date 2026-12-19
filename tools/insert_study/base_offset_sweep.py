"""Robot base offset sweep for the insert path (KINEMATIC ONLY, no simulation).

Shifts the robot base relative to the destination rack: lateral ey (m, base y offset from DOCK_BASE) and yaw (deg about
the base z axis), and at each pose plans the insert to the grasp's release depth (roll 0 and -6): records whether the insert
path is IK-reachable and the whole plan completes, and the minimum hand-to-rack clearance along the insert path.

convention: 'truth' uses the recorded c80 hold (insert_bench.hold_truth; valid for c80 only); 'nominal' uses
inv(T_part_hand) of the library entry (the feasibility-filter convention).
Usage: base_offset_sweep.py OUT.json --grasp ID --convention truth|nominal --setback MM
"""
import argparse, json, sys
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation as Rot
sys.path.insert(0, str(Path(__file__).resolve().parent))
from c80_depth_sweep import clearances
from trimstack.insert_bench import hold_truth, model, scene_for, CANDIDATE_LIB, DOCK_BASE, ROOT
from trimstack.insert_plan import InsertPlanner, N_INSERT, SETBACK_M
from trimstack.motion import Unreachable

PLANNED_MM = round(SETBACK_M * 1e3, 2)
EYS = [round(-0.20 + 0.025 * k, 3) for k in range(13)]          # -0.20 .. +0.10
YAWS = [-5.0, 0.0, 5.0]
ROLLS = [0.0, -6.0]


def base_pose(ey, yaw_deg):
    b = np.array(DOCK_BASE, float)
    p = b[:3] + np.array([0., ey, 0.])
    q_xyzw = Rot.from_euler('z', yaw_deg, degrees=True) * Rot.from_quat([b[4], b[5], b[6], b[3]])
    x, y, z, w = q_xyzw.as_quat()
    return np.array([p[0], p[1], p[2], w, x, y, z])


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument('out', type=Path)
    ap.add_argument('--grasp', required=True)
    ap.add_argument('--convention', choices=['truth', 'nominal'], required=True)
    ap.add_argument('--setback', type=float, required=True, help='release depth, trailing-end x (mm)')
    a = ap.parse_args(argv)
    if a.out.exists():
        sys.exit('choose a new output file')
    cand = next(c for c in json.loads(CANDIDATE_LIB.read_text())['candidates'] if c['id'] == a.grasp)
    pl = InsertPlanner(ROOT, 'D01', DOCK_BASE, torso_align=np.array([-0.2, 0., 0.]),
                       torso_end=np.array([0.85, 0.30, 0.40]), z_c=1.1232)
    q_hold, T_truth = hold_truth(model(scene_for('S15', 'standard', True, ROOT)))
    T_wp = T_truth if a.convention == 'truth' else np.linalg.inv(np.asarray(cand['T_part_hand'], float))
    delta_m = (a.setback - PLANNED_MM) * 1e-3
    rows = []
    for ey in EYS:
        for yaw in YAWS:
            pl.base = base_pose(ey, yaw)
            for roll in ROLLS:
                rec = dict(ey_m=ey, yaw_deg=yaw, roll_deg=roll)
                calls = []
                orig = pl._ik_track
                def spy(q, poses, torso=None, _o=orig):
                    r = _o(q, poses, torso)
                    calls.append(r)
                    return r
                pl._ik_track = spy
                try:
                    pl.plan(q_hold, T_wp, cand, stop_insert=True, place=False, insert_depth_m=delta_m, stop_m=-1.0,
                            part_roll_deg=roll)
                    rec['plan_ok'] = True
                    rec['failure'] = None
                except Unreachable as exc:
                    rec['plan_ok'] = False
                    rec['failure'] = pl.report.get('failure') or str(exc)
                except Exception as exc:
                    rec['plan_ok'] = False
                    rec['failure'] = 'error: %s: %s' % (type(exc).__name__, str(exc)[:120])
                finally:
                    pl._ik_track = orig
                ins = [c for c in calls if len(c) == N_INSERT]
                rec['insert_ik_ok'] = len(ins) == 1
                if len(ins) == 1:
                    cl = clearances(pl, [np.asarray(q) for q in ins[0]])
                    rec['hand_rack_min_mm'] = cl['hand_rack']['min_mm']
                    rec['hand_rack_body'] = cl['hand_rack']['link_body']
                    rows.append(rec)
                    print(json.dumps({k: rec[k] for k in ('ey_m', 'yaw_deg', 'roll_deg', 'insert_ik_ok', 'plan_ok', 'hand_rack_min_mm')}), flush=True)
                    continue
                rows.append(rec)
                print(json.dumps({k: rec.get(k) for k in ('ey_m', 'yaw_deg', 'roll_deg', 'insert_ik_ok', 'plan_ok', 'failure')})[:260], flush=True)
    a.out.write_text(json.dumps(dict(scope='robot base offset sweep, kinematic only (no simulation); ey = base y offset from '
                                            'DOCK_BASE (m), yaw about base z (deg)', grasp=a.grasp, convention=a.convention,
                                     setback_mm=a.setback, rows=rows), indent=1))
    print('wrote', a.out)


if __name__ == '__main__':
    main()
