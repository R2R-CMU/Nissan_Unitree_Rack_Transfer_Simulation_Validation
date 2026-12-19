"""c80 insert depth sweep (KINEMATIC ONLY, no simulation).

For each trailing-end target setback (world x of the part's trailing end, mm; the planned end is SETBACK_M = +6 mm,
larger = deeper) and each part roll about the slot axis, plan the insert with the planner (stop disabled, release off)
and report: IK success (or the failing stage), and along the insert path the minimum hand-to-rack, part-to-rack and
robot-link-to-rack clearances with the binding rack body and robot link.

Usage: python -B tools/insert_study/c80_depth_sweep.py OUT.json [--rolls 0 -6] [--setbacks ...]
OUT must be a new file.
"""
import argparse, json, sys
from pathlib import Path
import numpy as np, mujoco as mj
from trimstack.insert_bench import hold_truth, model, scene_for, CANDIDATE_LIB, DOCK_BASE, ROOT
from trimstack.insert_plan import InsertPlanner, PART_QUERY_M, SETBACK_M, N_INSERT
from trimstack.motion import Unreachable

FIRST_SETBACK_MM = -105.9      # observed stop of the only c80 insert run so far (mi_dy0)
STEP_MM = 10.0


def setbacks():
    out = []
    s = FIRST_SETBACK_MM
    while s <= SETBACK_M * 1e3 + 1e-6:
        out.append(round(s, 2))
        s += STEP_MM
    if out[-1] != round(SETBACK_M * 1e3, 2):
        out.append(round(SETBACK_M * 1e3, 2))
    return out


def body_name(m, gid):
    if gid is None or gid < 0:
        return None
    return m.body(m.geom_bodyid[gid]).name


def min_pair(m, d, a, b):
    best = (PART_QUERY_M, -1, -1)   # -1: nothing closer than PART_QUERY_M
    for g in a:
        for r in b:
            dist = mj.mj_geomDistance(m, d, int(g), int(r), PART_QUERY_M, np.zeros(6))
            if dist < best[0]:
                best = (float(dist), int(g), int(r))
    return best


def clearances(pl, qs):
    m, d = pl.m, pl.arm.d
    best = dict(hand_rack=(np.inf, None, None, None), part_rack=(np.inf, None, None), robot_rack=(np.inf, None, None, None))
    first_below = None
    for i, q in enumerate(qs):
        pose = pl._part_pose(q)
        d.qpos[:] = q
        mj.mj_kinematics(m, d)
        hr = min_pair(m, d, pl.hand_geoms, pl.rack_geoms)
        pr = pl._pieces_dist(d, pl.rack_geoms, PART_QUERY_M, (pose[:3, 3], pose[:3, :3]))
        rr = min_pair(m, d, pl.robot_geoms, pl.rack_geoms)
        vals = dict(hand_rack=hr[0], part_rack=pr[0], robot_rack=rr[0])
        for k in best:
            if vals[k] < best[k][0]:
                if k == 'part_rack':
                    best[k] = (vals[k], int(pr[3]) if pr[3] >= 0 else None, i)
                else:
                    best[k] = (vals[k], hr[1] if k == 'hand_rack' else rr[1], hr[2] if k == 'hand_rack' else rr[2], i)
        if first_below is None and min(vals.values()) < 0.005:
            first_below = i
    out = {}
    for k in ('hand_rack', 'part_rack', 'robot_rack'):
        v = best[k]
        if k == 'part_rack':
            out[k] = dict(min_mm=round(1e3 * float(v[0]), 2), rack_body=body_name(m, v[1]) if v[1] is not None else None, row=v[2])
        else:
            out[k] = dict(min_mm=round(1e3 * float(v[0]), 2),
                          link_body=body_name(m, v[1]) if v[1] is not None else None,
                          rack_body=body_name(m, v[2]) if v[2] is not None else None, row=v[3])
    out['first_row_under_5mm'] = first_below
    out['rows'] = len(qs)
    return out


def main(argv=None):
    ap = argparse.ArgumentParser(description='Kinematic c80 insert depth sweep (no simulation).')
    ap.add_argument('out', type=Path)
    ap.add_argument('--rolls', type=float, nargs='+', default=[0.0, -6.0])
    ap.add_argument('--setbacks', type=float, nargs='+', default=None)
    a = ap.parse_args(argv)
    if a.out.exists():
        sys.exit('choose a new output file')
    sb = a.setbacks if a.setbacks else setbacks()
    cand = next(c for c in json.loads(CANDIDATE_LIB.read_text())['candidates'] if c['id'] == 'part1-83-66784-c80')
    pl = InsertPlanner(ROOT, 'D01', DOCK_BASE, torso_align=np.array([-0.2, 0., 0.]),
                       torso_end=np.array([0.85, 0.30, 0.40]), z_c=1.1232)
    q_hold, T_truth = hold_truth(model(scene_for('S15', 'standard', True, ROOT)))
    planned = round(SETBACK_M * 1e3, 2)
    rows = []
    for roll in a.rolls:
        for s in sb:
            delta_m = (s - planned) * 1e-3
            rec = dict(roll_deg=roll, setback_mm=s, depth_delta_mm=round(s - planned, 2))
            calls = []
            orig = pl._ik_track
            def spy(q, poses, torso=None, _orig=orig):
                out = _orig(q, poses, torso)
                calls.append(out)
                return out
            pl._ik_track = spy
            try:
                pl.plan(q_hold, T_truth, cand, stop_insert=True, place=False, insert_depth_m=delta_m,
                        stop_m=-1.0, part_roll_deg=roll)
                rec['plan_ok'] = True
            except Unreachable as exc:
                rec['plan_ok'] = False
                rec['failure'] = pl.report.get('failure') or str(exc)
            finally:
                pl._ik_track = orig
            ins = [c for c in calls if len(c) == N_INSERT]
            rec['ik_insert_ok'] = len(ins) == 1
            if len(ins) == 1:
                rec.update(clearances(pl, [np.asarray(q) for q in ins[0]]))
            else:
                rec['note'] = 'insert posture not produced (%d candidates)' % len(ins)
            rows.append(rec)
            print(json.dumps({k: rec[k] for k in rec if k in ('roll_deg', 'setback_mm', 'ik_insert_ok', 'plan_ok', 'failure', 'hand_rack', 'part_rack', 'robot_rack', 'first_row_under_5mm')}), flush=True)
    a.out.write_text(json.dumps(dict(scope='c80 insert depth sweep, kinematic only (no simulation); setback = trailing-end x (mm, '
                                            'larger = deeper; planned end +6 mm; observed stop -105.9 mm)',
                                     planned_setback_mm=planned, rows=rows), indent=1))
    print('wrote', a.out)


if __name__ == '__main__':
    main()
