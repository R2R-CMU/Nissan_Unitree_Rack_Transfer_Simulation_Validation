"""Insertion-feasibility filter over the part1 grasp library (KINEMATIC ONLY, no simulation).

For every library grasp and each depth (trailing-end setback, mm; planned end +6.0; deeper = larger) and part roll about
the slot axis, plan the insert with the planner (stop disabled) and record: insert-path IK (insert posture produced),
whether the whole plan succeeds, the failing stage, the hand-to-rack, part-to-rack and robot-to-rack minima with the
binding link and rack body, and whether the release (fingers open) is collision-free.

Assumptions (development): T_wrist_part = inv(T_part_hand) of the library entry (the convention of grasp_pinch.py, checked
against the c80 hold translation); the arm seed q_hold is the recorded c80 source-pick posture for every grasp (the
planner's raise and align stages re-solve IK from it).

Usage: insert_feasibility_filter.py OUT.json [--depths 6.0 -25.9] [--rolls 0 -6]
Output: one row per (grasp, depth, roll); a summary table sorted by the deepest feasible release (filter function:
rank_grasps). No grasp IDs are hard-coded.
"""
import argparse, json, sys
from pathlib import Path
import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parent))
from c80_depth_sweep import clearances
from trimstack.insert_bench import hold_truth, model, scene_for, CANDIDATE_LIB, DOCK_BASE, ROOT
from trimstack.insert_plan import InsertPlanner, N_INSERT, SETBACK_M
from trimstack.motion import Unreachable

PLANNED_MM = round(SETBACK_M * 1e3, 2)


def run_one(pl, cand, q_hold, delta_m, roll):
    rec = {}
    calls = []
    orig = pl._ik_track
    def spy(q, poses, torso=None, _orig=orig):
        out = _orig(q, poses, torso)
        calls.append(out)
        return out
    pl._ik_track = spy
    T_wp = np.linalg.inv(np.asarray(cand['T_part_hand'], float))
    try:
        pl.plan(q_hold, T_wp, cand, stop_insert=True, place=False, insert_depth_m=delta_m, stop_m=-1.0, part_roll_deg=roll)
        rec['plan_ok'] = True
        rec['failure'] = None
    except Unreachable as exc:
        rec['plan_ok'] = False
        rec['failure'] = pl.report.get('failure') or str(exc)
    except Exception as exc:       # a grasp whose seed or hand model breaks the planner is recorded, not hidden
        rec['plan_ok'] = False
        rec['failure'] = 'error: %s: %s' % (type(exc).__name__, str(exc)[:160])
    finally:
        pl._ik_track = orig
    ins = [c for c in calls if len(c) == N_INSERT]
    rec['insert_ik_ok'] = len(ins) == 1
    # release reached and collision-free: the plan completed, or it failed only after the release stage
    stage = (rec['failure'] or '').split(':')[0]
    rec['release_collision_free'] = rec['failure'] is None or stage in ('retract', 'walk posture')
    rec['release_reached'] = rec['failure'] is None or stage in ('retract', 'walk posture', 'release')
    if len(ins) == 1:
        cl = clearances(pl, [np.asarray(q) for q in ins[0]])
        rec['hand_rack'] = cl['hand_rack']
        rec['part_rack'] = cl['part_rack']
        rec['robot_rack'] = cl['robot_rack']
        rec['first_row_under_5mm'] = cl['first_row_under_5mm']
    return rec


def rank_grasps(rows, depths_mm):
    """Sort grasps by the deepest depth with a collision-free release (planned end first). rows: list of dicts with
    keys grasp, setback_mm, roll_deg, release_collision_free (release stage reached and clear). Returns list of (grasp, [per-depth release flag])."""
    by = {}
    for r in rows:
        by.setdefault(r['grasp'], {}).setdefault(r['setback_mm'], {})[r['roll_deg']] = bool(r['release_collision_free'])
    order = sorted(depths_mm, reverse=True)           # deepest first
    ranked = []
    for g, dd in by.items():
        key = []
        for s in order:
            key.append(any(dd.get(s, {}).values()))
        ranked.append((g, key, dd))
    ranked.sort(key=lambda t: tuple(not x for x in t[1]))
    return ranked


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument('out', type=Path)
    ap.add_argument('--depths', type=float, nargs='+', default=[PLANNED_MM, -25.9])
    ap.add_argument('--rolls', type=float, nargs='+', default=[0.0, -6.0])
    a = ap.parse_args(argv)
    if a.out.exists():
        sys.exit('choose a new output file')
    lib = json.loads(CANDIDATE_LIB.read_text())['candidates']
    pl = InsertPlanner(ROOT, 'D01', DOCK_BASE, torso_align=np.array([-0.2, 0., 0.]),
                       torso_end=np.array([0.85, 0.30, 0.40]), z_c=1.1232)
    q_hold, _ = hold_truth(model(scene_for('S15', 'standard', True, ROOT)))
    rows = []
    for cand in lib:
        for s in a.depths:
            for roll in a.rolls:
                rec = dict(grasp=cand['id'], setback_mm=round(float(s), 2), roll_deg=roll,
                           depth_delta_mm=round(float(s) - PLANNED_MM, 2))
                rec.update(run_one(pl, cand, q_hold, (float(s) - PLANNED_MM) * 1e-3, roll))
                rows.append(rec)
                print(json.dumps(dict(grasp=rec['grasp'], s=rec['setback_mm'], roll=roll, plan_ok=rec['plan_ok'],
                                      ik=rec['insert_ik_ok'], fail=(rec['failure'] or '')[:80])), flush=True)
    ranked = rank_grasps(rows, a.depths)
    summary = [dict(grasp=g, release_free_by_depth=dict(zip([str(d) for d in sorted(a.depths, reverse=True)], key)))
               for g, key, _ in ranked]
    a.out.write_text(json.dumps(dict(scope='insertion-feasibility filter, kinematic only (no simulation); setback = trailing-end x mm, '
                                            'planned end +6.0; deeper = larger; release = fingers open at the final posture',
                                     assumptions=['T_wrist_part = inv(T_part_hand)', 'arm seed = recorded c80 source-pick posture'],
                                     summary=summary, rows=rows), indent=1))
    print('wrote', a.out)


if __name__ == '__main__':
    main()
