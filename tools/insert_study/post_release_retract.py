"""Post-release retract check (KINEMATIC ONLY): open, back out along the slot axis by walk_back_m, then the walk drop.

For each grasp (nominal in-hand inv(T_part_hand) for library grasps; c80 also with the recorded hold) at the release depth
and roll, compares walk_back_m = None (current planner) with a set of back-out distances. Records plan_ok and the failing stage.
Usage: post_release_retract.py OUT.json
"""
import json, sys
from pathlib import Path
import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parent))
from trimstack.insert_bench import hold_truth, model, scene_for, CANDIDATE_LIB, DOCK_BASE, ROOT
from trimstack.insert_plan import InsertPlanner, SETBACK_M
from trimstack.motion import Unreachable

PLANNED_MM = round(SETBACK_M * 1e3, 2)
GRASPS = [  # (id, convention, setback_mm)
    ('part1-83-28098-c80', 'nominal', 6.0), ('part1-123-137929-c80', 'nominal', 6.0),
    ('part1-123-137929-c42', 'nominal', 6.0), ('part1-83-28098-c42', 'nominal', 6.0),
    ('part1-37-8290-c80', 'nominal', 6.0), ('part1-37-8290-c42', 'nominal', 6.0),
    ('part1-123-100632-c42', 'nominal', 6.0), ('part1-37-8290-c120', 'nominal', 6.0),
    ('part1-83-66784-c80', 'truth', -55.9),
]
BACKS = [None, 0.10, 0.15, 0.20]
ROLLS = [0.0, -6.0]


def main(argv=None):
    out = Path(argv[0] if argv else sys.argv[1])
    if out.exists():
        sys.exit('choose a new output file')
    lib = {c['id']: c for c in json.loads(CANDIDATE_LIB.read_text())['candidates']}
    pl = InsertPlanner(ROOT, 'D01', DOCK_BASE, torso_align=np.array([-0.2, 0., 0.]),
                       torso_end=np.array([0.85, 0.30, 0.40]), z_c=1.1232)
    q_hold, T_truth = hold_truth(model(scene_for('S15', 'standard', True, ROOT)))
    rows = []
    for gid, conv, sb in GRASPS:
        cand = lib[gid]
        T_wp = T_truth if conv == 'truth' else np.linalg.inv(np.asarray(cand['T_part_hand'], float))
        for back in BACKS:
            for roll in ROLLS:
                rec = dict(grasp=gid, convention=conv, setback_mm=sb, walk_back_m=back, roll_deg=roll)
                try:
                    pl.plan(q_hold, T_wp, cand, stop_insert=True, place=False, insert_depth_m=(sb - PLANNED_MM) * 1e-3,
                            stop_m=-1.0, part_roll_deg=roll, walk_back_m=back)
                    rec['plan_ok'] = True
                    rec['failure'] = None
                except Unreachable:
                    rec['plan_ok'] = False
                    rec['failure'] = pl.report.get('failure')
                except Exception as exc:
                    rec['plan_ok'] = False
                    rec['failure'] = 'error: %s: %s' % (type(exc).__name__, str(exc)[:120])
                rows.append(rec)
                print(json.dumps({k: rec[k] for k in ('grasp', 'setback_mm', 'walk_back_m', 'roll_deg', 'plan_ok')}), (rec['failure'] or '')[:90], flush=True)
    out.write_text(json.dumps(dict(scope='post-release retract (kinematic only): release, back out along the slot axis by '
                                            'walk_back_m, then the walk posture', rows=rows), indent=1))
    print('wrote', out)


if __name__ == '__main__':
    main()
