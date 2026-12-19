"""Partial-open release with a reversed insert-track retract (KINEMATIC; no simulation).

c80 with its recorded (measured) hold, roll 0, stop disabled. For each depth (trailing-end setback mm; planned end +6.0) and
open fraction, plans insert -> release (open_frac) -> retract reversed along the insert track -> walk, and records plan
success and the failing stage. Usage: partial_open_reverse.py OUT.json
"""
import json, sys
from pathlib import Path
import numpy as np
from trimstack.insert_bench import hold_truth, model, scene_for, CANDIDATE_LIB, DOCK_BASE, ROOT
from trimstack.insert_plan import InsertPlanner, SETBACK_M
from trimstack.motion import Unreachable

PLANNED_MM = round(SETBACK_M * 1e3, 2)
DEPTHS = (-35.9, -25.9, -15.9, -5.9, PLANNED_MM)
OPENS = (0.25, 0.5, 1.0)


def main(argv=None):
    out = Path(argv[0] if argv else sys.argv[1])
    if out.exists():
        sys.exit('choose a new output file')
    cand = next(c for c in json.loads(CANDIDATE_LIB.read_text())['candidates'] if c['id'] == 'part1-83-66784-c80')
    q_hold, T = hold_truth(model(scene_for('S15', 'standard', True, ROOT)))
    rows = []
    for dep in DEPTHS:
        for of in OPENS:
            pl = InsertPlanner(ROOT, 'D01', DOCK_BASE, torso_align=np.array([-0.2, 0., 0.]),
                               torso_end=np.array([0.85, 0.30, 0.40]), z_c=1.1232)
            rec = dict(setback_mm=dep, open_frac=of, retract='reverse')
            try:
                pl.plan(q_hold, T, cand, stop_insert=True, place=False, insert_depth_m=(dep - PLANNED_MM) * 1e-3,
                        stop_m=-1.0, open_frac=of, retract_reverse=True)
                rec['plan_ok'] = True
                rec['failure'] = None
            except Unreachable:
                rec['plan_ok'] = False
                rec['failure'] = pl.report.get('failure')
            rows.append(rec)
            print(json.dumps(rec)[:240], flush=True)
    out.write_text(json.dumps(dict(scope='c80 partial open + reversed retract (kinematic, measured/recorded hold, roll 0)',
                                   rows=rows), indent=1))
    print('wrote', out)


if __name__ == '__main__':
    main()
