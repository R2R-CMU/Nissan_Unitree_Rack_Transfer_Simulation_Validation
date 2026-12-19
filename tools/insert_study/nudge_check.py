"""Kinematic check of the post-release hand nudge before the reversed retract (no simulation).

c80 recorded hold, roll 0, stop disabled. Grid: release open fraction x nudge distance (m) at the planned end (+6.0 mm)
and at -35.9 mm, with squeeze and raise taken from the arguments (default squeeze 0.3, slerp, the sim-holding cell).
Usage: nudge_check.py OUT.json
"""
import json, sys
from pathlib import Path
import numpy as np
from trimstack.insert_bench import hold_truth, model, scene_for, CANDIDATE_LIB, DOCK_BASE, ROOT
from trimstack.insert_plan import InsertPlanner, SETBACK_M
from trimstack.motion import Unreachable

PLANNED_MM = round(SETBACK_M * 1e3, 2)


def main(argv=None):
    out = Path(argv[0] if argv else sys.argv[1])
    if out.exists():
        sys.exit('choose a new output file')
    cand = next(c for c in json.loads(CANDIDATE_LIB.read_text())['candidates'] if c['id'] == 'part1-83-66784-c80')
    q_hold, T = hold_truth(model(scene_for('S15', 'standard', True, ROOT)))
    rows = []
    for sq, rel in ((0.3, "slerp"),):
        for dep in (PLANNED_MM, -35.9):
            for of in (0.5,):
                for nud in (0.0, 0.003, 0.005):
                    pl = InsertPlanner(ROOT, 'D01', DOCK_BASE, torso_align=np.array([-0.2, 0., 0.]),
                                       torso_end=np.array([0.85, 0.30, 0.40]), z_c=1.1232)
                    rec = dict(squeeze=sq, raise_order=rel, setback_mm=dep, open_frac=of, nudge_m=nud)
                    try:
                        pl.plan(q_hold, T, cand, squeeze=sq, raise_order=rel, stop_insert=True, place=False,
                                insert_depth_m=(dep - PLANNED_MM) * 1e-3, stop_m=-1.0, open_frac=of,
                                retract_reverse=True, retract_nudge_m=nud)
                        rec['plan_ok'] = True
                        rec['failure'] = None
                    except Unreachable:
                        rec['plan_ok'] = False
                        rec['failure'] = pl.report.get('failure')
                    rec['nudge_dir'] = pl.report.get('nudge_dir')
                    rows.append(rec)
                    print(json.dumps({k: rec[k] for k in ('squeeze', 'raise_order', 'setback_mm', 'open_frac', 'nudge_m', 'plan_ok')}), (rec['failure'] or '')[:90], flush=True)
    out.write_text(json.dumps(dict(scope='c80 post-release hand nudge + reversed retract (kinematic, recorded hold, roll 0)', rows=rows), indent=1))
    print('wrote', out)


if __name__ == '__main__':
    main()
