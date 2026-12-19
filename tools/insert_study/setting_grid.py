"""Kinematic plan success for the c80 insert under the raise and squeeze settings (no simulation).

Grid: squeeze (0, 0.3) x raise order (pitch, slerp) x place (False, True) x depth (planned +6.0, -61.9 relative offset)
x part roll 0; stop disabled (-1) and default (PUSH_STOP_M). Hold: the recorded c80 hold (insert_bench.hold_truth).
Records plan_ok, the failing stage, and the insert posture reached.
Usage: setting_grid.py OUT.json
"""
import json, sys
from pathlib import Path
import numpy as np
from trimstack.insert_bench import hold_truth, model, scene_for, CANDIDATE_LIB, DOCK_BASE, ROOT
from trimstack.insert_plan import InsertPlanner, N_INSERT, SETBACK_M, PUSH_STOP_M
from trimstack.motion import Unreachable

PLANNED_MM = round(SETBACK_M * 1e3, 2)


def main(argv=None):
    out = Path(argv[0] if argv else sys.argv[1])
    if out.exists():
        sys.exit('choose a new output file')
    cand = next(c for c in json.loads(CANDIDATE_LIB.read_text())['candidates'] if c['id'] == 'part1-83-66784-c80')
    q_hold, T = hold_truth(model(scene_for('S15', 'standard', True, ROOT)))
    rows = []
    for sq in (0.0, 0.3):
        for rel in ('pitch', 'slerp'):
            for place in (False, True):
                for dep_mm in (PLANNED_MM, -55.9):
                    for stop in (None, -1.0):
                        pl = InsertPlanner(ROOT, 'D01', DOCK_BASE, torso_align=np.array([-0.2, 0., 0.]),
                                           torso_end=np.array([0.85, 0.30, 0.40]), z_c=1.1232)
                        rec = dict(squeeze=sq, raise_order=rel, place=place, setback_mm=dep_mm,
                                   stop_m=('default' if stop is None else stop))
                        try:
                            pl.plan(q_hold, T, cand, squeeze=sq, raise_order=rel, stop_insert=True, place=place,
                                    insert_depth_m=(dep_mm - PLANNED_MM) * 1e-3,
                                    **({} if stop is None else dict(stop_m=stop)))
                            rec['plan_ok'] = True
                            rec['failure'] = None
                        except Unreachable:
                            rec['plan_ok'] = False
                            rec['failure'] = pl.report.get('failure')
                        rows.append(rec)
                        print(json.dumps(rec), flush=True)
    out.write_text(json.dumps(dict(scope='c80 insert plan success over raise/squeeze/place/depth/stop (kinematic, recorded hold, roll 0)',
                                   rows=rows), indent=1))
    print('wrote', out)


if __name__ == '__main__':
    main()
