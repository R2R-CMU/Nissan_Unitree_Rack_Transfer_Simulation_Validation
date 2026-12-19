"""Per-finger open search (kinematic, development).

For each c80 hold (0 = recorded seed-0 hold, 1-4 = forced-pick holds), plan the release at +6.0 mm (squeeze 0.3 slerp,
stop disabled, reversed retract, +z 1 mm nudge) over a grid of per-finger open fractions (thumb and index in
{0.25, 0.5, 0.75, 1.0}, middle fixed at 0.5) and release order (simultaneous or thumb first).

Measurement: the release hand-part gate is overridden (hand_part_override_mm=1000) so the whole retract is measured; the
raw minimum hand-part (nudge and retract stages) and hand-rack (all stages, cheeks included) come from a wrapper on
_stage_row. The planner gate is not changed. Feasible = planned without error and hand-rack >= 0.5 mm.

Usage: finger_open_search.py OUT.json HOLDS_DIR
"""
import json, sys
from pathlib import Path
import numpy as np
from trimstack.insert_bench import hold_truth, model, scene_for, CANDIDATE_LIB, DOCK_BASE, ROOT
from trimstack.insert_plan import InsertPlanner
from trimstack.motion import Unreachable

out_path, holds_dir = Path(sys.argv[1]), Path(sys.argv[2])
if out_path.exists():
    sys.exit('out exists, refusing to overwrite: %s' % out_path)

RAW = []
_orig = InsertPlanner._stage_row


def _wrapped(self, name, qs, ff, profile, released=None):
    row = _orig(self, name, qs, ff, profile, released=released)
    RAW.append(dict(stage=name, hand_part_mm=row.get('hand_part_min_mm'), hand_rack_mm=row['hand_rack_min_mm']))
    return row


InsertPlanner._stage_row = _wrapped
cand = next(c for c in json.loads(CANDIDATE_LIB.read_text())['candidates'] if c['id'] == 'part1-83-66784-c80')
HOLDS = [('hold0_recorded', None)] + [('hold%d' % s, holds_dir / ('hold_c80_s%d' % s)) for s in (1, 2, 3, 4)]
GRID = [(th, ix) for th in (0.25, 0.5, 0.75, 1.0) for ix in (0.25, 0.5, 0.75, 1.0)]
rows = []
for hname, hrun in HOLDS:
    q_hold, T = hold_truth(model(scene_for('S15', 'standard', True, ROOT)), hrun)
    for order in (None, 'thumb_first'):
        for th, ix in GRID:
            RAW.clear()
            pl = InsertPlanner(ROOT, 'D01', DOCK_BASE, torso_align=np.array([-0.2, 0., 0.]),
                               torso_end=np.array([0.85, 0.30, 0.40]), z_c=1.1232)
            rec = dict(hold=hname, thumb=th, middle=0.5, index=ix, release_order=order or 'simultaneous')
            try:
                pl.plan(q_hold, T, cand, squeeze=0.3, raise_order='slerp', stop_insert=True, place=False,
                        stop_m=-1.0, retract_reverse=True, retract_nudge_m=1e-3, retract_nudge_dir=[0, 0, 1],
                        hand_part_override_mm=1000.0, finger_open=(th, 0.5, ix), release_order=order)
                rec['plan'] = 'ok'
            except Unreachable as exc:
                rec['plan'] = 'fail: %s' % str(exc)[:110]
            except ValueError as exc:
                rec['plan'] = 'error: %s' % str(exc)[:110]
            hp = [r['hand_part_mm'] for r in RAW if r['stage'] in ('nudge', 'retract') and r['hand_part_mm'] is not None]
            hr = [r['hand_rack_mm'] for r in RAW]
            if hp:
                rec['min_hand_part_mm'] = round(min(hp), 2)
            if hr:
                rec['min_hand_rack_mm'] = round(min(hr), 2)
            rec['feasible_rack_0p5'] = bool(hr and min(hr) >= 0.5 and rec['plan'] == 'ok')
            rows.append(rec)
            print(json.dumps(rec), flush=True)
best = {}
for h, _ in HOLDS:
    cand_rows = [r for r in rows if r['hold'] == h and r['feasible_rack_0p5'] and 'min_hand_part_mm' in r]
    if cand_rows:
        best[h] = max(cand_rows, key=lambda r: r['min_hand_part_mm'])
out_path.write_text(json.dumps(dict(scope='c80 per-finger open search (kinematic, development). Overlap is the raw min over nudge and retract; feasible = hand-rack >= 0.5 mm and planned.',
                                    rows=rows, best_per_hold=best), indent=1))
print('wrote', out_path)
