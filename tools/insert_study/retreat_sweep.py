"""Post-open retreat-direction sweep, kinematic (development).

c80 recorded hold, squeeze 0.3 slerp, open 0.5, planned end (+6.0 mm), stop disabled, reversed retract with a hand
move of 1, 2, 3, 5 mm before it. Direction set: slot +z, +/-y, -x (world/bench axes assumed to match the slot axes)
and the pairwise diagonals of +z with +/-y and -x (unit-normalised).

Measurement: the planner's release hand-part gate is overridden only for measurement (hand_part_override_mm=1000) so the
whole retract is evaluated; the raw minimum hand-part and hand-rack per stage come from a wrapper on _stage_row. The gate
itself is not changed.

--pose planned: the part is at the planned release pose (o_stop, R_ins) during the nudge and retract.
--pose settled: the part is at the free-settle predicted settled pose for the +6.0 mm case (model state, not truth), from
  --settled JSON (free_settle output), converted to world with --pinch slot_centre_m.

Usage: retreat_sweep.py OUT.json --pose {planned,settled} [--settled SETTLED.json]
"""
import json, sys, argparse
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation as Rot
from trimstack.insert_bench import hold_truth, model, scene_for, CANDIDATE_LIB, DOCK_BASE, ROOT
from trimstack import insert_plan as IP
from trimstack.insert_plan import InsertPlanner
from trimstack.motion import Unreachable

ap = argparse.ArgumentParser()
ap.add_argument('out', type=Path)
ap.add_argument('--pose', choices=['planned', 'settled'], required=True)
ap.add_argument('--settled', type=Path, default=None)
ap.add_argument('--pinch', type=Path, default=None, help='pinch input with slot_centre_m (bench -> world)')
a = ap.parse_args()
if a.out.exists():
    sys.exit('out exists, refusing to overwrite: %s' % a.out)

SETTLED = None
if a.pose == 'settled':
    fs = json.loads(a.settled.read_text())
    case = [c for c in fs['cases'] if c['name'].endswith('s+6.0_roll+0')][0]
    centre = np.asarray(json.loads(a.pinch.read_text())['slot_centre_m'], float)
    SETTLED = (np.asarray(case['final_bench_mm'], float) * 1e-3 + centre,
               Rot.from_quat([case['final_world_quat'][1], case['final_world_quat'][2], case['final_world_quat'][3],
                              case['final_world_quat'][0]]).as_matrix())

RAW = []
_orig = InsertPlanner._stage_row


def _wrapped(self, name, qs, ff, profile, released=None):
    if SETTLED is not None and released is not None and name in ('nudge', 'retract'):
        released = [SETTLED] * len(qs)
    row = _orig(self, name, qs, ff, profile, released=released)
    RAW.append(dict(stage=name, hand_part_mm=row.get('hand_part_min_mm'), hand_rack_mm=row['hand_rack_min_mm'],
                    clear_rack_mm=row['clear_rack_min_mm']))
    return row


InsertPlanner._stage_row = _wrapped

cand = next(c for c in json.loads(CANDIDATE_LIB.read_text())['candidates'] if c['id'] == 'part1-83-66784-c80')
q_hold, T = hold_truth(model(scene_for('S15', 'standard', True, ROOT)))
S = np.sqrt(0.5)
DIRS = {'+z': [0, 0, 1], '+y': [0, 1, 0], '-y': [0, -1, 0], '-x': [-1, 0, 0],
        'z+y': [0, S, S], 'z-y': [0, -S, S], 'z-x': [-S, 0, S], '-x+y': [-S, S, 0], '-x-y': [-S, -S, 0]}
MMS = [1, 2, 3, 5]
cases = [('none', 0.0, None)] + [(k, m, v) for k, v in DIRS.items() for m in MMS]
rows = []
for label, mm, dv in cases:
    RAW.clear()
    pl = InsertPlanner(ROOT, 'D01', DOCK_BASE, torso_align=np.array([-0.2, 0., 0.]), torso_end=np.array([0.85, 0.30, 0.40]), z_c=1.1232)
    rec = dict(direction=label, nudge_mm=mm)
    try:
        pl.plan(q_hold, T, cand, squeeze=0.3, raise_order='slerp', stop_insert=True, place=False, stop_m=-1.0,
                open_frac=0.5, retract_reverse=True, retract_nudge_m=mm * 1e-3,
                retract_nudge_dir=dv, hand_part_override_mm=1000.0)
        rec['plan'] = 'ok'
    except Unreachable as exc:
        rec['plan'] = 'fail: %s' % str(exc)[:120]
    ret = [r for r in RAW if r['stage'] in ('nudge', 'retract')]
    if ret:
        hp = [r['hand_part_mm'] for r in ret if r['hand_part_mm'] is not None]
        rec['min_hand_part_mm'] = round(min(hp), 2) if hp else None
        rec['min_hand_rack_mm'] = round(min(r['hand_rack_mm'] for r in ret), 2)
        rec['min_clear_rack_mm'] = round(min(r['clear_rack_mm'] for r in ret), 2)
        rec['clears_0p5'] = bool(rec['plan'] == 'ok' and rec['min_hand_part_mm'] is not None
                                 and rec['min_hand_part_mm'] >= 0.5 and rec['min_hand_rack_mm'] >= 0.5)
    rows.append(rec)
    print(json.dumps(rec), flush=True)
out = dict(scope='c80 retreat-direction sweep (kinematic; squeeze 0.3 slerp; open 0.5; +6.0 mm; reversed retract)',
           pose=a.pose, settled_source=None if a.settled is None else str(a.settled),
           pinch=None if a.pinch is None else str(a.pinch), hold='recorded seed-0 truth hold', rows=rows)
a.out.write_text(json.dumps(out, indent=1))
print('wrote', a.out)
