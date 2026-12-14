"""Reach and rack-front check for near-COM pinches on part1 at S13 (estimate, no IK).
Part-x of a pinch maps to world x as S13 placement x + part x (quat is 90 deg about x, so part x = world x).
Rack front plane: source rack posts at x 0.017 with half-width 0.017, so the front face is x = 0.0.
Requirement: wrist at world x <= -0.010 (10 mm outside front). Required wrist-to-contact x reach =
(world contact x) - (-0.010). Library maximum observed contact-minus-wrist x is 0.199 m (from part1.json).
Run: TRIM_RUNS=<private run dir> python -B reach_window.py  (reads $TRIM_RUNS/libraries/part1.json only).
Sites are taken from near_com_lp.json and only two-wall rows (single_wall False) are used.
"""
import json, os, numpy as np
RUNS = os.environ['TRIM_RUNS']
if os.path.realpath(RUNS) == '/home/r2r/nissan-dec-runs':
    raise SystemExit('set TRIM_RUNS to a private run dir')
L = json.load(open(RUNS + '/libraries/part1.json'))
SITES = [r for r in json.load(open(os.path.join(os.path.dirname(os.path.abspath(__file__)), 'near_com_lp.json')))['rows'] if not r['single_wall'] and r['kind'] == 'pinchY']
d = []
for c in L['candidates']:
    w = np.array(c['T_part_hand'])[:3, 3]
    d += [np.array(k['point_part_m'])[0] - w[0] for k in c['contacts']]
print('library contact-minus-wrist x: min %.3f max %.3f m' % (min(d), max(d)))
PLACE_X = 0.23179035
for xg in [r['x'] for r in SITES]:
    need = PLACE_X + xg + 0.010
    print('pinch part x %+.2f (world %.3f): needed x reach %.3f m, %s library max' %
          (xg, PLACE_X + xg, need, 'within' if need <= max(d) else 'EXCEEDS'))
