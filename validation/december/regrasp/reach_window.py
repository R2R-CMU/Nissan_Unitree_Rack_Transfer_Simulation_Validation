"""Reach and rack-front check for near-COM pinches on part1 at S13 (estimate, no IK).
Part-x of a pinch maps to world x as S13 placement x + part x (quat is 90 deg about x, so part x = world x).
Rack front plane: source rack posts at x 0.017 with half-width 0.017, so the front face is x = 0.0.
Requirement: wrist at world x <= -0.010 (10 mm outside front). Required wrist-to-contact x reach =
(world contact x) - (-0.010). Library maximum observed contact-minus-wrist x is 0.199 m (from part1.json).
Run: python -B reach_window.py  (reads /home/r2r/nissan-dec-runs/libraries/part1.json read-only).
"""
import json, numpy as np
L = json.load(open('/home/r2r/nissan-dec-runs/libraries/part1.json'))
d = []
for c in L['candidates']:
    w = np.array(c['T_part_hand'])[:3, 3]
    d += [np.array(k['point_part_m'])[0] - w[0] for k in c['contacts']]
print('library contact-minus-wrist x: min %.3f max %.3f m' % (min(d), max(d)))
PLACE_X = 0.23179035
for xg in [-0.06, -0.05, -0.04, -0.02, 0.0]:
    need = PLACE_X + xg + 0.010
    print('pinch part x %+.2f (world %.3f): needed x reach %.3f m, %s library max' %
          (xg, PLACE_X + xg, need, 'within' if need <= max(d) else 'EXCEEDS'))
