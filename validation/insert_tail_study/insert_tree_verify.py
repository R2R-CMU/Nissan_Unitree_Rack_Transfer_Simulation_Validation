"""Dense slow re-check of a found path (helper model: TC.sample_minima and dist5). usage: verify.py PATH.npy X Y YAW ROLL"""
import os, sys, json, numpy as np
ARGV = list(sys.argv)
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import drive as DR
from insert_tree_plan import *
path = np.load(ARGV[1]); x, y, yaw, roll = map(float, ARGV[2:6])
base7 = pelvis_for(x, y, yaw)
chk = Checker(base7, roll)
# densify at 0.005 rad (max joint)
dense = [path[0]]
for a, b in zip(path[:-1], path[1:]):
    n = max(1, int(np.ceil(np.max(np.abs(b - a)) / 0.005)))
    for s in range(1, n + 1):
        dense.append(a + (b - a) * s / n)
dense = np.array(dense)
mins = {}; bad = []; leads = []
for i, q in enumerate(dense):
    ok, d = DR.slow_state(base7, q, roll)
    leads.append(chk.lead(q) * 1e3)
    for k in ('part_rack', 'hand_rack', 'wrist_rack', 'robot_rack', 'part_robot', 'arm_body'):
        if k not in mins or d[k] < mins[k][0]:
            mins[k] = (round(d[k], 2), i, d.get('pair', {}).get(k, ''))
    if not ok:
        bad.append(i)
end_ok = chk.lead(path[-1]) <= -FRONT_MM * 1e-3
res = dict(path_points=len(path), dense_points=len(dense), slow_invalid_points=len(bad), first_bad=bad[:5],
           start_lead_mm=round(leads[0], 2), end_lead_mm=round(leads[-1], 2), end_in_front_10mm=bool(end_ok),
           lead_mm_min_inside=round(min(l for l in leads if l > 0), 2) if any(l > 0 for l in leads) else None,
           min_clearance_mm=mins)
json.dump(res, open(ARGV[1].replace('.npy', '_verify.json'), 'w'), indent=1, default=float)
print(json.dumps(res, indent=1, default=float), flush=True)
