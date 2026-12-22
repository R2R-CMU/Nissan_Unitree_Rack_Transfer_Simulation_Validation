"""Lists every failing dense point of a joined route with its pairs (full checker + slow reference).
usage: invalid_list.py JOINED.npz OUT.json"""
import os, sys, json, math, collections, numpy as np
ARGV = list(sys.argv)
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import drive as DR
from plan_tree import *
z = np.load(ARGV[1]); path = z['path']; SEC = z['section']; base7 = np.array(z['base'], float)
chk = Checker(base7, -0.20)
dense = [path[0]]; dsec = [SEC[0]]
for j, (a, b) in enumerate(zip(path[:-1], path[1:])):
    n = max(1, math.ceil(np.max(np.abs(b - a)) / 0.005))
    for s in range(1, n + 1):
        dense.append(a + (b - a) * s / n); dsec.append(SEC[j + 1])
rows = []; cnt = collections.Counter()
for i, q in enumerate(dense):
    okf, reason = chk.check(q)
    ok, d = DR.slow_state(base7, q, float(q[8]) if len(q) > 8 else -0.20)
    if (not okf) or (not ok):
        key = str(reason)[:90]
        cnt[(dsec[i], key)] += 1
        rows.append(dict(i=i, section=dsec[i], full=str(reason)[:120], slow_ok=bool(ok),
                         pairs={k: d.get('pair', {}).get(k, '') for k in ('part_rack', 'hand_rack', 'wrist_rack', 'arm_body', 'part_robot')},
                         mins={k: round(float(d[k]), 2) for k in ('part_rack', 'hand_rack', 'wrist_rack', 'arm_body', 'part_robot', 'robot_rack') if k in d}))
json.dump(dict(points=len(dense), invalid=len(rows), by_section_reason=[[k[0], k[1], v] for k, v in cnt.items()], rows=rows),
          open(ARGV[2], 'w'), indent=1, default=str)
print('points', len(dense), 'invalid', len(rows), flush=True)
