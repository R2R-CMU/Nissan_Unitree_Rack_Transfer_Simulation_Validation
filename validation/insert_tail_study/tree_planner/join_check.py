"""Row-level check of the joined entry + opening + retreat route, two part cases:
 A (raised): part stays in the hand pose of the route (gap to shelf 3.7 mm).
 B (rest): from the first opening row on, the part lies at its rest height (offset -gap so the part touches the shelf).
Each row uses its own finger vector (qpos order). Release rule on for rows of knot >= 66 and all opening/retreat rows.
usage: join_check.py JOINED.npz ROUTE_V3.npz OUT.json"""
import os, sys, json, numpy as np
ARGV = list(sys.argv)
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from plan_tree import *
from join_common import frozen_poses, setup_row
z = np.load(ARGV[1]); v3 = np.load(ARGV[2])
P = z['path']; F = z['finger']; sec = z['section']; kn = z['knot']; base = np.array(z['base'], float)
GAP = float(v3['gap_to_shelf_mm'][-1]) * 1e-3
chk = Checker(base, -0.20)
LAST = int(np.where(sec == 'entry')[0][-1])
POSES = frozen_poses(chk, P[LAST], GAP)
out = {}
for case in ('A', 'B'):
    bad = []
    for i in range(len(P)):
        setup_row(chk, i, str(sec[i]), int(kn[i]), F[i], case, POSES)
        ok, reason = chk.check(P[i])
        if not ok:
            bad.append(dict(row=i, section=str(sec[i]), reason=str(reason)[:120]))
    out[case] = dict(rows=len(P), invalid=len(bad), first_invalid=bad[:8])
    print('CASE', case, 'rows', len(P), 'invalid', len(bad), bad[:3], flush=True)
chk.part_offset = None; chk.finger = None
json.dump(dict(gap_mm=GAP * 1e3, cases=out), open(ARGV[3], 'w'), indent=1, default=str)
