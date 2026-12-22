import os, sys, numpy as np
import os
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from plan_tree import *
z = np.load(sys.argv[1]); P = z['path']; base = np.array(z['base'], float)
chk = Checker(base, -0.20); chk.release = False
found = None; seen = {}
for idx in (0, 13, 30):
    for dvec in ([1, 0, 0], [-1, 0, 0], [0, 1, 0], [0, -1, 0], [0, 0, 1], [0, 0, -1]):
        for d in np.arange(0.01, 0.30, 0.01):
            chk.part_offset = np.array(dvec, float) * d
            ok, reason = chk.check(P[idx])
            if not ok and reason and reason[0] == 'contact':
                k = tuple(sorted(reason[1].split('|')))
                seen.setdefault(k, (idx, dvec, round(d * 1e3), str(reason)[:110]))
                if 'part' in k and 'body' in k and found is None:
                    found = (idx, dvec, round(d * 1e3), str(reason)[:110])
chk.part_offset = None
print('PARTBODY', found, flush=True)
print('CLASSES', {k: v[2] for k, v in seen.items()}, flush=True)
