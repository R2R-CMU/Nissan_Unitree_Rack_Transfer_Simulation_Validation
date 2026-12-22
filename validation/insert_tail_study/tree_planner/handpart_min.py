"""Minimum part-to-hand-side distance per retreat row (frozen part, case A and B), no sentinel: prefilter 0.2 m."""
import os, sys, json, numpy as np
ARGV = list(sys.argv)
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from plan_tree import *
from join_common import frozen_poses, setup_row
z = np.load(ARGV[1]); v3 = np.load(ARGV[2]); P = z['path']; F = z['finger']; sec = z['section']; kn = z['knot']; base = np.array(z['base'], float)
GAP = float(v3['gap_to_shelf_mm'][-1]) * 1e-3
chk = Checker(base, -0.20)
LAST = int(np.where(sec == 'entry')[0][-1]); POSES = frozen_poses(chk, P[LAST], GAP)
cen, rb = None, None
res = {}
for case in ('A', 'B'):
    mins = []
    for i in np.where(sec == 'retreat')[0]:
        setup_row(chk, i, 'retreat', int(kn[i]), F[i], case, POSES)
        chk.hand_part_check = False
        chk.set_state(P[i])
        cen, rb = D2.geom_xpos, M2.geom_rbound
        best = (0.2, '')
        for A, B, thr, ka, kb in FROZEN_PAIRS:
            dc = np.linalg.norm(cen[A][:, None, :] - cen[B][None, :, :], axis=2) - rb[A][:, None] - rb[B][None, :]
            for a_i, b_j in zip(*np.nonzero(dc < 0.2)):
                d = mj.mj_geomDistance(M2, D2, int(A[a_i]), int(B[b_j]), 0.2, FROMTO)
                if d < best[0]:
                    best = (d, '%s|%s' % (M2.geom(int(B[b_j])).name, M2.body(M2.geom_bodyid[int(B[b_j])]).name))
        mins.append((int(i), round(best[0] * 1e3, 2), best[1]))
    res[case] = mins
    lo = min(mins, key=lambda x: x[1])
    print('CASE', case, 'min part-hand (mm)', lo[1], 'row', lo[0], lo[2], 'retreat rows', len(mins), flush=True)
json.dump(res, open(ARGV[3], 'w'), indent=0)
