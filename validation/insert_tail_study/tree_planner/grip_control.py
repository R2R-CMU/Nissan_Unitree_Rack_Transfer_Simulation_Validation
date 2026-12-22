"""Grip control at the last entry row: part (hand-derived pose, as in plan_tree.set_state) vs finger geoms, per finger
group (thumb, middle, index) minimum signed distance (mm; negative = penetration), prefilter 0.2 m. Also prints INH."""
import os, sys, numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from plan_tree import *
z = np.load('joined_k18s1_e4.npz'); P = z['path']; base = np.array(z['base'], float)
chk = Checker(base, -0.20); chk.finger = None; chk.frozen_pose = None; chk.part_offset = None
print('INH translation (m)', np.round(INH[:3, 3], 6).tolist(), 'INH rotation', np.round(INH[:3, :3], 6).tolist(), flush=True)
chk.set_state(P[77]); o, R = chk.part_pose(P[77])
print('part origin (m)', np.round(o, 6).tolist(), flush=True)
cen, rb = D2.geom_xpos, M2.geom_rbound
A = np.array([g for g in range(M2.ngeom) if CLS[g] == 'part'], int)
res = {}
for g in range(M2.ngeom):
    if CLS[g] != 'hand': continue
    name = M2.body(M2.geom_bodyid[g]).name
    grp = 'thumb' if 'thumb' in name else 'middle' if 'middle' in name else 'index' if 'index' in name else 'other'
    if grp == 'other': continue
    for a in A:
        dc = np.linalg.norm(cen[a] - cen[g]) - rb[a] - rb[g]
        if dc < 0.2:
            d = mj.mj_geomDistance(M2, D2, int(a), int(g), 0.2, FROMTO)
            res[grp] = min(res.get(grp, (9e9, ''))[0], d), res.get(grp, (9e9, ''))[1]
            if d * 1e3 == min(res[grp][0] * 1e3, 1e9) and res[grp][0] == d: res[grp] = (d, name)
for k, v in res.items(): print('GRIP', k, round(v[0] * 1e3, 2), 'mm', v[1], flush=True)
