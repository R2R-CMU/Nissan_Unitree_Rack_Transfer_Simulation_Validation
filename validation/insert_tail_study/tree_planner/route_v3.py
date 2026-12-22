"""E4 route v3 (geometry only): replaces the dz field by two named fields, adds retimed times.
height_above_end_mm: part origin z minus its z at the last row (FK); gap_to_shelf_mm: min distance part to target_row1_shelf
geoms (mj_geomDistance, prefilter 0.2 m; no sentinel: beyond 200 mm reported as 200 with flag).
usage: route_v3.py JOINED.npz RETIMED_T.npy OUT.npz"""
import os, sys, numpy as np
ARGV = list(sys.argv)
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from plan_tree import *
z = np.load(ARGV[1]); P = z['path']; base = np.array(z['base'], float); t = np.load(ARGV[2])
chk = Checker(base, -0.20)
SHELF = [g for g in range(M2.ngeom) if 'shelf' in (M2.geom(g).name or '')]
PG = [g for g in range(M2.ngeom) if CLS[g] == 'part']
zs = []; gaps = []; beyond = []
for q in P:
    chk.set_state(q)
    zs.append(float(D2.geom_xpos[PG[0]][2]) if False else float(part_verts(D2)[:, 2].mean()))
    o, _ = chk.part_pose(q); zs[-1] = float(o[2])
    best = 0.2; cen, rb = D2.geom_xpos, M2.geom_rbound
    for a in PG:
        for b in SHELF:
            dc = np.linalg.norm(cen[a] - cen[b]) - rb[a] - rb[b]
            if dc < 0.2:
                best = min(best, mj.mj_geomDistance(M2, D2, a, b, 0.2, FROMTO))
    gaps.append(best * 1e3); beyond.append(bool(best >= 0.2 - 1e-9))
zs = np.array(zs)
out = dict(z[k] for k in []) if False else {}
for k in z.files:
    if k == 'dz':
        continue
    out[k] = z[k]
out['height_above_end_mm'] = (zs - zs[-1]) * 1e3
out['gap_to_shelf_mm'] = np.array(gaps)
out['gap_beyond_200mm'] = np.array(beyond)
out['t_s'] = t
out['retime_note'] = np.array('t_s from retime.py: speed limit 1.0 rad/s and accel 5 rad/s^2 (design values, not G1 datasheet); constant-accel segments')
assert len(t) == len(P) and np.all(np.diff(t) >= 0) and t[0] == 0.0, 'times do not match the path'
np.savez(ARGV[3], **out)
print('rows', len(P), 'height_above_end_mm at row 0 and last', round(out['height_above_end_mm'][0], 2), round(out['height_above_end_mm'][-1], 2),
      'gap min (mm)', round(float(np.min(gaps)), 3), 'gap last', round(gaps[-1], 3), 'total s', round(float(t[-1]), 3), flush=True)
