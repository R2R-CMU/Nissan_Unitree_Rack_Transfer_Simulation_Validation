"""Near-COM wrench LP for part1 (short trim), Step 1 of the regrasp study.

Reuses the capacity/grid model (copied from the wrench directory). Ray-casts pinch (thumb vs index across
the part's Y or Z) and cradle (thumb over, index+middle under) grasps at part-x positions within +-0.06 m
of the COM, then solves the wrench LP for four cases: friction spec 0.65 or sim (1.7 pad / 0.65 part,
the grid convention), and digit normal caps 'limit' (joint torque) or 'cmd' (kp*closure allowance).
Lambda = max scale of the load wrench the contacts support. lambda >= 1 is feasible.
PROVISIONAL: the inertial column is a scalar 1.043 on gravity (Amendment 5b magnitude, 4.3% of weight). It is NOT
the vector treatment (g - a in part frame plus I*alpha) and is not a gate result. Sim friction is hard-coded (1.7 / 0.015).
Only two digits (thumb/index) are sampled; 3-digit couples and the thumb-over/fingers-under pattern on the Y axis are not built.
Usage: cd to this directory, then TRIM_RUNS=<private run dir> python -B near_com_lp.py
(python -I drops the script directory from sys.path, so -I is not used.)
All lambda values are UPPER BOUNDS: contacts carry only a scalar Nmax with no finger joint-torque polytope
(no A/T rows), so tangential force and torsion are not limited by the hand. Rows whose two pinch contacts lie
on one wall (span below the 25 mm pad diameter) are flagged single_wall; consumers must filter on the flag (no summary is written here).
"""
import json, numpy as np
import capacity as C
import grid as Gd
from wlp import max_scale, gravity_target, G

INERTIAL = 1.043
part = C.PARTS['part1']; com = np.array(part['com_m']); m = part['mass_kg']
caps = Gd.caps_for('part1')
mesh = __import__('trimesh').load(C.ROOT + '/parts/part1/visual.stl', force='mesh')
tri, fn = mesh.triangles, mesh.face_normals
Rs = C.quat2mat(C.SRC_Q['part1'])
gsrc = Rs.T @ np.array([0, 0, -G])
gturn = [(C.Ry(th) @ Rs).T @ np.array([0, 0, -G]) for th in np.linspace(-1.45, 1.45, 15)]
rows = []
skips = []
for x in np.arange(-0.06, 0.0601, 0.01):
    x = float(x)
    for kind in ['pinchY', 'pinchZ', 'cradleZ']:
        if kind == 'pinchY':
            a = Gd.hit_first(tri, fn, np.array([x, com[1]-0.5, com[2]]), np.array([0, 1., 0]))
            b = Gd.hit_first(tri, fn, np.array([x, com[1]+0.5, com[2]]), np.array([0, -1., 0]))
            if a is None or b is None or np.linalg.norm(a[0]-b[0]) > Gd.APERTURE:
                skips.append(dict(x=round(x,3), kind=kind, reason='no ray pair within aperture')); continue
            digs = [('thumb', a), ('index', b)]
        elif kind == 'pinchZ':
            a = Gd.hit_first(tri, fn, np.array([x, com[1], com[2]-0.5]), np.array([0, 0, 1.]))
            b = Gd.hit_first(tri, fn, np.array([x, com[1], com[2]+0.5]), np.array([0, 0, -1.]))
            if a is None or b is None or np.linalg.norm(a[0]-b[0]) > Gd.APERTURE:
                skips.append(dict(x=round(x,3), kind=kind, reason='no ray pair within aperture (COM line is in empty space)')); continue
            digs = [('thumb', a), ('index', b)]
        else:
            top = Gd.hit_first(tri, fn, np.array([x, com[1], com[2]+0.5]), np.array([0, 0, -1.]))
            b1 = Gd.hit_first(tri, fn, np.array([x-0.03, com[1], com[2]-0.5]), np.array([0, 0, 1.]))
            b2 = Gd.hit_first(tri, fn, np.array([x+0.03, com[1], com[2]-0.5]), np.array([0, 0, 1.]))
            if top is None or b1 is None or b2 is None:
                skips.append(dict(x=round(x,3), kind=kind, reason='no ray hit (COM line is in empty space)')); continue
            if np.linalg.norm(top[0]-b1[0]) > Gd.APERTURE or np.linalg.norm(top[0]-b2[0]) > Gd.APERTURE:
                skips.append(dict(x=round(x,3), kind=kind, reason='digit spread exceeds aperture')); continue
            digs = [('thumb', top), ('index', b1), ('middle', b2)]
        pref = np.mean([d[1][0] for d in digs], axis=0)
        span = float(max(np.linalg.norm(d[1][0]-e[1][0]) for d in digs for e in digs))
        row = dict(kind=kind, x=round(x, 3), dist_com_m=round(abs(x-com[0]), 3), digits=[d[0] for d in digs],
                   span_m=round(span, 3), single_wall=bool(span < 0.025))
        for fric, (mu, mut) in [('spec', (0.65, 0.002)), ('sim', (1.7, 0.015))]:
            for mode in ['limit', 'cmd']:
                cts = [dict(p=p, n=n, mu=mu, mu_t=mut, Nmax=caps[mode][dn]) for dn, (p, n) in digs]
                src = max_scale(cts, pref, gravity_target(m, com, pref, gsrc))[0]
                turn = min(max_scale(cts, pref, gravity_target(m, com, pref, g))[0] for g in gturn)
                row['%s_%s' % (fric, mode)] = dict(src=round(src, 3), turn=round(turn, 3),
                                                   turn_inertial=round(turn/INERTIAL, 3))
        rows.append(row)
for r in rows:
    print(r['kind'], r['x'], r['dist_com_m'], r['digits'], r['span_m'], 'SINGLE_WALL' if r['single_wall'] else 'two-wall',
          ' '.join('%s_%s=%.2f/%.2f' % (f, md, r['%s_%s' % (f, md)]['turn'], r['%s_%s' % (f, md)]['turn_inertial'])
                   for f in ['spec', 'sim'] for md in ['limit', 'cmd']), flush=True)
print('skipped grasp sites:', len(skips)); print(skips)
json.dump(dict(caps_N={k: {d: round(v, 2) for d, v in c.items()} for k, c in caps.items()}, rows=rows, skipped=skips,
               note='lambda values are upper bounds (no finger torque polytope); single_wall rows are not candidates; consumers must filter on single_wall'),
          open('near_com_lp.json', 'w'), indent=1)
