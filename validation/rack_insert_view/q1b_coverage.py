"""Question 1 correction (simulation only): coverage of the 18 destination openings from the approved layout
(site target_cellNN_mouth in the release model, read only). Empty rack: rack and floor geoms are the only occluders.
An opening is covered when at least 50 percent of its probe points (3x3 on the mouth plane inset 15 mm and 3x3 at
0.10 m depth) are in frame and have a clear line of sight. Candidates: the three fixed mounts from q1 and a grid of
outside-rack positions (front distance, column, height) at two fields of view (42 and 20 deg vertical).
Greedy set cover gives the number of cameras needed. argv[1] = output JSON path.
"""
import json, sys
import numpy as np
import mujoco as mj
import scene as S
import render as R

OUT = sys.argv[1]
sc = S.Scene()
m, d = sc.m, sc.d
mj.mj_forward(m, d)                         # kinematics: rack geoms are positioned only after this
mask = np.array([1, 0, 0, 0, 0, 0], np.uint8)
openings = []
for k in range(1, 19):
    sid = m.site('target_cell%02d_mouth' % k).id
    p = m.site_pos[sid].copy()
    h = m.site_size[sid].copy()
    openings.append((p, h))
ys = [p[1] for p, h in openings]
print('openings y range', min(ys), max(ys), 'count', len(openings))


def probes(p, h):
    pts = []
    for x in (p[0], 0.10):
        for dy in (-h[1] + 0.015, 0, h[1] - 0.015):
            for dz in (-h[2] + 0.015, 0, h[2] - 0.015):
                pts.append([x, p[1] + dy, p[2] + dz])
    return np.array(pts)


def visible_share(C, f, pts):
    Ci = np.linalg.inv(C)
    pc = pts @ Ci[:3, :3].T + Ci[:3, 3]
    z = -pc[:, 2]
    u = f * pc[:, 0] / np.maximum(z, 1e-9) + R.W / 2.
    v = -f * pc[:, 1] / np.maximum(z, 1e-9) + R.H / 2.
    inf = (z > 0) & (u >= 0) & (u < R.W) & (v >= 0) & (v < R.H)
    vis = 0
    for k in range(len(pts)):
        if not inf[k]:
            continue
        dvec = pts[k] - C[:3, 3]; dist = np.linalg.norm(dvec); uu = dvec / dist
        gid = np.array([[-1]], np.int32); dd = np.zeros((1, 1))
        mj.mj_multiRay(m, d, np.ascontiguousarray(C[:3, 3].reshape(3, 1)), np.ascontiguousarray(uu.reshape(-1, 1)),
                       mask, True, -1, gid, dd, None, 1, R.CUTOFF)
        if gid[0, 0] < 0 or dd[0, 0] >= dist - 0.006:
            vis += 1
    return vis / len(pts)


def covered_set(C, f):
    cov = []
    for j, (p, h) in enumerate(openings):
        s = visible_share(C, f, probes(p, h))
        cov.append(s >= 0.5)
    return cov


def fov_f(fovy_deg):
    return (R.H / 2.) / np.tan(np.radians(fovy_deg / 2.))


result = dict(layout_source='release model site target_cellNN_mouth (read only)', fixed={}, candidates={})
F42, F20 = fov_f(42.0), fov_f(20.0)
fixed = {'M1_header': ((-0.06, -0.2475, 1.36), (0.25, -0.2475, 1.17)),
         'M2_post': ((-0.06, -0.10, 1.17), (0.25, -0.2475, 1.17)),
         'M3_sill': ((-0.06, -0.2475, 0.98), (0.25, -0.2475, 1.17))}
for name, (cam, aim) in fixed.items():
    C = R.look_at(cam, aim)
    cov = covered_set(C, F42)
    result['fixed'][name] = dict(covered=int(sum(cov)), openings=[k + 1 for k, c in enumerate(cov) if c])
    print(name, 'covers', sum(cov), [k + 1 for k, c in enumerate(cov) if c], flush=True)

# outside-rack candidates: each column centre, several front distances and heights; aim at the column centre
col_y = sorted(set(round(float(p[1]), 4) for p, h in openings))
cands = []
for dx in (-0.1, -0.3, -0.6, -1.0):
    for yc in col_y:
        for zc in (0.7, 1.0, 1.17):
            cands.append((dx, yc, zc))
for fovname, f, fovy in (('fov42', F42, 42.0), ('fov20', F20, 20.0)):
    sets = {}
    for dx, yc, zc in cands:
        C = R.look_at((dx, yc, zc), (0.25, yc, 1.0))
        sets[(dx, yc, zc)] = covered_set(C, f)
    best_single = max(sets.items(), key=lambda kv: sum(kv[1]))
    # greedy set cover
    rem = set(range(18)); chosen = []
    while rem:
        k, s = max(sets.items(), key=lambda kv: len(rem & {j for j, c in enumerate(kv[1]) if c}))
        gain = rem & {j for j, c in enumerate(s) if c}
        if not gain:
            break
        chosen.append(dict(cam=k, covers=sorted(j + 1 for j in gain)))
        rem -= gain
    result['candidates'][fovname] = dict(best_single=dict(cam=best_single[0], covers=sum(best_single[1])),
                                         greedy_cover=chosen, uncovered=sorted(j + 1 for j in rem))
    print(fovname, 'best single covers', sum(best_single[1]), best_single[0], 'greedy cameras', len(chosen),
          'uncovered', sorted(j + 1 for j in rem), flush=True)
json.dump(result, open(OUT, 'w'), indent=1, default=lambda o: o.tolist() if hasattr(o, 'tolist') else str(o))
