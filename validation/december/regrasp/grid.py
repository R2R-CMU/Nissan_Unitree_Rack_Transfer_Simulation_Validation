"""Stage 2b: synthetic grasp grid along each part's length (pinch across Y or Z, cradle from below) using the
same wrench LP. Contact points/normals come from ray casts on the visual STL. Digit force limits: Nmax from the
library candidates' joint torque polytopes (normal direction only); friction/torsion as in wlp.py."""
import json, numpy as np, trimesh
import capacity as C
from wlp import max_scale, gravity_target, G
from static_check import _ray_hits  # brute-force MT ray test (numpy)

APERTURE = 0.180   # thumb-index pad centre separation limit from FK sampling (capacity.json)
PADR = 0.0125

def hit_first(tri, fnorm, origin, d):
    h = _ray_hits(tri, origin, d)
    if not h:
        return None
    t, i = min(h, key=lambda x: x[0])
    p = origin + t*d
    n = -fnorm[i]
    if n @ d < 0:
        n = -n
    return p, n

def caps_for(part_id):
    L = json.load(open(C.LIB % part_id))
    PADS = json.load(open('hand_pads.json'))[part_id]
    rows = [dict(cand=c, pads=r['pads']) for c, r in zip(L['candidates'], PADS)]
    return {mode: C.lib_normal_caps(rows, mode) for mode in ['limit', 'cmd']}

def contacts_grid(kind, mesh, pt, dirs):
    pass

def run(part_id):
    part = C.PARTS[part_id]; com = np.array(part['com_m']); m = part['mass_kg']
    L_len = part['size_m'][0]
    mesh = trimesh.load(C.ROOT + '/parts/%s/visual.stl' % part_id, force='mesh')
    tri = mesh.triangles; fn = mesh.face_normals
    caps = caps_for(part_id)
    Rs = C.quat2mat(C.SRC_Q[part_id])
    gsrc = Rs.T @ np.array([0, 0, -G])
    gturn = [(C.Ry(th) @ Rs).T @ np.array([0, 0, -G]) for th in np.linspace(-1.45, 1.45, 15)]
    res = []
    xs = np.arange(-L_len/2 + 0.03, L_len/2 - 0.03 + 1e-9, 0.02)
    for x in xs:
        for kind in ['pinchY', 'pinchZ', 'cradleZ']:
            if kind == 'pinchY':
                a = hit_first(tri, fn, np.array([x, com[1]-0.5, com[2]]), np.array([0, 1., 0]))
                b = hit_first(tri, fn, np.array([x, com[1]+0.5, com[2]]), np.array([0, -1., 0]))
                if a is None or b is None or np.linalg.norm(a[0]-b[0]) > APERTURE: continue
                digs = [('thumb', a), ('index', b)]
            elif kind == 'pinchZ':
                a = hit_first(tri, fn, np.array([x, com[1], com[2]-0.5]), np.array([0, 0, 1.]))
                b = hit_first(tri, fn, np.array([x, com[1], com[2]+0.5]), np.array([0, 0, -1.]))
                if a is None or b is None or np.linalg.norm(a[0]-b[0]) > APERTURE: continue
                digs = [('thumb', a), ('index', b)]
            else:  # cradle: thumb on top, index and middle from below either side of x
                top = hit_first(tri, fn, np.array([x, com[1], com[2]+0.5]), np.array([0, 0, -1.]))
                b1 = hit_first(tri, fn, np.array([x-0.03, com[1], com[2]-0.5]), np.array([0, 0, 1.]))
                b2 = hit_first(tri, fn, np.array([x+0.03, com[1], com[2]-0.5]), np.array([0, 0, 1.]))
                if top is None or b1 is None or b2 is None: continue
                if np.linalg.norm(top[0]-b1[0]) > APERTURE or np.linalg.norm(top[0]-b2[0]) > APERTURE: continue
                digs = [('thumb', top), ('index', b1), ('middle', b2)]
            pref = np.mean([d_[1][0] for d_ in digs], axis=0)
            row = dict(kind=kind, x=round(float(x), 3), dist_com_m=round(float(abs(x - com[0])), 3), p_ref=np.round(pref, 4).tolist(),
                       digits=[d_[0] for d_ in digs], span_m=round(float(max(np.linalg.norm(d_[1][0]-e[1][0]) for d_ in digs for e in digs)), 3))
            for fric, (mu, mut) in [('sim', (1.7, 0.015)), ('spec', (0.65, 0.002))]:
                for mode in ['limit', 'cmd']:
                    if fric == 'spec' and mode == 'limit':
                        continue
                    cts = []
                    for (dname, (p, n)) in digs:
                        cts.append(dict(p=p, n=n, mu=mu, mu_t=mut, Nmax=caps[mode][dname]))
                    lam_src = max_scale(cts, pref, gravity_target(m, com, pref, gsrc))[0]
                    lam_turn = min(max_scale(cts, pref, gravity_target(m, com, pref, g))[0] for g in gturn)
                    row['%s_%s' % (fric, mode)] = dict(src=round(lam_src, 3), turn_min=round(lam_turn, 3))
            res.append(row)
    return res, caps

if __name__ == '__main__':
    out = {}
    for pid in ['part1', 'part2', 'part3']:
        rows, caps = run(pid)
        out[pid] = dict(caps_N=caps, grid=rows)
        print(pid, 'Nmax caps', {k: {d: round(v, 1) for d, v in c.items()} for k, c in caps.items()}, 'grid points', len(rows), flush=True)
        for r in rows[::3]:
            print('  ', r['kind'], 'x', r['x'], 'dCOM', r['dist_com_m'], 'digits', r['digits'],
                  'sim/limit src %.2f turn %.2f' % (r['sim_limit']['src'], r['sim_limit']['turn_min']),
                  '| sim/cmd src %.2f turn %.2f' % (r['sim_cmd']['src'], r['sim_cmd']['turn_min']),
                  '| spec/cmd turn %.2f' % (r['spec_cmd']['turn_min']), flush=True)
    json.dump(out, open('grid.json', 'w'), indent=1)
