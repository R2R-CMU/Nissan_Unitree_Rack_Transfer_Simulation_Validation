"""Convex decomposition of the Nissan trim (study/trim_s1.00/visual.stl, 1.0 scale) with CoACD.

For N in (8, 16, 32): coacd.run_coacd(max_convex_hull=N, max_ch_vertex=64). CoACD is installed
into meshspike/_deps (pip target, coacd 1.0.14). Writes hulls_N{N}.json (hull vertex lists, 1.0 scale)
and hulls_stats.json (piece count, vertex counts before/after the 64-vertex cap, hull volume, watertightness,
and a 10k-point Monte Carlo check of the hull union against the visual mesh).
Run with /home/r2r/.local/share/r2r-grasp-lib/venv/bin/python (trimesh, scipy; coacd via _deps).
"""
import json, os, sys, time
sys.path.append(os.path.join(os.path.dirname(os.path.abspath(__file__)), '_deps'))
import numpy as np, trimesh, coacd
from scipy.spatial import ConvexHull

HERE = os.path.dirname(os.path.abspath(__file__))
SRC = '/home/r2r/.local/share/r2r-grasp-lib/study/trim_s1.00/visual.stl'


def coverage(mesh, hulls, n=10000, seed=0):
    rng = np.random.default_rng(seed)
    lo, hi = mesh.bounds
    P = rng.uniform(lo, hi, (n, 3))
    box = float(np.prod(hi - lo))
    inv = mesh.contains(P)
    inc = np.zeros(n, bool)
    for pts in hulls:
        hl, hh = pts.min(0), pts.max(0)
        s = np.where(np.all((P >= hl) & (P <= hh), axis=1))[0]
        if len(s) == 0:
            continue
        E = ConvexHull(pts).equations
        ok = np.all(P[s] @ E[:, :3].T + E[:, 3] <= 1e-9, axis=1)
        inc[s[ok]] = True
    return dict(mc_points=n, collider_outside_visual_cm3=round(box * (inc & ~inv).mean() * 1e6, 1),
                visual_not_covered_cm3=round(box * (inv & ~inc).mean() * 1e6, 1))


def main():
    mesh = trimesh.load(SRC)
    if mesh.volume < 0:
        mesh.invert()
    stats = dict(source=SRC, visual_verts=len(mesh.vertices), visual_faces=len(mesh.faces),
                 visual_watertight=bool(mesh.is_watertight), visual_cm3=round(mesh.volume * 1e6, 1),
                 extents_m=mesh.extents.round(4).tolist(), runs={})
    cm = coacd.Mesh(np.asarray(mesh.vertices, float), np.asarray(mesh.faces, np.int32))
    for n in (8, 16, 32):
        t0 = time.time()
        parts = coacd.run_coacd(cm, threshold=0.05, max_convex_hull=n, max_ch_vertex=64, seed=0)
        hulls = []
        raw_verts = []
        for v, f in parts:
            v = np.asarray(v, float)
            h = ConvexHull(v)
            hv = v[h.vertices]
            raw_verts.append(len(hv))
            hulls.append(hv)
        st = dict(pieces=len(hulls), total_hull_verts=int(sum(len(h) for h in hulls)),
                  max_verts_per_hull=int(max(len(h) for h in hulls)),
                  sum_hull_volume_cm3=round(sum(ConvexHull(h).volume for h in hulls) * 1e6, 1),
                  seconds=round(time.time() - t0, 1))
        st.update(coverage(mesh, hulls))
        stats['runs'][n] = st
        with open(os.path.join(HERE, f'hulls_N{n}.json'), 'w') as f:
            json.dump({'pieces': [h.tolist() for h in hulls]}, f)
        print(n, st, flush=True)
    with open(os.path.join(HERE, 'hulls_stats.json'), 'w') as f:
        json.dump(stats, f, indent=1)


if __name__ == '__main__':
    main()
