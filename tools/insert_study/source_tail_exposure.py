"""Geometry-only (no physics): is the trailing tail tab of part1 at a source pick stance exposed to the hand?
For each source slot, compile the source scene (part1 in that slot, as scene.json places it), find the part's trailing
end (min world x, CAD x -226 mm end; ROT_X_90 maps CAD x to world x), take the tail-tab vertices (within 15 mm of that
end, i.e. CAD x <= -211 mm), and cast rays from them in +-x, +-y, +-z against the source rack (the part excluded).
Reports the first-hit distance per direction (min over tail points) and the number of directions with >= 20 mm free.
Usage: python -B tools/insert_study/source_tail_exposure.py S15 S13 (needs TRIM_ROOT, MUJOCO_GL=egl, PYTHONPATH)."""
import sys, json
import numpy as np, mujoco as mj
from trimstack.engine import scene_for, model
from trimstack.job import ROOT

TAIL_MM = 15.0
DIRS = {'+x': [1, 0, 0], '-x': [-1, 0, 0], '+y': [0, 1, 0], '-y': [0, -1, 0], '+z': [0, 0, 1], '-z': [0, 0, -1]}
out = []
for slot in sys.argv[1:] or ['S15']:
    m = model(scene_for(slot, 'standard', True, ROOT))
    d = mj.MjData(m)
    mj.mj_forward(m, d)
    pid = m.body('part_' + slot).id      # BENCH_PART convention: body part_<slot>
    pname = m.body(pid).name
    pg = [g for g in range(m.ngeom) if m.geom_bodyid[g] == pid and m.geom_contype[g]]
    V = []
    for g in pg:
        mid = m.geom_dataid[g]
        if mid < 0:
            continue
        vv = m.mesh_vert[m.mesh_vertadr[mid]:m.mesh_vertadr[mid] + m.mesh_vertnum[mid]]
        V.append(vv @ d.geom_xmat[g].reshape(3, 3).T + d.geom_xpos[g])
    W = np.concatenate(V)
    xmin = W[:, 0].min()
    tail = W[W[:, 0] <= xmin + TAIL_MM * 1e-3]
    rec = dict(slot=slot, part_body=pname, part_is_part1=bool(m.body('part_' + slot).id >= 0), tail_points=int(len(tail)),
               part_x_min_m=round(float(xmin), 4), part_x_max_m=round(float(W[:, 0].max()), 4),
               tail_centre_world_m=np.round(tail.mean(0), 4).tolist(), tail_y_range_mm=[round(1e3 * float(tail[:, 1].min()), 1), round(1e3 * float(tail[:, 1].max()), 1)],
               tail_z_range_mm=[round(1e3 * float(tail[:, 2].min()), 1), round(1e3 * float(tail[:, 2].max()), 1)])
    free = {}
    geomid = np.zeros(1, dtype=np.int32)
    for name, dv in DIRS.items():
        best = 1e9
        for p in tail[::max(1, len(tail) // 40)]:
            dist = mj.mj_ray(m, d, p, np.array(dv, float), None, 1, pid, geomid)
            if dist >= 0:
                best = min(best, dist)
            else:
                best = 1e9 if best == 1e9 else best
        free[name] = None if best == 1e9 else round(1e3 * best, 1)
    rec['first_hit_mm_min_over_tail'] = free
    rec['directions_with_20mm_free'] = [k for k, v in free.items() if v is None or v >= 20.0]
    out.append(rec)
    print(json.dumps(rec), flush=True)
