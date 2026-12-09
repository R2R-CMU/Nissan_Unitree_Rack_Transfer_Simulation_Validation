"""List source/target cart geoms (world AABB centre and half sizes) near a point, at the first enter tick.

Usage: python -I -B rack_geoms.py <run_dir> <x,y,z> [radius]
"""
import os, sys, json
import numpy as np
import mujoco
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from replay_contacts import load, body_name, geom_name


def run(run_dir, pt, radius=0.12):
    m, tr = load(run_dir)
    d = mujoco.MjData(m)
    idx = np.where(tr['phase'] == 'enter')[0]
    k = idx[0]
    d.qpos[:] = tr['qpos'][k]; d.qvel[:] = 0
    mujoco.mj_forward(m, d)
    out = []
    for g in range(m.ngeom):
        b = body_name(m, g)
        if b not in ('source_cart',):
            continue
        p = d.geom_xpos[g]
        if np.linalg.norm(p - pt) <= radius:
            out.append(dict(geom=geom_name(m, g), type=int(m.geom_type[g]), centre=[round(float(v), 3) for v in p],
                            size=[round(float(v), 3) for v in m.geom_size[g]], dist=round(float(np.linalg.norm(p - pt)), 3)))
    return sorted(out, key=lambda x: x['dist'])


if __name__ == '__main__':
    pt = np.array([float(v) for v in sys.argv[2].split(',')])
    print(json.dumps(run(sys.argv[1], pt, float(sys.argv[3]) if len(sys.argv) > 3 else 0.12), indent=0)[:3000])
