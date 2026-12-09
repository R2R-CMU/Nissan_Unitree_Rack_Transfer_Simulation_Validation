"""At sampled enter ticks: grasp_center and part pose, index/middle finger geom positions, contact normal forces.

Usage: python -I -B finger_geom.py <run_dir> <n_samples>
"""
import os, sys, json
import numpy as np
import mujoco
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from replay_contacts import load, body_name, is_robot, geom_name


def run(run_dir, n=6):
    m, tr = load(run_dir)
    d = mujoco.MjData(m)
    idx = np.where(tr['phase'] == 'enter')[0]
    ks = idx[np.linspace(0, len(idx) - 1, n).astype(int)]
    part = str(tr['active_part'][ks[0]])
    site = m.site('grasp_center').id
    out = []
    for k in ks:
        d.qpos[:] = tr['qpos'][k]; d.qvel[:] = 0
        mujoco.mj_forward(m, d)
        rec = dict(tick=int(k), t=round(float(tr['time'][k]), 2), base=[round(float(v), 3) for v in tr['qpos'][k][:3]],
                   grasp_center=[round(float(v), 4) for v in d.site_xpos[site]],
                   part_origin=[round(float(v), 4) for v in d.xpos[m.body(part).id]])
        forces = []
        for i in range(d.ncon):
            c = d.contact[i]
            b1, b2 = body_name(m, c.geom1), body_name(m, c.geom2)
            if is_robot(b1) == is_robot(b2):
                continue
            if 'floor' in (geom_name(m, c.geom1), geom_name(m, c.geom2)):
                continue
            f = np.zeros(6)
            mujoco.mj_contactForce(m, d, i, f)
            rb = b1 if is_robot(b1) else b2
            forces.append(dict(robot=rb, geom=geom_name(m, c.geom1 if is_robot(b1) else c.geom2),
                               other=b2 if is_robot(b1) else b1, other_geom=geom_name(m, c.geom2 if is_robot(b1) else c.geom1),
                               dist=round(float(c.dist), 4), fn_N=round(float(abs(f[0])), 3)))
        rec['contacts'] = sorted(forces, key=lambda x: -x['fn_N'])[:6]
        out.append(rec)
    return out


if __name__ == '__main__':
    print(json.dumps(run(sys.argv[1], int(sys.argv[2]) if len(sys.argv) > 2 else 6), indent=0))
