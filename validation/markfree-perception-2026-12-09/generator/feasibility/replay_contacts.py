"""Replay recorded qpos through mj_forward (no dynamics) and list robot-vs-rack/part contacts and clearances.

Usage (read-only on the run folders):
  python -I -B replay_contacts.py <run_dir> [--ticks a,b,c] [--tmax 0.05]
A run_dir holds scene.xml and trajectory.npz (the onboard run layout).
"""
import os, sys, json
import numpy as np
import mujoco

ROBOT_PREFIX = ('left_', 'right_', 'pelvis', 'torso_link', 'waist_')
RACK_PREFIX = ('source_cart', 'target_cart', 'staging_', 'assembly_hall', 'world')


def is_robot(name):
    return name.startswith(ROBOT_PREFIX)


def is_part(name):
    return name.startswith('part_')


def is_rack(name):
    return name.startswith(RACK_PREFIX)


def body_name(m, g):
    return m.body(m.geom_bodyid[g]).name


def geom_name(m, g):
    return m.geom(g).name or f'geom{g}'


def load(run_dir):
    m = mujoco.MjModel.from_xml_path(os.path.join(run_dir, 'scene.xml'))
    t = np.load(os.path.join(run_dir, 'trajectory.npz'), allow_pickle=True)
    return m, {k: t[k] for k in t.files}


def contacts_at(m, d, qpos, dist_cut=0.01):
    d.qpos[:] = qpos
    d.qvel[:] = 0
    mujoco.mj_forward(m, d)
    out = []
    for i in range(d.ncon):
        c = d.contact[i]
        if c.dist > dist_cut:
            continue
        b1, b2 = body_name(m, c.geom1), body_name(m, c.geom2)
        if not (is_robot(b1) or is_robot(b2)):
            continue
        out.append(dict(robot=b1 if is_robot(b1) else b2, other=b2 if is_robot(b1) else b1,
                        other_geom=geom_name(m, c.geom2 if is_robot(b1) else c.geom1),
                        robot_geom=geom_name(m, c.geom1 if is_robot(b1) else c.geom2),
                        dist=float(c.dist)))
    return out


def clearance_at(m, d, qpos, robot_bodies, other_pred, cut=0.05):
    """Min signed distance from each robot body's geoms to geoms whose body satisfies other_pred."""
    d.qpos[:] = qpos
    d.qvel[:] = 0
    mujoco.mj_forward(m, d)
    res = {}
    fromto = np.zeros(6)
    coll = lambda g: bool(m.geom_contype[g] or m.geom_conaffinity[g])   # collision geoms only (skip visual tags)
    rg = [g for g in range(m.ngeom) if body_name(m, g) in robot_bodies and coll(g)]
    og = [g for g in range(m.ngeom) if other_pred(body_name(m, g)) and body_name(m, g) != 'world' and coll(g)]
    for g1 in rg:
        b = body_name(m, g1)
        for g2 in og:
            dist = mujoco.mj_geomDistance(m, d, g1, g2, cut, fromto)
            if dist < cut:
                key = (b, body_name(m, g2), geom_name(m, g2))
                if key not in res or dist < res[key]['dist']:
                    res[key] = dict(dist=float(dist), robot_geom=geom_name(m, g1))
    return res


if __name__ == '__main__':
    run_dir = sys.argv[1]
    ticks = None
    if '--ticks' in sys.argv:
        ticks = [int(x) for x in sys.argv[sys.argv.index('--ticks') + 1].split(',')]
    m, tr = load(run_dir)
    d = mujoco.MjData(m)
    ph = tr['phase']
    idx = np.where(ph == 'enter')[0]
    if ticks is None:
        ticks = list(idx[::max(1, len(idx) // 6)]) + [idx[-1]] if len(idx) else [0]
    for k in ticks:
        cs = contacts_at(m, d, tr['qpos'][k])
        agg = {}
        for c in cs:
            key = (c['robot'], c['other'], c['other_geom'])
            if key not in agg or c['dist'] < agg[key]['dist']:
                agg[key] = c
        print(json.dumps(dict(tick=int(k), t=round(float(tr['time'][k]), 2), base_x=round(float(tr['qpos'][k][0]), 3),
                              n_contacts=len(cs),
                              pairs=[dict(robot=a, other=b, geom=g, dist=round(v['dist'], 4))
                                     for (a, b, g), v in sorted(agg.items(), key=lambda kv: kv[1]['dist'])][:12])))
