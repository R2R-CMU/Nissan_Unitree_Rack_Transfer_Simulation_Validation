"""Dense scan of robot-vs-rack/part contacts over the enter phase (mj_forward on recorded qpos, no dynamics).

Usage: python -I -B scan_enter.py <run_dir> [step]   prints one JSON line: per (robot body, other body) the number of
sampled enter ticks in contact (dist < 5 mm), first/last time, and minimum distance.
"""
import os, sys, json
import numpy as np
import mujoco
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from replay_contacts import load, body_name, is_robot, is_rack, is_part, geom_name


def scan(run_dir, step=10, cut=0.005):
    m, tr = load(run_dir)
    d = mujoco.MjData(m)
    idx = np.where(tr['phase'] == 'enter')[0]
    stats = {}
    for k in idx[::step]:
        d.qpos[:] = tr['qpos'][k]; d.qvel[:] = 0
        mujoco.mj_forward(m, d)
        seen = set()
        for i in range(d.ncon):
            c = d.contact[i]
            if c.dist > cut:
                continue
            b1, b2 = body_name(m, c.geom1), body_name(m, c.geom2)
            if is_robot(b1) and not is_robot(b2):
                r, o, og = b1, b2, geom_name(m, c.geom2)
            elif is_robot(b2) and not is_robot(b1):
                r, o, og = b2, b1, geom_name(m, c.geom1)
            else:
                continue
            if not (is_rack(o) or is_part(o)) or o == 'world' and og == 'floor':
                continue
            key = f'{r}|{o}|{og}'
            s = stats.setdefault(key, dict(n=0, first=None, last=None, min_dist=1e9))
            if key not in seen:
                seen.add(key); s['n'] += 1
                t = float(tr['time'][k])
                s['first'] = t if s['first'] is None else s['first']; s['last'] = t
            s['min_dist'] = min(s['min_dist'], float(c.dist))
    out = {k: dict(v, first=round(v['first'], 2), last=round(v['last'], 2), min_dist=round(v['min_dist'], 4))
           for k, v in sorted(stats.items(), key=lambda kv: -kv[1]['n'])}
    return dict(run=os.path.basename(run_dir), enter_samples=len(idx[::step]), contacts=out)


if __name__ == '__main__':
    step = int(sys.argv[2]) if len(sys.argv) > 2 else 10
    print(json.dumps(scan(sys.argv[1], step)))
