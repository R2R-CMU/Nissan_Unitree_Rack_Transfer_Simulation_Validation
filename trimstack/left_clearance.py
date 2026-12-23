"""Offline clearance of the left arm to the rest of the robot (and the part) along a recorded trajectory.

usage: python -B -I trimstack/left_clearance.py RUN_FOLDER [STRIDE] [ROW_FROM ROW_TO]
Reads trajectory.npz (qpos of the run) and scene.xml of the run folder. Per sampled row: the smallest distance (mm)
between any left-arm geom and any geom of a non-adjacent body other than the part; the part distance is reported
separately. Read-only: nothing is written except to stdout.
"""
import json
import sys
from pathlib import Path

import mujoco as mj
import numpy as np

REPO = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(REPO))
from trimstack.left_rest import left_arm_ids  # noqa: E402


def main(argv):
    folder = Path(argv[0])
    stride = int(argv[1]) if len(argv) > 1 else 10
    lo, hi = (int(argv[2]), int(argv[3])) if len(argv) > 3 else (0, None)
    from trimstack.engine import model
    m = model((folder / 'scene.xml').read_text())
    d = mj.MjData(m)
    traj = np.load(folder / 'trajectory.npz')
    q, t = traj['qpos'], traj['time']
    arm = set(left_arm_ids(m))
    part_bodies = {b for b in range(m.nbody) if 'part' in (m.body(b).name or '')}

    def adjacent(a, b):
        return a == b or m.body_parentid[a] == b or m.body_parentid[b] == a
    arm_geoms = [g for g in range(m.ngeom) if int(m.geom_bodyid[g]) in arm]
    other = [g for g in range(m.ngeom) if int(m.geom_bodyid[g]) not in arm]
    out = []
    for k in range(lo, len(q) if hi is None else min(hi, len(q)), stride):
        d.qpos[:] = q[k][:m.nq]
        mj.mj_forward(m, d)
        best, who, best_part = 1e9, None, 1e9
        for g1 in arm_geoms:
            b1 = int(m.geom_bodyid[g1])
            for g2 in other:
                b2 = int(m.geom_bodyid[g2])
                if adjacent(b1, b2):
                    continue
                v = mj.mj_geomDistance(m, d, g1, g2, 0.05, np.zeros(6)) * 1e3
                if b2 in part_bodies:
                    best_part = min(best_part, v)
                elif v < best:
                    best, who = v, (m.body(b1).name, m.body(b2).name)
        out.append(dict(row=int(k), t=round(float(t[k]), 3), min_mm=round(float(best), 2), pair=who,
                        min_part_mm=round(float(best_part), 2)))
    worst = min(out, key=lambda r: r['min_mm'])
    print(json.dumps(dict(folder=folder.name, rows=len(out), worst=worst), indent=1))
    return 0


if __name__ == '__main__':
    sys.exit(main(sys.argv[1:]))
