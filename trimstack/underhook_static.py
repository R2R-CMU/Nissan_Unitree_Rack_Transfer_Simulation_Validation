"""Static helpers for the under-grasp frontier (DE cost and seeds), extracted from the reviewed
analysis script. The cost penalises palm and digit contact under 5 mm (part) and any rack contact under
10 mm, with a 1e9 weight so clearance behaves as a hard constraint. Simulation only."""
import numpy as np
from scipy.spatial.transform import Rotation as Rot

MIN_PART, MIN_RACK = 0.005, 0.010


def targets(v, rt, rf, xc, dy):
    sl = v[np.abs(v[:, 0] - xc) <= 0.0021]
    zt = sl[:, 2].max() + rt + 0.003
    zb = sl[:, 2].min() - rf - 0.003
    return np.array([xc, dy, zt]), np.array([xc, dy, zb])

def closed_pose(qo):
    qc = qo.copy(); qc[1:3] -= 0.22; qc[3:5] += 0.25; qc[5:7] += 0.25
    return qc

def pose_of(x):
    return np.r_[x[:3], np.roll(Rot.from_rotvec(x[3:6]).as_quat(), 1)]

def make_cost(F, tt, tu):
    def cost(x):
        h = pose_of(x); qo = np.clip(x[6:13], F.limits[:, 0], F.limits[:, 1])
        F.update(h, qo)
        pads = F.d.geom_xpos[F.curr]
        val = np.sum((pads[0] - tt) ** 2) + min(np.sum((pads[1] - tu) ** 2), np.sum((pads[2] - tu) ** 2))
        a, z = F.hits()
        rk = F.d.contact.dist[(a == 0) & (z != 5)]
        pen_rack = np.sum(np.maximum(0, MIN_RACK - rk) ** 2) if len(rk) else 0.0
        hp = F.d.contact.dist[(a >= 1) & (a <= 4) & (z == 5)]  # palm (1) and digits (2-4)
        pen_open = np.sum(np.maximum(0, MIN_PART - hp) ** 2) if len(hp) else 0.0  # open-pose clearance
        return 1e6 * val + 1e9 * (pen_rack + pen_open)  # clearance is a hard constraint (weight 1e9)
    return cost

def seeds_for(F, cost, bounds_lo, bounds_hi, tt, tu, zmid, xc, dy):
    grp = Rot.create_group("O").as_rotvec()  # 24 orientations
    out = []
    qbase = np.clip(F.qready.copy(), F.limits[:, 0], F.limits[:, 1])
    for rv in grp:
        for dx in (-0.04, 0.0, 0.04):
            for dz in (-0.10, -0.06, -0.02, 0.02, 0.06, 0.10):
                for ddy in (-0.03, 0.0, 0.03):
                    x = np.r_[xc + dx, dy + ddy, zmid + dz, rv, qbase]
                    out.append((cost(x), x))
    out.sort(key=lambda t: t[0])
    return [x for _, x in out[:15]]

