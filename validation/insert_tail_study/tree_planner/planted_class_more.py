"""Second attempt for classes with no overlap in planted_class.py: rack shifted in 26 directions up to 0.5 m; arm random
search over the full joint ranges (clipped to limits). Reports the first negative with checker and independent minima."""
import sys, json, itertools, numpy as np
sys.argv = ['x', 'joined_k18s1_e4.npz']
import planted_class as PC
from plan_tree import *
RACK = PC.RACK; P = PC.P; LAST = PC.LAST; chk = PC.chk
res = {}
def rack_dirs(kx):
    dirs = [np.array(d, float) / np.linalg.norm(d) for d in itertools.product([-1, 0, 1], repeat=3) if any(d)]
    orig = M2.body_pos[RACK].copy()
    for d in dirs:
        for s in np.arange(0.0, 0.5, 0.002):
            M2.body_pos[RACK] = orig + d * s; mj.mj_kinematics(M2, D2)
            chk.set_state(P[LAST])
            (m, pair), n = PC.class_min_list('rack', kx)
            if m < 0:
                ind = PC.independent_min('rack', kx)
                M2.body_pos[RACK] = orig; mj.mj_kinematics(M2, D2)
                return dict(dir=np.round(d, 3).tolist(), shift_mm=round(s * 1e3, 1), checker_min_mm=round(m * 1e3, 3),
                            independent_min_mm=round(ind * 1e3, 3), pair=pair)
    M2.body_pos[RACK] = orig; mj.mj_kinematics(M2, D2)
    return None
def arm_full(kx, kb, n=6000, seed=1):
    rng = np.random.default_rng(seed); lo = pl.arm.ranges[0] + JM; hi = pl.arm.ranges[1] - JM
    for it in range(n):
        q = P[LAST].copy(); q[:7] = rng.uniform(lo, hi)
        chk.set_state(q)
        (m, pair), nn = PC.class_min_list(kx, kb)
        if m < 0:
            ind = PC.independent_min(kx, kb)
            return dict(iter=it, checker_min_mm=round(m * 1e3, 3), independent_min_mm=round(ind * 1e3, 3), pair=pair, q_arm=np.round(q[:7], 3).tolist())
    return None
res['rack|elbow_rackshift'] = rack_dirs('elbow')
res['rack|rsh_rackshift'] = rack_dirs('rsh')
res['rack|elbow_armfull'] = arm_full('elbow', 'rack')
res['rack|rsh_armfull'] = arm_full('rsh', 'rack')
res['body|wrist_armfull'] = arm_full('wrist', 'body')
print(json.dumps(res, indent=1, default=str), flush=True)
