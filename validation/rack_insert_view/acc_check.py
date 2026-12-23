"""Acceptance check before the counted run (simulation only, no sensor noise, true camera).
For each camera and two lead depths: (a) true start: drift of the estimate; (b) 5 mm / 2 deg wrong start (about
the part origin): converged to under 1 mm, or refused; (c) 8 mm planted translation error: must be refused.
argv: camera (sill|outside)"""
import sys
cam = sys.argv[1]
sys.argv = ['q2_run.py', cam, 'real', '0', '0', '/dev/null']
sys.path.insert(0, '.')
import numpy as np
from scipy.spatial.transform import Rotation as Rot
import q2_run as Q, fit as F

samples = Q.pick_samples()
rng = np.random.default_rng(7)
for lead_tgt, i in zip(Q.CASES_LEAD, samples):
    if lead_tgt not in (0.05, 0.10):
        continue
    imgs, z_bg, Tw = Q.render_case(i)
    z_true = imgs['true']
    T_true = Q.sc.part_T(i)
    C = Q.C_true
    def run(T0, label):
        out = F.fit(z_true, z_bg, C, T0, Q.Vp, Q.Np, C[:3, 3], Q.far_pt)
        if out['T'] is None:
            print(f'  {label}: refused ({out["reason"]})'); return
        Te = out['T']
        drift = 1e3 * np.linalg.norm(Te[:3, 3] - T_true[:3, 3])
        far = 1e3 * np.linalg.norm(Te[:3, :3] @ Q.far_pt + Te[:3, 3] - T_true[:3, :3] @ Q.far_pt - T_true[:3, 3])
        print(f'  {label}: accepted={out["ok"]} ({out["reason"]}) origin err {drift:.3f} mm far err {far:.3f} mm '
              f'support {out["stats"].get("support", 0):.3f} free {out["stats"].get("free_space", 0):.3f}')
    print(f'camera {cam} lead {Q.lead_x_of(i):.3f} sample {i}')
    run(T_true.copy(), 'true start')
    for trial in range(3):
        d = rng.normal(size=3); d /= np.linalg.norm(d)
        T0 = T_true.copy(); T0[:3, 3] += 5e-3 * d
        a = rng.normal(size=3); a /= np.linalg.norm(a)
        Rr = Rot.from_rotvec(np.radians(2.0) * a).as_matrix()
        p = T_true[:3, 3]
        Tr = np.eye(4); Tr[:3, :3] = Rr; Tr[:3, 3] = p - Rr @ p
        T0 = Tr @ T0
        run(T0, f'5 mm/2 deg wrong start #{trial}')
    for trial in range(2):
        d = rng.normal(size=3); d /= np.linalg.norm(d)
        T0 = T_true.copy(); T0[:3, 3] += 8e-3 * d
        run(T0, f'8 mm planted start #{trial}')
