"""Depth noise, camera mount error and start-pose draws (simulation only; used by the evaluation, not the estimator).

Stereo model as in the earlier rack-insert study (validation/rack_insert_view/noise.py): floor 0.6 mm, disparity
0.08 px at baseline 0.07 m, 5 percent dropout, 20 mm edge dilation (zeroed, no return).
Mount error: rotation about the camera centre and translation, each axis independently normal.
Start error: translation with p95 norm 3 mm, rotation vector with p95 angle 1.2 deg (normal per axis).
"""
import numpy as np
from scipy.spatial.transform import Rotation as Rot

import cam

BASE_M, DISP_PX, FLOOR_M, DROP, EDGE_M = 0.07, 0.08, 0.0006, 0.05, 0.02
CHI3_P95 = 2.7955      # p95 of the norm of a 3-d standard normal


def stereo_noise(depth, rng):
    z = depth.astype(np.float64)
    sig = np.sqrt(FLOOR_M ** 2 + (z ** 2 * DISP_PX / (cam.F * BASE_M)) ** 2)
    out = z + rng.normal(0.0, 1.0, z.shape) * sig
    edge = np.zeros(z.shape, bool)
    sh = ((0, 1), (1, 0), (0, -1), (-1, 0))
    for dv, du in sh:
        edge |= np.abs(z - np.roll(z, (dv, du), axis=(0, 1))) > EDGE_M
    dil = edge.copy()
    for dv, du in sh:
        dil |= np.roll(edge, (dv, du), axis=(0, 1))
    out[dil] = 0.0
    out[rng.random(z.shape) < DROP] = 0.0
    out[out < 0.0] = 0.0
    return out


def mount_error(rng, sig_t_mm, sig_r_deg, C):
    """Camera pose with a rotation about the camera centre and a translation error (per-axis normal)."""
    t = rng.normal(size=3) * sig_t_mm * 1e-3
    r = np.radians(rng.normal(size=3) * sig_r_deg)
    E = np.eye(4)
    E[:3, :3] = Rot.from_rotvec(r).as_matrix() @ C[:3, :3]
    E[:3, 3] = C[:3, 3] + t
    return E


def start_error(rng, T_true, p95_t_mm=3.0, p95_r_deg=1.2):
    """Start pose for the estimator: a translation and a rotation about the part origin, drawn normal."""
    d_t = rng.normal(size=3) * (p95_t_mm / CHI3_P95) * 1e-3
    d_r = np.radians(rng.normal(size=3) * (p95_r_deg / CHI3_P95))
    Rr = Rot.from_rotvec(d_r).as_matrix()
    p = T_true[:3, 3]
    U = np.eye(4)
    U[:3, :3] = Rr
    U[:3, 3] = p - Rr @ p + d_t
    return U @ T_true
