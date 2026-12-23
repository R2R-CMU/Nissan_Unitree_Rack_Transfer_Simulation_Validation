"""Depth noise, mount error and start draws (simulation only). The stereo model is the one of
inhand_raised_study.py (commit 919c08961), adapted to f = F_PX and baseline 0.07 m (as in the earlier step 2).
Mount error: independent normal per axis, sigma in mm and deg (the convention of the earlier step 2).
"""
import numpy as np
from scipy.spatial.transform import Rotation as Rot
import render as R

BASE_M, DISP_PX, FLOOR_M, DROP, EDGE_M = 0.07, 0.08, 0.0006, 0.05, 0.02
CHI3_P95 = 2.7955      # p95 of the norm of a 3-d standard normal vector


def stereo_noise(depth, rng):
    z = depth.astype(np.float64)
    sig = np.sqrt(FLOOR_M ** 2 + (z ** 2 * DISP_PX / (R.F_PX * BASE_M)) ** 2)
    out = z + rng.normal(0., 1., z.shape) * sig
    edge = np.zeros(z.shape, bool)
    sh = ((0, 1), (1, 0), (0, -1), (-1, 0))
    for dv, du in sh:
        edge |= np.abs(z - np.roll(z, (dv, du), axis=(0, 1))) > EDGE_M
    dil = edge.copy()
    for dv, du in sh:
        dil |= np.roll(edge, (dv, du), axis=(0, 1))
    out[dil] = 0.
    out[rng.random(z.shape) < DROP] = 0.
    out[out < 0.] = 0.
    return out


def mount_error(rng, sig_t_mm, sig_r_deg, C):
    """Calibrated camera pose: rotation error about the camera centre (per-axis normal, deg) and translation error
    (per-axis normal, mm). Returns a camera-to-world 4x4."""
    t = rng.normal(size=3) * sig_t_mm * 1e-3
    r = np.radians(rng.normal(size=3) * sig_r_deg)
    Rerr = Rot.from_rotvec(r).as_matrix()
    out = np.eye(4)
    out[:3, :3] = Rerr @ C[:3, :3]
    out[:3, 3] = C[:3, 3] + t
    return out


def start_error(rng, T_true, sig_t_mm=3.0 / CHI3_P95, sig_r_deg=1.2 / CHI3_P95):
    """Translation (3-d normal, p95 of norm 3 mm) and rotation (rotvec normal, p95 angle 1.2 deg) about the
    part origin. The turn about the grip is applied separately by the caller."""
    d = np.zeros(6)
    d[:3] = rng.normal(size=3) * sig_t_mm * 1e-3
    d[3:] = np.radians(rng.normal(size=3) * sig_r_deg)
    Rr = Rot.from_rotvec(d[3:]).as_matrix()
    p = T_true[:3, 3]
    Tm = np.eye(4); Tm[:3, :3] = Rr; Tm[:3, 3] = p - Rr @ p + d[:3]
    return Tm @ T_true
