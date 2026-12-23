"""Camera conventions shared by the estimator and the evaluation (simulation only).

Pinhole camera, W x H pixels, vertical field of view FOVY, optical axis along -z of the camera-to-world matrix C
(MuJoCo convention). Pixel (row v, col u) has its centre at continuous coordinates (u + 0.5, v + 0.5); projection
returns continuous coordinates, so a ray through the centre of pixel (v, u) projects back to (u + 0.5, v + 0.5).
Depth is the z distance along the optical axis.
"""
import numpy as np
from scipy.spatial.transform import Rotation as Rot

W, H = 960, 540
FOVY_DEG = 42.0
F = (H / 2.0) / np.tan(np.radians(FOVY_DEG / 2.0))


def cam_dirs_all():
    """Unit ray directions in camera coordinates for all pixels, row-major (H*W, 3)."""
    v, u = np.mgrid[0:H, 0:W]
    return _dirs(u.ravel(), v.ravel())


def _dirs(u, v):
    dc = np.stack([(u + 0.5 - W / 2.0) / F, -(v + 0.5 - H / 2.0) / F, -np.ones(len(u))], 1)
    return dc / np.linalg.norm(dc, axis=1)[:, None]


def pixel_dirs(flat_idx):
    """Unit camera-frame ray directions for flat pixel indices."""
    flat_idx = np.asarray(flat_idx)
    return _dirs((flat_idx % W).astype(float), (flat_idx // W).astype(float))


def backproject(z, flat_idx, C):
    """World points for depths z (metres along the optical axis) at flat pixel indices under camera C."""
    flat_idx = np.asarray(flat_idx)
    u = (flat_idx % W).astype(float)
    v = (flat_idx // W).astype(float)
    x = z * (u + 0.5 - W / 2.0) / F
    y = -z * (v + 0.5 - H / 2.0) / F
    pc = np.stack([x, y, -z], 1)
    return pc @ C[:3, :3].T + C[:3, 3]


def project(C, P):
    """Continuous image coordinates (u, v) and depth z of world points P (N, 3) for camera C."""
    Ci = np.linalg.inv(C)
    pc = P @ Ci[:3, :3].T + Ci[:3, 3]
    z = -pc[:, 2]
    u = F * pc[:, 0] / z + W / 2.0
    v = -F * pc[:, 1] / z + H / 2.0
    return u, v, z


def look_at(pos, aim, up=(0.0, 0.0, 1.0)):
    pos = np.asarray(pos, float)
    f = np.asarray(aim, float) - pos
    f = f / np.linalg.norm(f)
    r = np.cross(f, np.asarray(up, float))
    r = r / np.linalg.norm(r)
    u = np.cross(r, f)
    T = np.eye(4)
    T[:3, 0] = r
    T[:3, 1] = u
    T[:3, 2] = -f
    T[:3, 3] = pos
    return T


def rot_angle_deg(R):
    return float(np.degrees(np.linalg.norm(Rot.from_matrix(R).as_rotvec())))


def pose_error(T_est, T_true, p_local):
    """Errors of a part pose: lead-point error (mm), origin error (mm), rotation error (deg)."""
    lead = 1e3 * float(np.linalg.norm(T_est[:3, :3] @ p_local + T_est[:3, 3]
                                      - (T_true[:3, :3] @ p_local + T_true[:3, 3])))
    orig = 1e3 * float(np.linalg.norm(T_est[:3, 3] - T_true[:3, 3]))
    rot = rot_angle_deg(T_est[:3, :3].T @ T_true[:3, :3])
    return lead, orig, rot
