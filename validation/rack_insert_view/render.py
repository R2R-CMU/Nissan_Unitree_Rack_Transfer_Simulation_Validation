"""Depth and geom-id rendering by ray casting (simulation only). Batch rays with mj_multiRay (MuJoCo 4.0.1).

Camera: pinhole, optical axis along -z of the camera-to-world matrix C (MuJoCo convention), H x W = 540 x 960,
vertical fovy 42 deg, f = 703 px. Depth returned is z-distance along the optical axis (as the estimator sees it).
Geoms: visible groups only (0, 1, 2); the part's collision hulls are group 4 and are not drawn.
"""
import numpy as np
import mujoco as mj

H, W = 540, 960
FOVY = 42.0
F_PX = (H / 2.) / np.tan(np.radians(FOVY / 2.))
VIS_GROUPS = np.array([1, 1, 1, 0, 0, 0], np.uint8)
# mj_multiRay ignores geoms beyond cutoff; 0 or -1 silently drops near-field hits (checked), so use a large value.
CUTOFF = 1e6

_dirs = None


def pixel_dirs():
    """Unit ray directions in camera coordinates for all pixels (row-major, H*W x 3)."""
    global _dirs
    if _dirs is None:
        v, u = np.mgrid[0:H, 0:W]
        dc = np.stack([(u.ravel() + 0.5 - W / 2.) / F_PX, -(v.ravel() + 0.5 - H / 2.) / F_PX,
                       -np.ones(H * W)], 1)
        _dirs = dc / np.linalg.norm(dc, axis=1)[:, None]
    return _dirs


def cast(m, d, C, sel=None, geomgroup=VIS_GROUPS, want_normal=False):
    """Ray-cast from camera C. sel: optional index array of pixels (flat). Returns (depth z, geom id), with
    depth 0 where nothing is hit; with want_normal also the world surface normal at each hit (n x 3)."""
    dirs = pixel_dirs() if sel is None else pixel_dirs()[sel]
    dw = np.ascontiguousarray(dirs @ C[:3, :3].T)
    n = dw.shape[0]
    pnt = np.ascontiguousarray(C[:3, 3].reshape(3, 1), dtype=np.float64)
    gid = np.full(n, -1, dtype=np.int32)
    dist = np.zeros((n, 1))
    nrm = np.zeros((3 * n, 1)) if want_normal else None          # flat (3n, 1) buffer in the binding
    mj.mj_multiRay(m, d, pnt, dw.reshape(-1, 1), geomgroup, True, -1, gid.reshape(-1, 1), dist, nrm, n, CUTOFF)
    if want_normal:
        z = np.where(gid >= 0, dist[:, 0] * (-dirs[:, 2]), 0.0)
        return z, gid, nrm.reshape(n, 3)
    # dist is along the unit ray: z-depth = dist * (component of the unit ray along the optical axis)
    z = np.where(gid >= 0, dist[:, 0] * (-dirs[:, 2]), 0.0)   # -dirs_z = 1/|dc| > 0
    return z, gid


def depth_image(m, d, C, geomgroup=VIS_GROUPS):
    z, gid = cast(m, d, C, None, geomgroup)
    return z.reshape(H, W), gid.reshape(H, W)


def look_at(pos, aim, up=(0., 0., 1.)):
    pos = np.asarray(pos, float); aim = np.asarray(aim, float); up = np.asarray(up, float)
    f = aim - pos; f = f / np.linalg.norm(f)
    r = np.cross(f, up); r = r / np.linalg.norm(r)
    u = np.cross(r, f)
    T = np.eye(4); T[:3, 0] = r; T[:3, 1] = u; T[:3, 2] = -f; T[:3, 3] = pos
    return T


def project(C, P):
    """Pixel coordinates (u, v) and depth z of world points P (N x 3) for camera C."""
    Ci = np.linalg.inv(C)
    pc = P @ Ci[:3, :3].T + Ci[:3, 3]
    z = -pc[:, 2]
    u = F_PX * pc[:, 0] / z + W / 2.
    v = -F_PX * pc[:, 1] / z + H / 2.
    return u, v, z
