"""Rack depth camera: render, back-projection and point-to-plane registration of the part against the
rendered depth (simulation only). The render uses the true part pose (truth is used for rendering only).
Registration uses the start pose, a prior window around it, and the gate in RENDER_NOTES.md.

Camera model: MuJoCo free camera, vertical fovy 42 deg, raster 540 x 960, f = 703 px (540/2 / tan 21 deg).
Depth is z-distance along the optical axis (MuJoCo convention). Noise, if used, is applied to the depth image.
"""
import numpy as np
import mujoco as mj
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation as Rot

import geom as G

H, W = 540, 960
FOVY = 42.0
F_PX = (H / 2.) / np.tan(np.radians(FOVY / 2.))
GATE = dict(inliers=60, inlier_fraction=0.15, residual_mm=2.5, correction_mm=120.)   # inhand.GATE, pre-registered
WINDOW_MM = 10.                                                                      # prior window, start pose
CORR_MM = 5.                                                                          # ICP correspondence cut

_renderer = None


def renderer():
    global _renderer
    if _renderer is None:
        G.M.vis.global_.offwidth = max(G.M.vis.global_.offwidth, W)
        G.M.vis.global_.offheight = max(G.M.vis.global_.offheight, H)
        G.M.vis.global_.fovy = FOVY
        _renderer = mj.Renderer(G.M, height=H, width=W)
    return _renderer


def look_at(pos, aim, up=(0., 0., 1.)):
    return G._look_at(np.asarray(pos, float), np.asarray(aim, float), np.asarray(up, float))


def free_cam(C):
    """MuJoCo free camera that reproduces camera-to-world C (checked by read-back in verify_camera)."""
    cam = mj.MjvCamera()
    cam.type = mj.mjtCamera.mjCAMERA_FREE
    f = -C[:3, 2]                                   # optical axis (MuJoCo looks along -z)
    dist = 1.0
    cam.lookat[:] = C[:3, 3] + dist * f
    cam.distance = dist
    cam.elevation = np.degrees(np.arcsin(np.clip(f[2], -1, 1)))
    cam.azimuth = np.degrees(np.arctan2(f[1], f[0]))
    return cam


def fit_free_cam(C, iters=4):
    """Free camera whose rendered position equals C (MuJoCo free-camera position is not exactly lookat minus
    distance times forward, so lookat is corrected by the read-back error until below 0.05 mm)."""
    cam = free_cam(C)
    r = renderer()
    for _ in range(iters):
        r.update_scene(G.D, camera=cam)
        pos = np.array(r.scene.camera[0].pos)
        err = C[:3, 3] - pos
        if np.linalg.norm(err) < 5e-5:
            break
        cam.lookat[:] = np.array(cam.lookat) + err
    return cam


def verify_camera(C):
    """Render the scene once and compare the scene camera position and axis with C. Returns max error (m, rad)."""
    cam = fit_free_cam(C)
    r = renderer()
    G.mj.mj_forward(G.M, G.D)
    r.update_scene(G.D, camera=cam)
    sc = r.scene.camera[0]
    pos = np.array(sc.pos); fwd = np.array(sc.forward)
    e_pos = np.linalg.norm(pos - C[:3, 3])
    e_ang = np.arccos(np.clip(fwd @ (-C[:3, 2]), -1, 1))
    return e_pos, e_ang


def render_depth(C, part_pose_world=None, hide_part=False):
    """Depth image (H x W, metres, z-distance along the optical axis) by ray casting through the MuJoCo
    scene from camera C (pinhole, f = F_PX). Scene geometry is the release model; the part is at its true
    pose unless hide_part (render-only control). Ray casting is used instead of the GL depth buffer, whose
    pixel mapping did not agree with the scene camera in a check (see RENDER_NOTES.md)."""
    mj.mj_forward(G.M, G.D)
    pa = G.M.jnt_qposadr[G.M.joint('part_S15_free').id]
    saved = G.D.qpos[pa:pa + 7].copy()
    if hide_part:
        G.D.qpos[pa:pa + 3] = [5., 5., 5.]
    mj.mj_forward(G.M, G.D)
    v, u = np.mgrid[0:H, 0:W]
    dc = np.stack([(u.ravel() + 0.5 - W / 2.) / F_PX, -(v.ravel() + 0.5 - H / 2.) / F_PX, -np.ones(H * W)], 1)
    norm = np.linalg.norm(dc, axis=1)
    dw = (dc / norm[:, None]) @ C[:3, :3].T
    n = dw.shape[0]
    c = np.ascontiguousarray(C[:3, 3], dtype=np.float64)
    gid = np.array([-1], dtype=np.int32)
    depth = np.zeros(n)
    for i in range(n):
        dist = mj.mj_ray(G.M, G.D, c, np.ascontiguousarray(dw[i]), None, 1, -1, gid)
        if gid[0] >= 0:
            depth[i] = dist / norm[i]                 # unit ray: z-depth = dist * |dc_z| / |dc|
    depth = depth.reshape(H, W)
    G.D.qpos[pa:pa + 7] = saved
    mj.mj_forward(G.M, G.D)
    return depth


def backproject(depth, C, f=None):
    """World points (N x 3) of the valid depth pixels (z-distance along the optical axis). f: focal used to
    interpret the image (default F_PX; a focal error enters here)."""
    f = F_PX if f is None else f
    v, u = np.nonzero(depth > 0.01)
    d = depth[v, u].astype(float)
    x = d * (u - W / 2. + 0.5) / f
    y = -d * (v - H / 2. + 0.5) / f
    z = -d
    pc = np.stack([x, y, z], 1)
    return pc @ C[:3, :3].T + C[:3, 3]


_mesh = None


def part_model():
    """Dense part CAD samples in the part frame: vertices with area-weighted vertex normals (all faces)."""
    global _mesh
    if _mesh is None:
        V_all, N_all = [], []
        for g in range(G.M.ngeom):
            if G.M.geom_bodyid[g] != G.PART_BODY or G.M.geom_dataid[g] < 0:
                continue
            if G.M.geom_rgba[g][3] <= 0 or G.M.geom_group[g] != 1:      # collision hulls are invisible: skip
                continue
            m = G.M.geom_dataid[g]; va = G.M.mesh_vertadr[m]; vn = G.M.mesh_vertnum[m]
            fa = G.M.mesh_faceadr[m]; fn = G.M.mesh_facenum[m]
            R = np.zeros(9); mj.mju_quat2Mat(R, G.M.geom_quat[g]); R = R.reshape(3, 3)
            V = G.M.mesh_vert[va:va + vn].astype(float); F = G.M.mesh_face[fa:fa + fn]
            fnorm = np.cross(V[F[:, 1]] - V[F[:, 0]], V[F[:, 2]] - V[F[:, 0]])
            nrm = np.zeros((vn, 3))
            for k in range(3):
                np.add.at(nrm, F[:, k], fnorm)
            nrm /= np.linalg.norm(nrm, axis=1, keepdims=True) + 1e-12
            V_all.append(V @ R.T + G.M.geom_pos[g]); N_all.append(nrm @ R.T)
        _mesh = (np.vstack(V_all), np.vstack(N_all))
    return _mesh


def leading_end_local():
    """Part-frame point at the CAD extreme along the longest principal axis, on the +x (insertion) side at truth."""
    V, _ = part_model()
    c = V.mean(0)
    _, _, vt = np.linalg.svd(V - c, full_matrices=False)
    ax = vt[0]
    s = (V - c) @ ax
    p = c + ax * s.max()
    return p, ax


def lead_point(T, p_loc):
    return T[:3, :3] @ p_loc + T[:3, 3]


def pose_metrics(T_est, T_true):
    """Leading-end error (opening-frame axes equal world axes) and yaw of the part long axis (deg)."""
    p_loc, _ = leading_end_local()
    e = lead_point(T_est, p_loc) - lead_point(T_true, p_loc)
    yaw_e = np.arctan2(T_est[1, 0], T_est[0, 0]); yaw_t = np.arctan2(T_true[1, 0], T_true[0, 0])
    dyaw = np.degrees((yaw_e - yaw_t + np.pi) % (2 * np.pi) - np.pi)
    return dict(depth_mm=1e3 * e[0], lateral_mm=1e3 * e[1], vertical_mm=1e3 * e[2], yaw_deg=float(dyaw))


def _exp(d):
    T = np.eye(4); T[:3, :3] = Rot.from_rotvec(d[3:]).as_matrix(); T[:3, 3] = d[:3]; return T


def register(depth_pts, T0, cam_centre, iters=60, model=None):
    """Point-to-plane ICP of the part model from start T0 against observed world points.
    Prior window: observed points within WINDOW_MM of the start-pose part surface (no truth, no mask).
    Model points are used only when their normal faces the camera (cam_centre is the camera position).
    Correspondence cut schedule (coarse to fine): 5, 3, 2, 1.5 mm. Inlier fraction = matched front-facing
    model points / front-facing model points in the start window (fraction of visible surface explained)."""
    Vm, Nm = part_model() if model is None else model
    Ws = (T0[:3, :3] @ Vm.T).T + T0[:3, 3]
    dist0, _ = cKDTree(Ws).query(depth_pts, k=1)
    win = depth_pts[dist0 < WINDOW_MM * 1e-3]
    n_win = len(win)
    if n_win < GATE['inliers']:
        return dict(ok=False, reason='too few points in window', T=None, inliers=n_win, n_win=n_win,
                    inlier_fraction=0., residual_mm=None, correction_mm=None)
    tree_win = cKDTree(win)
    T = T0.copy()
    cuts = [5e-3, 3e-3, 2e-3] + [1.5e-3] * (iters - 3)
    for it in range(iters):
        P = (T[:3, :3] @ Vm.T).T + T[:3, 3]
        Nw = (T[:3, :3] @ Nm.T).T
        front = np.einsum('ij,ij->i', Nw, cam_centre - P) > 0
        dd, idx = tree_win.query(P, k=1)
        ok = front & (dd < cuts[it])
        if ok.sum() < 6:
            break
        p, q, n = P[ok], win[idx[ok]], Nw[ok]
        r = np.einsum('ij,ij->i', q - p, n)
        A = np.hstack([n, np.cross(p, n)])          # displacement of p under (v, w): n.v + n.(w x p)
        x, *_ = np.linalg.lstsq(A, r, rcond=None)
        T = _exp(x) @ T
        if np.linalg.norm(x) < 1e-10:
            break
    P = (T[:3, :3] @ Vm.T).T + T[:3, 3]
    Nw = (T[:3, :3] @ Nm.T).T
    front = np.einsum('ij,ij->i', Nw, cam_centre - P) > 0
    Pf, Nf = P[front], Nw[front]
    # inhand-style: observed window points explained by the visible (front-facing) model surface
    dq, iq = cKDTree(Pf).query(win, k=1)
    matched = dq < 1.5e-3
    n_match = int(matched.sum())
    frac = n_match / max(n_win, 1)                       # denominator: observed points in the window
    band = dq < 5e-3                                     # residual over a 5 mm band (MAD, as inhand)
    r = np.einsum('ij,ij->i', win[band] - Pf[iq[band]], Nf[iq[band]])
    residual_mm = 1.4826e3 * float(np.median(np.abs(r - np.median(r)))) if band.sum() >= 6 else None
    corr = 1e3 * float(np.linalg.norm(T[:3, 3] - T0[:3, 3]))
    reasons = []
    if n_match < GATE['inliers']:
        reasons.append('inliers')
    if frac < GATE['inlier_fraction']:
        reasons.append('fraction')
    if residual_mm is None or residual_mm > GATE['residual_mm']:
        reasons.append('residual')
    if corr > GATE['correction_mm']:
        reasons.append('correction')
    return dict(ok=not reasons, reason=','.join(reasons) or 'accepted', T=T, inliers=n_match, n_win=n_win,
                inlier_fraction=frac, residual_mm=residual_mm, correction_mm=corr)


def perturb(T, trans_mm, rot_deg, rng):
    d = np.zeros(6)
    t = rng.normal(size=3); d[:3] = 1e-3 * trans_mm * t / np.linalg.norm(t)
    a = rng.normal(size=3); d[3:] = np.radians(rot_deg) * a / np.linalg.norm(a)
    return _exp(d) @ T


def perturb_about(T, trans_mm, rot_deg, rng):
    """Random pose error of T with the rotation pivot at T's own origin (not the world origin). Used from step 2 on;
    step 1 used perturb(), which pivots about the world origin, so its starts were larger than 2 mm / 0.3 deg
    at the part origin (2.1 to 6.1 mm measured)."""
    d = np.zeros(6)
    t = rng.normal(size=3); d[:3] = 1e-3 * trans_mm * t / np.linalg.norm(t)
    a = rng.normal(size=3); d[3:] = np.radians(rot_deg) * a / np.linalg.norm(a)
    p = T[:3, 3]
    Tp = np.eye(4); Tp[:3, 3] = p
    Tm = np.eye(4); Tm[:3, 3] = -p
    return Tp @ _exp(d) @ Tm @ T
