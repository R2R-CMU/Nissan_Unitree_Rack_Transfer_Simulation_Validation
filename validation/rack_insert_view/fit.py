"""Rack-camera estimator for the held part (simulation only). Inputs the estimator may use: the observed depth
image, an empty-rack reference depth image from the same mount (assumption, see NOTES.md), the camera
calibration as calibrated (with its error), the part CAD skin, and its own start estimate. No truth.

Steps: foreground = pixels nearer than the empty-rack reference by more than FG_MM; window around the start
surface; point-to-plane ICP from the start (correspondence cuts coarse to fine); acceptance by the gates below
and a render-and-compare check (model depth splatted into the image, compared with the observed depth).
"""
import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation as Rot
import render as R

H, W, F = R.H, R.W, R.F_PX
FG_MM = 5.0            # foreground: nearer than the empty-rack reference by more than this
WIN_MM = 15.0          # prior window around the start surface
CUTS_MM = [12, 8, 5, 3, 2, 1.5]
ICP_ITERS = 30
MAX_OBS = 4000         # observed points used per ICP step (deterministic decimation)
# acceptance (pre-registered in NOTES.md; tuned only on development seeds)
GATE = dict(min_inliers=60, min_inlier_fraction=0.5, residual_mm=2.5, support_min=0.6, free_space_max=0.15,
            tol_render_mm=4.0, corr_far_mm=12.0, corr_mm=120.0, inlier_mm=3.0)


def part_skin(m, gid_skin):
    """Skin vertices and vertex normals in the part frame (the part body frame), area-weighted."""
    vadr, vnum = m.mesh_vertadr[m.geom_dataid[gid_skin]], m.mesh_vertnum[m.geom_dataid[gid_skin]]
    fadr, fnum = m.mesh_faceadr[m.geom_dataid[gid_skin]], m.mesh_facenum[m.geom_dataid[gid_skin]]
    V = m.mesh_vert[vadr:vadr + vnum].astype(float)
    Fc = m.mesh_face[fadr:fadr + fnum]
    Rg = np.zeros(9); import mujoco as mj; mj.mju_quat2Mat(Rg, m.geom_quat[gid_skin]); Rg = Rg.reshape(3, 3)
    V = V @ Rg.T + m.geom_pos[gid_skin]
    fn = np.cross(V[Fc[:, 1]] - V[Fc[:, 0]], V[Fc[:, 2]] - V[Fc[:, 0]])
    N = np.zeros_like(V)
    for k in range(3):
        np.add.at(N, Fc[:, k], fn)
    N /= np.linalg.norm(N, axis=1, keepdims=True) + 1e-12
    return V, N


def part_dense(m, gid_skin, spacing=0.8e-3, seed=0):
    """Surface samples of the skin mesh (part frame): uniform on faces at about `spacing` (metres), with the face
    normal. Dense enough that the depth splat has no holes at these depths (see NOTES.md)."""
    import mujoco as mj
    vadr, vnum = m.mesh_vertadr[m.geom_dataid[gid_skin]], m.mesh_vertnum[m.geom_dataid[gid_skin]]
    fadr, fnum = m.mesh_faceadr[m.geom_dataid[gid_skin]], m.mesh_facenum[m.geom_dataid[gid_skin]]
    V = m.mesh_vert[vadr:vadr + vnum].astype(float)
    Fc = m.mesh_face[fadr:fnum + fadr]
    Rg = np.zeros(9); mj.mju_quat2Mat(Rg, m.geom_quat[gid_skin]); Rg = Rg.reshape(3, 3)
    V = V @ Rg.T + m.geom_pos[gid_skin]
    a, b, c = V[Fc[:, 0]], V[Fc[:, 1]], V[Fc[:, 2]]
    cr = np.cross(b - a, c - a)
    area = 0.5 * np.linalg.norm(cr, axis=1)
    nrm = cr / (2 * area[:, None] + 1e-18)
    cnt = np.maximum(1, np.round(area / spacing ** 2 * 1.0)).astype(int)
    rng = np.random.default_rng(seed)
    fi = np.repeat(np.arange(len(Fc)), cnt)
    u1 = rng.random(len(fi)); u2 = rng.random(len(fi))
    sq = np.sqrt(u1)
    w0 = 1 - sq; w1 = sq * (1 - u2); w2 = sq * u2
    P = w0[:, None] * a[fi] + w1[:, None] * b[fi] + w2[:, None] * c[fi]
    return P, nrm[fi]


def model_world(Vp, Np, T):
    return (T[:3, :3] @ Vp.T).T + T[:3, 3], (T[:3, :3] @ Np.T).T


def toward_cam(P, Nw, C_pos):
    """Model normals are not consistently oriented in the release skin mesh (about half point outward), so each
    normal is flipped to face the camera. Visibility is decided by the depth buffer (splat_depth), not by sign."""
    s = np.sign(np.einsum('ij,ij->i', Nw, C_pos - P))
    s[s == 0] = 1.0
    return Nw * s[:, None]


SPLAT_R = 0              # one pixel per dense sample (a disc widened silhouettes by up to 8 mm at oblique views)


def splat_depth(Pw, C, r=SPLAT_R):
    """Z-buffer depth image of world points Pw seen from camera C: each point is written to a (2r+1)^2 pixel disc,
    nearest depth kept. Samples are sparser than the pixel grid at these depths, so a single pixel per point leaves
    holes that back-side points fill."""
    u, v, z = R.project(C, Pw)
    ok = (z > 0.01) & (u >= -r) & (u < W + r) & (v >= -r) & (v < H + r)
    u = u[ok]; v = v[ok]; z = z[ok]
    img = np.full((H, W), np.inf)
    ui0 = np.round(u).astype(int); vi0 = np.round(v).astype(int)
    for dv in range(-r, r + 1):
        for du in range(-r, r + 1):
            ui = ui0 + du; vi = vi0 + dv
            k = (ui >= 0) & (ui < W) & (vi >= 0) & (vi < H)
            np.minimum.at(img, (vi[k], ui[k]), z[k])
    return img


def visible_mask(P_sub, zbuf, C, z_bg=None):
    """Hidden-face test: a model sample is visible when its depth is within 2 mm of the dense depth buffer at its
    pixel (the buffer is built from ALL dense samples, so back faces are hidden), and it lies in front of the
    empty-rack reference."""
    u, v, z = R.project(C, P_sub)
    ok = (z > 0.01) & (u >= 0) & (u < W) & (v >= 0) & (v < H)
    ui = np.clip(u, 0, W - 1).astype(int); vi = np.clip(v, 0, H - 1).astype(int)
    vis = ok & (z <= zbuf[vi, ui] + 2e-3)
    if z_bg is not None:
        zb = z_bg[vi, ui]
        vis &= (zb < 0.01) | (z < zb - FG_MM * 1e-3)
    return vis


def backproject(z_img, mask, C):
    v, u = np.nonzero(mask)
    d = z_img[v, u]
    x = d * (u - W / 2. + 0.5) / F
    y = -d * (v - H / 2. + 0.5) / F
    pc = np.stack([x, y, -d], 1)
    return pc @ C[:3, :3].T + C[:3, 3], v, u


def _exp(d):
    T = np.eye(4); T[:3, :3] = Rot.from_rotvec(d[3:]).as_matrix(); T[:3, 3] = d[:3]; return T


DEC = 4                 # model decimation stride for ICP and the render comparison
SIG_PRIOR_T_MM = 3.0     # prior on the deviation from the start: per axis (pre-registered, see NOTES.md)
SIG_PRIOR_R_DEG = 1.0
SIG_DATA_MM = 1.0        # per-correspondence noise of the point-to-plane rows (weights the data against the prior)


def _exp_pivot(x, piv):
    """Rigid update: rotation x[3:] about pivot piv, then translation x[:3]."""
    Rd = Rot.from_rotvec(x[3:]).as_matrix()
    T = np.eye(4); T[:3, :3] = Rd; T[:3, 3] = x[:3] + piv - Rd @ piv
    return T


def _dev(T, T0):
    """Deviation of T from T0: translation difference and rotation vector of T @ T0^-1 (world-frame)."""
    x = np.zeros(6)
    x[:3] = T[:3, 3] - T0[:3, 3]
    x[3:] = Rot.from_matrix(T[:3, :3] @ T0[:3, :3].T).as_rotvec()
    return x


def fit(z_obs, z_bg, C_est, T0, Vdense, Ndense, cam_centre, far_pt_part):
    """Vdense, Ndense: dense part-frame surface samples (part_dense). ICP uses a subsample."""
    Vp, Np = Vdense, Ndense
    """Returns dict(ok, reason, T, stats). z_obs, z_bg: depth images (m, 0 = no return)."""
    # foreground needs a valid return in both images (a zero in the reference is dropout, not free space)
    fg = (z_obs > 0.01) & (z_bg > 0.01) & (z_obs < z_bg - FG_MM * 1e-3)
    if fg.sum() < GATE['min_inliers']:
        return dict(ok=False, reason='few foreground', T=None, stats={})
    P_obs, _, _ = backproject(z_obs, fg, C_est)
    Vw0, _ = model_world(Vp[::DEC], Np[::DEC], T0)
    dd0, _ = cKDTree(Vw0).query(P_obs, k=1)
    win = P_obs[dd0 < WIN_MM * 1e-3]
    if len(win) < GATE['min_inliers']:
        return dict(ok=False, reason='few window points', T=None, stats=dict(n_win=len(win)))
    if len(win) > MAX_OBS:
        win = win[np.linspace(0, len(win) - 1, MAX_OBS).astype(int)]
    tree = cKDTree(win)
    T = T0.copy()
    for it in range(ICP_ITERS):
        cut = CUTS_MM[min(it // 5, len(CUTS_MM) - 1)] * 1e-3
        Pall, Nall = model_world(Vp, Np, T)
        Nall = toward_cam(Pall, Nall, cam_centre)
        zbuf = splat_depth(Pall, C_est)
        P, N = Pall[::DEC], Nall[::DEC]
        vis = np.nonzero(visible_mask(P, zbuf, C_est, z_bg))[0]
        if len(vis) < 6:
            break
        dd, idx = tree.query(P[vis], k=1)
        ok = dd < cut
        if ok.sum() < 6:
            break
        p, q, n = P[vis][ok], win[idx[ok]], N[vis][ok]
        # symmetric term: each observed window point within the cut also needs a model point (fixes the bias of
        # model-to-observation matching alone, which prefers poses where fewer model points are matched)
        tree_m = cKDTree(P[vis])
        dq, iq = tree_m.query(win, k=1)
        ok2 = dq < cut
        p2 = P[vis][iq[ok2]]; n2 = N[vis][iq[ok2]]; q2 = win[ok2]
        p = np.vstack([p, p2]); q = np.vstack([q, q2]); n = np.vstack([n, n2])
        r = np.einsum('ij,ij->i', q - p, n)
        piv = T[:3, 3]                                      # rotations about the part origin (not the world origin)
        A = np.hstack([n, np.cross(p - piv, n)])
        # Gaussian prior on the total deviation from the start: the visible patch is small and leaves
        # tangential translation and rotation about its normal unconstrained (see NOTES.md)
        lam = np.r_[np.full(3, 1.0 / (SIG_PRIOR_T_MM * 1e-3) ** 2), np.full(3, 1.0 / np.radians(SIG_PRIOR_R_DEG) ** 2)]
        dev = _dev(T, T0)
        wd = 1.0 / (SIG_DATA_MM * 1e-3)
        Aw = A * wd; rw = r * wd
        H_data = Aw.T @ Aw
        AtA = H_data + np.diag(lam)
        x = np.linalg.solve(AtA, Aw.T @ rw - lam * dev)
        T = _exp_pivot(x, piv) @ T
    # ---- acceptance ----
    P, N = model_world(Vdense, Ndense, T)
    N = toward_cam(P, N, cam_centre)
    Pf = P
    # 1. observed foreground explained by the model surface
    dq, _ = cKDTree(Pf).query(P_obs, k=1)
    inl = dq < GATE['inlier_mm'] * 1e-3
    # the fraction counts only observed points the part could explain (within 20 mm of the fitted part); the robot
    # body and other unmodelled foreground are not part evidence and must not dilute it
    near = dq < 0.02
    n_in = int(inl.sum()); frac = n_in / max(int(near.sum()), 1)
    band = dq < 5e-3
    Nf = N
    _, iq = cKDTree(Pf).query(P_obs[band], k=1)
    r = np.einsum('ij,ij->i', P_obs[band] - Pf[iq], Nf[iq]) if band.sum() >= 6 else np.array([0.0])
    resid = 1.4826e3 * float(np.median(np.abs(r - np.median(r))))
    # 2. render and compare: predicted depth of the model vs observed depth
    zp = splat_depth(Pf, C_est)
    pred = np.isfinite(zp)
    pred &= (z_bg < 0.01) | (zp < z_bg - FG_MM * 1e-3)      # predicted surface behind the rack is hidden: not compared
    zo = z_obs
    tol = GATE['tol_render_mm'] * 1e-3
    obs_ok = zo > 0.01
    # a missing return (dropout, edge dilation) is no evidence either way: compare only where the image has a return
    # occlusion by anything not in the model (e.g. the robot body in front of the part): not comparable, excluded
    occl = zo < zp - tol
    pv = pred & obs_ok & ~occl
    supported = pv & (np.abs(zo - zp) <= tol)
    free_viol = pv & (zo > zp + tol)                    # camera sees the rack behind where the model says part
    support = supported.sum() / max(pv.sum(), 1)
    free_frac = free_viol.sum() / max(pv.sum(), 1)
    # 3. correction from the start
    far0 = T0[:3, :3] @ far_pt_part + T0[:3, 3]
    farT = T[:3, :3] @ far_pt_part + T[:3, 3]
    corr_far = 1e3 * float(np.linalg.norm(farT - far0))
    corr = 1e3 * float(np.linalg.norm(T[:3, 3] - T0[:3, 3]))
    reasons = []
    if n_in < GATE['min_inliers']: reasons.append('inliers')
    if frac < GATE['min_inlier_fraction']: reasons.append('fraction')
    if resid > GATE['residual_mm']: reasons.append('residual')
    if support < GATE['support_min']: reasons.append('support')
    if free_frac > GATE['free_space_max']: reasons.append('free_space')
    if corr_far > GATE['corr_far_mm']: reasons.append('correction_far')
    if corr > GATE['corr_mm']: reasons.append('correction')
    stats = dict(n_fg=int(fg.sum()), n_win=int(len(win)), inliers=n_in, inlier_fraction=frac,
                 residual_mm=resid, support=float(support), free_space=float(free_frac),
                 corr_far_mm=corr_far, corr_mm=corr)
    return dict(ok=not reasons, reason=','.join(reasons) or 'accepted', T=T, stats=stats)
