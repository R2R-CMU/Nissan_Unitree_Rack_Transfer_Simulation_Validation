"""Rack-camera estimator for the held part relative to the slot (policy side; simulation only).

Inputs the policy may use: the observed depth image (noisy), the NOMINAL camera pose (intrinsics and mounting as
designed), the CAD of the rack, the robot and the part (CadScene, other trim parts hidden), robot encoders (full
qpos of the robot; the part joint entries are not used), and a start pose of the part from the wrist estimate.
Nothing from the truth is read here.

Stages
1. Camera correction from the rack surface: projective point-to-plane Gauss-Newton. Each iteration the rack is ray
   cast on a pixel grid from the current corrected camera X @ Cn; each observed pixel is matched to its own hit, so
   visibility (robot, part, rack edges) is that of the current view. The result gives Cc = X @ Cn; the mounting error
   cancels because the part is measured in the same image against the rack.
2. Part pose in the corrected camera: pixel-associated point-to-plane Gauss-Newton. The part is ray cast in the
   convex hull of its projection each iteration (hidden surfaces by ray order); the robot is masked by a cast of the
   same region; correspondences are pixels with an observed return within a coarse-to-fine cut.
4. Gate: refuse unless (a) enough predicted part pixels have an observed return and are supported within a
   noise-scaled tolerance, (b) the free-space violation is small, (c) the predicted 1-sigma uncertainty of the
   leading-end point is small, (d) the rack fit is consistent, (e) the solve did not stop early, and (f) the
   correction from the start is within limits. Any non-finite value refuses.
"""
import time
import numpy as np
from scipy.spatial import Delaunay, ConvexHull
from scipy.ndimage import maximum_filter
from scipy.spatial.transform import Rotation as Rot

import cam
import cad

CFG = dict(
    robot_dilate_px=5,
    rack_cuts_mm=(20.0, 10.0, 5.0, 3.0), rack_iters=3, rack_min_pts=800,
    rack_report_cut_mm=10.0, rack_min_frac=0.97, rack_norm_rms_max=1.2, rack_max_cam_mm=15.0, rack_max_cam_deg=2.0,
    part_cuts_mm=(12.0, 8.0, 5.0, 3.0), part_iters=4, part_roi_margin_px=5, part_min_matches=60,
    lam=1e-6,
    support_k_sigma=2.0, support_floor_mm=1.2, violation_k_sigma=2.0,
    min_valid_px=400, min_support=0.8, max_violation=0.10, min_supported_px=300,
    max_lead_sd_mm=1.0, max_corr_t_mm=12.0, max_corr_r_deg=6.0,
)
DEPTH_FLOOR_M, DEPTH_DISP_PX, DEPTH_BASE_M = 0.0006, 0.08, 0.07


def depth_sigma_m(z):
    """Stereo depth noise model (noise.py): sigma(z) = sqrt(floor^2 + (z^2 * disparity / (f * baseline))^2)."""
    return np.sqrt(DEPTH_FLOOR_M ** 2 + (z ** 2 * DEPTH_DISP_PX / (cam.F * DEPTH_BASE_M)) ** 2)


def _exp_update(x, piv):
    """Rigid update with rotation x[3:] about piv and translation x[:3]."""
    R = Rot.from_rotvec(x[3:]).as_matrix()
    U = np.eye(4)
    U[:3, :3] = R
    U[:3, 3] = x[:3] + piv - R @ piv
    return U


def _jac(n, p, piv):
    """Columns for the 6-DOF update: translation (n) and rotation about piv ((p - piv) x n)."""
    return np.hstack([n, np.cross(p - piv, n)])


def _solve(A, r, lam):
    """Least squares for min |r - A x|^2 with tiny damping."""
    return np.linalg.solve(A.T @ A + lam * np.eye(6), A.T @ r)


def _cond(A, rot_scale_m=0.1):
    S = A.copy()
    S[:, 3:] /= rot_scale_m
    s = np.linalg.svd(S, compute_uv=False)
    return float(s[-1] / s[0]) if s[0] > 0 else 0.0


RACK_GRID = 8          # rack stage pixel stride (projective association, cast every iteration)


def _robot_mask(gid_img, scene, size=None):
    rob = np.isin(gid_img, scene.robot_ids)
    k = size if size is not None else 2 * CFG['robot_dilate_px'] + 1
    return maximum_filter(rob.astype(np.uint8), size=k).astype(bool)


def _to_camera_normals(normals, pts, C):
    s = np.sign(np.einsum('ij,ij->i', normals, C[:3, 3] - pts))
    s[s == 0] = 1.0
    return normals * s[:, None]


def _refuse(res, reason, t0):
    res['reasons'].append(reason)
    res['seconds'] = time.time() - t0
    return res


def estimate(scene, z_obs, C_nom, qpos, T_start):
    """Estimate the part pose (rack frame) from one depth image.

    scene: cad.CadScene (estimator instance, other trim parts hidden). z_obs: (H, W) depth, 0 = no return.
    C_nom: nominal camera (camera-to-rack, 4x4). qpos: full robot qpos from encoders. T_start: part pose from the
    wrist estimate. Returns dict(ok, reasons, T, stats, seconds).
    """
    t0 = time.time()
    res = dict(ok=False, reasons=[], T=None, stats={}, seconds=0.0)
    if not (np.all(np.isfinite(T_start)) and np.all(np.isfinite(z_obs))):
        return _refuse(res, 'non-finite input', t0)
    zo = z_obs.reshape(-1).astype(float)
    obs_valid = zo > 0.01
    # ---- 1. robot mask, rack and part at the start pose ----
    scene.set_robot_qpos(qpos)
    scene.set_part(T_start)
    # ---- 1-2. camera correction from the rack surface, projective association ----
    # The rack is ray cast on a stride-RACK_GRID pixel grid from the CURRENT corrected camera X @ C_nom at every
    # iteration. Each observed pixel is matched to its own ray hit in that view, so visibility (occlusion by the
    # robot, the part, and rack edges) is that of the current view. Residual: point-to-plane n . (model - X Q).
    pix = (np.mgrid[RACK_GRID // 2:cam.H:RACK_GRID, RACK_GRID // 2:cam.W:RACK_GRID].reshape(2, -1)[0] * cam.W
           + np.mgrid[RACK_GRID // 2:cam.H:RACK_GRID, RACK_GRID // 2:cam.W:RACK_GRID].reshape(2, -1)[1])
    zg = zo[pix]
    keep_px = zg > 0.01
    pix = pix[keep_px]
    zg = zg[keep_px]
    if len(pix) < CFG['rack_min_pts']:
        return _refuse(res, 'few rack points', t0)
    Q_nom = cam.backproject(zg, pix, C_nom)
    X = np.eye(4)
    broke = False
    for cut in CFG['rack_cuts_mm']:
        for _ in range(CFG['rack_iters']):
            Ck = X @ C_nom
            pr = scene.cast(Ck, pix)
            hit = np.isin(pr['gid'], scene.rack_ids) & (pr['z'] > 0.01)
            Qx = Q_nom @ X[:3, :3].T + X[:3, 3]
            Mk = pr['pts']
            Nk = _to_camera_normals(pr['normal'], Mk, Ck)
            dpl = np.einsum('ij,ij->i', Nk, Mk - Qx)
            ok = hit & (np.abs(dpl) < cut * 1e-3)
            if ok.sum() < CFG['rack_min_pts'] // 4:
                broke = True
                break
            piv = Qx[ok].mean(axis=0)
            A = _jac(Nk[ok], Qx[ok], piv)
            x = _solve(A, dpl[ok], CFG['lam'])
            X = _exp_update(x, piv) @ X
            if np.linalg.norm(x[:3]) < 1e-6 and np.linalg.norm(x[3:]) < 1e-7:
                break
        if broke:
            break
    if not np.all(np.isfinite(X)):
        return _refuse(res, 'rack fit not finite', t0)
    # final residuals in the final view
    Ck = X @ C_nom
    pr = scene.cast(Ck, pix)
    hit = np.isin(pr['gid'], scene.rack_ids) & (pr['z'] > 0.01)
    Qx = Q_nom @ X[:3, :3].T + X[:3, 3]
    Mk = pr['pts']
    Nk = _to_camera_normals(pr['normal'], Mk, Ck)
    dpl = np.einsum('ij,ij->i', Nk, Mk - Qx)
    rep = hit & (np.abs(dpl) < CFG['rack_report_cut_mm'] * 1e-3)
    rack_frac = float(rep.sum() / max(hit.sum(), 1))
    rack_rms = (1e3 * float(np.sqrt(np.mean(dpl[rep] ** 2))) if rep.any() else np.inf)
    # residual normalised by its noise: depth sigma divided by the cosine between the normal and the ray
    ray = Qx - Ck[:3, 3]
    ray /= np.linalg.norm(ray, axis=1)[:, None] + 1e-12
    cosv = np.clip(np.abs(np.einsum('ij,ij->i', Nk, ray)), 0.2, 1.0)
    dnorm = dpl * cosv / np.maximum(depth_sigma_m(zg), 1e-6)
    rack_norm_rms = float(np.sqrt(np.mean(dnorm[rep] ** 2))) if rep.any() else np.inf
    cam_cov = None
    cam_piv = None
    if rep.sum() >= 6:
        sig_r = depth_sigma_m(zg[rep])
        Ar = _jac(Nk[rep], Qx[rep], Qx[rep].mean(axis=0))
        cam_cov = np.linalg.inv((Ar * (1.0 / sig_r ** 2)[:, None]).T @ Ar + CFG['lam'] * np.eye(6))
        cam_piv = Qx[rep].mean(axis=0)
    Cc = X @ C_nom
    cam_corr = 1e3 * float(np.linalg.norm(Cc[:3, 3] - C_nom[:3, 3]))       # camera centre motion (mm)
    cam_rot = cam.rot_angle_deg(C_nom[:3, :3].T @ Cc[:3, :3])
    res['Cc'] = Cc
    st = res['stats']
    st.update(rack_frac=rack_frac, rack_rms_mm=rack_rms, rack_norm_rms=rack_norm_rms, cam_corr_mm=cam_corr,
              cam_rot_deg=cam_rot, rack_broke=bool(broke))
    if broke:
        res['reasons'].append('rack fit stopped early')
    if rack_frac < CFG['rack_min_frac']: res['reasons'].append('rack inliers')
    if not (rack_norm_rms <= CFG['rack_norm_rms_max']): res['reasons'].append('rack fit')
    if cam_corr > CFG['rack_max_cam_mm']: res['reasons'].append('camera correction')
    if cam_rot > CFG['rack_max_cam_deg']: res['reasons'].append('camera rotation')
    # ---- 3. part pose in the corrected camera ----
    V = scene.part_points_world(T_start)
    uu, vv, zz = cam.project(Cc, V)
    ok_v = zz > 0.01
    if not ok_v.any():
        return _refuse(res, 'part behind camera', t0)
    m = CFG['part_roi_margin_px']
    u0 = max(int(np.floor(uu[ok_v].min())) - m, 0)
    u1 = min(int(np.ceil(uu[ok_v].max())) + m, cam.W - 1)
    v0 = max(int(np.floor(vv[ok_v].min())) - m, 0)
    v1 = min(int(np.ceil(vv[ok_v].max())) + m, cam.H - 1)
    if u1 <= u0 or v1 <= v0:
        return _refuse(res, 'part outside image', t0)
    vv_all, uu_all = np.mgrid[v0:v1 + 1, u0:u1 + 1]
    box = (vv_all * cam.W + uu_all).ravel()
    # silhouette: pixels inside the convex hull of the projected part points, grown by the margin
    pts2 = np.stack([uu[ok_v], vv[ok_v]], 1)
    try:
        hv = pts2[ConvexHull(pts2).vertices]                    # hull vertices only (cheap)
        offs = np.array([[dx, dy] for dx in (-m, 0, m) for dy in (-m, 0, m)], float)
        hull = Delaunay((hv[:, None, :] + offs[None]).reshape(-1, 2))
        c2 = np.stack([uu_all.ravel() + 0.5, vv_all.ravel() + 0.5], 1)
        inside = hull.find_simplex(c2) >= 0
    except Exception:
        inside = np.ones(len(box), bool)
    roi = box[inside]
    # only pixels with an observed return can be matched or support the part (missing returns carry no evidence)
    roi = roi[zo[roi] > 0.01]
    if len(roi) == 0:
        return _refuse(res, 'part outside image', t0)
    zo_roi = zo[roi]
    obs_roi = np.ones(len(roi), bool)
    scene.set_part(T_start)
    rob_pr = scene.cast(Cc, roi)
    rob_img = np.zeros(cam.H * cam.W, bool)
    rob_img[roi] = np.isin(rob_pr['gid'], scene.robot_ids)
    rob_roi = _robot_mask(rob_img.reshape(cam.H, cam.W), scene).reshape(-1)[roi]
    T = T_start.copy()
    lam = CFG['lam']
    early = False
    for cut in CFG['part_cuts_mm']:
        for _ in range(CFG['part_iters']):
            scene.set_part(T)
            pr = scene.cast(Cc, roi)
            part_hit = (pr['gid'] == scene.part_skin) & ~rob_roi
            sel = part_hit & obs_roi & (np.abs(zo_roi - pr['z']) < cut * 1e-3)
            if sel.sum() < CFG['part_min_matches']:
                early = True
                break
            Pm = pr['pts'][sel]
            Nw = _to_camera_normals(pr['normal'][sel], Pm, Cc)
            Po = cam.backproject(zo_roi[sel], roi[sel], Cc)
            r = np.einsum('ij,ij->i', Nw, Po - Pm)                 # target = observed, moved = model
            piv = T[:3, 3]
            A = _jac(Nw, Pm, piv)
            x = _solve(A, r, lam)
            T = _exp_update(x, piv) @ T
            if np.linalg.norm(x[:3]) < 1e-6 and np.linalg.norm(x[3:]) < 1e-7:
                break
    if not np.all(np.isfinite(T)):
        return _refuse(res, 'part fit not finite', t0)
    if early:
        res['reasons'].append('part fit stopped early')
    # ---- 4. gate statistics at the final pose ----
    scene.set_part(T)
    pr = scene.cast(Cc, roi)
    part_hit = (pr['gid'] == scene.part_skin) & ~rob_roi
    valid = part_hit & obs_roi                             # predicted part px with an observed return
    n_valid = int(valid.sum())
    zp = pr['z']
    sig = depth_sigma_m(zp)
    tol = np.maximum(CFG['support_floor_mm'] * 1e-3, CFG['support_k_sigma'] * sig)
    supp = valid & (np.abs(zo_roi - zp) <= tol)
    viol = valid & (zo_roi > zp + CFG['violation_k_sigma'] * sig)
    n_supp = int(supp.sum())
    support = n_supp / max(n_valid, 1)
    violation = int(viol.sum()) / max(n_valid, 1)
    corr_t = 1e3 * float(np.linalg.norm(T[:3, 3] - T_start[:3, 3]))
    corr_r = cam.rot_angle_deg(T_start[:3, :3].T @ T[:3, :3])
    lead_sd = np.inf
    cond = 0.0
    if n_supp >= CFG['min_supported_px']:
        Pm = pr['pts'][supp]
        Nw = _to_camera_normals(pr['normal'][supp], Pm, Cc)
        piv = T[:3, 3]
        A = _jac(Nw, Pm, piv)
        w = 1.0 / sig[supp] ** 2
        C6 = np.linalg.inv((A * w[:, None]).T @ A + lam * np.eye(6))
        # leading end: part point with max x in the rack frame at the estimate (as in the scoring rule)
        Vp = scene.part_vert_local
        Wv = Vp @ T[:3, :3].T + T[:3, 3]
        p_lead = Wv[int(np.argmax(Wv[:, 0]))]
        Jl = np.hstack([np.eye(3), -_skew(p_lead - piv)])
        var_part = float(np.trace(Jl @ C6 @ Jl.T))
        var_cam = np.inf
        if cam_cov is not None:
            Jc = np.hstack([np.eye(3), -_skew(p_lead - cam_piv)])
            var_cam = float(np.trace(Jc @ cam_cov @ Jc.T))
        st['sd_part_mm'] = 1e3 * float(np.sqrt(max(var_part, 0.0)))
        st['sd_cam_mm'] = 1e3 * float(np.sqrt(max(var_cam, 0.0)))
        lead_sd = 1e3 * float(np.sqrt(max(var_part + var_cam, 0.0)))
        cond = _cond(A)
    st.update(n_pred_px=int(part_hit.sum()), n_valid_px=n_valid, n_supported_px=n_supp, support=float(support),
              violation=float(violation), lead_sd_mm=lead_sd, cond=cond, corr_t_mm=corr_t, corr_r_deg=corr_r)
    reasons = res['reasons']
    if n_valid < CFG['min_valid_px']: reasons.append('few part px')
    if not (support >= CFG['min_support']): reasons.append('support')
    if not (violation <= CFG['max_violation']): reasons.append('free space')
    if not (lead_sd <= CFG['max_lead_sd_mm']): reasons.append('lead uncertainty')
    if not (corr_t <= CFG['max_corr_t_mm']): reasons.append('correction t')
    if not (corr_r <= CFG['max_corr_r_deg']): reasons.append('correction r')
    res.update(ok=not reasons, T=T, seconds=time.time() - t0)
    return res


def _skew(v):
    return np.array([[0.0, -v[2], v[1]], [v[2], 0.0, -v[0]], [-v[1], v[0], 0.0]])
