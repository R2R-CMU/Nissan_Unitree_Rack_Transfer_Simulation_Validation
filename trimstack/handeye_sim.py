"""Evaluator-side simulation of the Amendment 4c calibration. Truth is used here only.

- Corner noise sigma_px is measured from synthetic renders of the 36h11 tag through the same cv2.aruco
  pipeline used by the policy (handeye.tag_pose), under Gaussian pixel noise sigma_I (declared).
- Calibration poses come from the real right-arm kinematics (approach FK) over joint perturbations of the
  dock posture. Each is kept only if the tag is visible (Amendment 4c rules).
- Observations: target poses from projected corners with sigma_px noise; wrist poses from FK of joints
  with encoder noise sigma_enc. The physical camera is the nominal wrist camera of the scene variant.
"""
import numpy as np
import cv2
from scipy.spatial.transform import Rotation

from . import handeye as he
from .inhand import _fk, _pose, _inv
from .vision import intrinsics

SIGMA_ENC = 2e-4      # rad, assumed encoder noise (0.2 mrad)
SIGMA_IMG = 10.       # grey levels, assumed image noise
PERTURB = .25         # rad, joint perturbation of the dock posture
N = he.N_POSES


def measure_corner_sigma(K, depth=.40, trials=200, seed=1):
    """Pixel noise of the 36h11 corners through the policy pipeline, from synthetic renders."""
    rng = np.random.default_rng(seed)
    H, W = 540, 960
    f = K[0, 0]
    half = he.TAG_SIZE_M / 2.
    px = f * half / depth
    cx, cy = K[0, 2], K[1, 2]
    dst = np.array([[cx - px, cy - px], [cx + px, cy - px], [cx + px, cy + px], [cx - px, cy + px]], np.float32)
    marker = cv2.aruco.generateImageMarker(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11), 0, 600)
    src = np.array([[0, 0], [600, 0], [600, 600], [0, 600]], np.float32)
    # Marker bordered like the printed plate: a white quiet zone around the 36h11 code.
    Hm = cv2.getPerspectiveTransform(src, dst)
    base = cv2.warpPerspective(marker, Hm, (W, H), borderValue=255)
    mask = cv2.warpPerspective(np.full((600, 600), 255, np.uint8), Hm, (W, H))
    det = he._detector()
    errs = []
    for _ in range(trials):
        img = base.astype(float)
        img = np.where(mask > 0, img, 128.)
        img = img + rng.normal(0, SIGMA_IMG, img.shape)
        img = np.clip(img, 0, 255).astype(np.uint8)
        c, ids, _ = det.detectMarkers(img)
        if ids is None or 0 not in ids.ravel():
            continue
        cc = c[list(ids.ravel()).index(0)].reshape(4, 2)
        errs.append(cc - dst)
    E = np.asarray(errs)
    return float(E.std()), len(errs)


def right_arm_joints(model):
    """Indices into the 43-vector of right-arm hinge joints."""
    idx = []
    for j in range(model.njnt):
        name = model.joint(j).name
        if name.startswith('right_') and model.jnt_type[j] == 3:  # hinge
            idx.append(model.jnt_qposadr[j] - 7)
    return np.array(sorted(idx))


def simulate(root, q0, k, sigma_px, rng_seed, max_normal_deg=60.):
    """One simulated calibration with noise seed rng_seed. Returns the estimate and diagnostics."""
    model, d = _fk(root, q0)
    cam = d.cam('wrist_cam')
    H = d.body('right_wrist_yaw_link')
    T_world_wrist = _pose(H.xmat.reshape(3, 3), H.xpos)
    T_world_cam = _pose(cam.xmat.reshape(3, 3) @ np.diag([1., -1., -1.]), cam.xpos)
    X_true = _inv(T_world_wrist) @ T_world_cam
    K = intrinsics((540, 960))
    # Tag placed in front of the nominal camera, facing it, at 0.40 m (base frame; world = base).
    fwd = T_world_cam[:3, 2]
    Rc = T_world_cam[:3, :3]
    centre = T_world_cam[:3, 3] + .40 * fwd
    x_t = Rc[:, 0]
    z_t = -fwd
    y_t = np.cross(z_t, x_t)
    T_base_tag = _pose(np.column_stack([x_t, y_t, z_t]), centre)
    rng = np.random.default_rng(rng_seed)
    joints = right_arm_joints(model)
    W, C, Wtrue, Ctrue = [], [], [], []
    tries = 0
    while len(W) < N and tries < 20000:
        tries += 1
        q = q0.copy()
        q[joints] += rng.uniform(-PERTURB, PERTURB, len(joints))
        _, dq = _fk(root, q)
        Hq = dq.body('right_wrist_yaw_link')
        Tw = _pose(Hq.xmat.reshape(3, 3), Hq.xpos)
        Tc = Tw @ X_true
        Tct = _inv(Tc) @ T_base_tag
        # visibility (Amendment 4c rules)
        corners3 = np.array([[-he.TAG_SIZE_M / 2, he.TAG_SIZE_M / 2, 0, 1], [he.TAG_SIZE_M / 2, he.TAG_SIZE_M / 2, 0, 1],
                             [he.TAG_SIZE_M / 2, -he.TAG_SIZE_M / 2, 0, 1], [-he.TAG_SIZE_M / 2, -he.TAG_SIZE_M / 2, 0, 1]])
        pc = (Tct @ corners3.T)[:3].T
        if np.any(pc[:, 2] <= 0):
            continue
        uv = (K @ pc.T).T
        uv = uv[:, :2] / uv[:, 2:3]
        if np.any(uv < 20) or np.any(uv[:, 0] > 940) or np.any(uv[:, 1] > 520):
            continue
        depth_c = Tct[2, 3]
        if not (.15 <= depth_c <= 1.2):
            continue
        normal_b = T_base_tag[:3, 2]
        view = Tc[:3, 3] - T_base_tag[:3, 3]
        view /= np.linalg.norm(view)
        if np.dot(normal_b, view) < np.cos(np.radians(max_normal_deg)):
            continue
        # noisy measurements
        uv_noisy = uv + rng.normal(0, sigma_px, uv.shape)
        Hm = np.array([[-he.TAG_SIZE_M / 2, he.TAG_SIZE_M / 2], [he.TAG_SIZE_M / 2, he.TAG_SIZE_M / 2],
                       [he.TAG_SIZE_M / 2, -he.TAG_SIZE_M / 2], [-he.TAG_SIZE_M / 2, -he.TAG_SIZE_M / 2]])
        obj = np.column_stack([Hm, np.zeros(4)])
        ok, rvec, tvec = cv2.solvePnP(obj, uv_noisy.astype(float), K, None, flags=cv2.SOLVEPNP_IPPE_SQUARE)
        if not ok:
            continue
        Cm = _pose(cv2.Rodrigues(rvec)[0], tvec.ravel())
        qn = q + rng.normal(0, SIGMA_ENC, 43)
        _, dn = _fk(root, qn)
        Hn = dn.body('right_wrist_yaw_link')
        Wm = _pose(Hn.xmat.reshape(3, 3), Hn.xpos)
        W.append(Wm); C.append(Cm); Wtrue.append(Tw); Ctrue.append(Tct)
    if len(W) < N:
        return dict(ok=False, reason='too few visible poses', tries=tries, X_true=X_true)
    C_err_mm = [float(np.linalg.norm(C[i][:3, 3] - Ctrue[i][:3, 3]) * 1000) for i in range(N)]
    C_err_deg = [float(np.degrees(np.linalg.norm(Rotation.from_matrix(C[i][:3, :3].T @ Ctrue[i][:3, :3]).as_rotvec()))) for i in range(N)]
    # diversity: max pairwise rotation spread among wrist poses
    spread = max(np.degrees(np.linalg.norm(Rotation.from_matrix(W[i][:3, :3].T @ W[j][:3, :3]).as_rotvec()))
                 for i in range(N) for j in range(i + 1, N))
    if spread < 10.:
        return dict(ok=False, reason='pose rotation spread below 10 deg', spread=spread, X_true=X_true)
    X = he.solve_ax_xb(W, C)
    res = he.residuals(W, C, X)
    cov, nb = he.bootstrap_covariance(W, C, X, rng=np.random.default_rng(rng_seed + 7))
    err_t = (X[:3, 3] - X_true[:3, 3]) * 1000.
    err_r = np.degrees(np.linalg.norm(Rotation.from_matrix(X_true[:3, :3].T @ X[:3, :3]).as_rotvec()))
    return dict(ok=True, X=X, X_true=X_true, cov=cov, bootstrap=nb, residual=res, spread_deg=spread, C_err_mm=C_err_mm, C_err_deg=C_err_deg, cond=_conditioning(W, C), spread_min_deg=float(_spread(W)),
                err_t_mm=err_t.tolist(), err_t_norm_mm=float(np.linalg.norm(err_t)), err_r_deg=float(err_r), tries=tries)


# ---------------- Amendment 4d: multi-tag board, greedy rotation-spread poses, conditioning ----------------
BOARD_COLS, BOARD_ROWS = 3, 2
BOARD_GAP_FRAC = .014 / .060   # gap scales with tag size (14 mm at 60 mm)


def board_object_points(tag_m):
    """Corners (K x 3) of a 3x2 AprilTag 36h11 board, tag edge tag_m, gap scaled with tag size. Board frame z=0."""
    gap = BOARD_GAP_FRAC * tag_m
    pitch = tag_m + gap
    cx = (BOARD_COLS - 1) * pitch / 2.
    cy = (BOARD_ROWS - 1) * pitch / 2.
    h = tag_m / 2.
    pts = []
    for r in range(BOARD_ROWS):
        for c in range(BOARD_COLS):
            x0, y0 = c * pitch - cx, r * pitch - cy
            pts += [[x0 - h, y0 + h, 0.], [x0 + h, y0 + h, 0.], [x0 + h, y0 - h, 0.], [x0 - h, y0 - h, 0.]]
    return np.asarray(pts)


def _conditioning(W, C):
    """Condition numbers of the AX=XB translation and rotation systems (pairwise, over all pairs)."""
    Rb, Ra, axes = [], [], []
    for i in range(len(W)):
        for j in range(i + 1, len(W)):
            A = C[i] @ _inv(C[j])
            B = _inv(W[i]) @ W[j]
            Rb.append(B[:3, :3] - np.eye(3))
            rv = Rotation.from_matrix(A[:3, :3]).as_rotvec()
            n = np.linalg.norm(rv)
            axes.append(rv / n if n > 1e-9 else np.array([1., 0., 0.]))
    Mt = np.vstack(Rb)
    Ma = np.vstack(axes)
    return dict(cond_translation=float(np.linalg.cond(Mt)), cond_rotation=float(np.linalg.cond(Ma)))


def _spread(W):
    return min(np.degrees(np.linalg.norm(Rotation.from_matrix(W[i][:3, :3].T @ W[j][:3, :3]).as_rotvec()))
               for i in range(len(W)) for j in range(i + 1, len(W)))


def simulate_board(root, q0, seed, tag_m, sigma_px, n_poses=18, max_normal_deg=60., pert=.5, n_cand=1500, enc_offset=None):
    """One 4d calibration: board PnP, greedy max-min rotation-spread selection, conditioning and residuals."""
    model, d = _fk(root, q0)
    cam = d.cam('wrist_cam')
    H = d.body('right_wrist_yaw_link')
    T_world_wrist = _pose(H.xmat.reshape(3, 3), H.xpos)
    T_world_cam = _pose(cam.xmat.reshape(3, 3) @ np.diag([1., -1., -1.]), cam.xpos)
    X_true = _inv(T_world_wrist) @ T_world_cam
    K = intrinsics((540, 960))
    fwd = T_world_cam[:3, 2]
    Rc = T_world_cam[:3, :3]
    centre = T_world_cam[:3, 3] + .40 * fwd
    z_b = -fwd
    x_b = Rc[:, 0]
    y_b = np.cross(z_b, x_b)
    T_base_board = _pose(np.column_stack([x_b, y_b, z_b]), centre)
    obj = board_object_points(tag_m)
    rng = np.random.default_rng(seed)
    joints = right_arm_joints(model)
    cands = []
    for _ in range(n_cand * 20):
        if len(cands) >= n_cand:
            break
        q = q0.copy()
        q[joints] += rng.uniform(-pert, pert, len(joints))
        _, dq = _fk(root, q)
        Hq = dq.body('right_wrist_yaw_link')
        Tw = _pose(Hq.xmat.reshape(3, 3), Hq.xpos)
        Tc = Tw @ X_true
        Tct = _inv(Tc) @ T_base_board
        pc = (Tct @ np.column_stack([obj, np.ones(len(obj))]).T)[:3].T
        if np.any(pc[:, 2] <= 0):
            continue
        uv = (K @ pc.T).T
        uv = uv[:, :2] / uv[:, 2:3]
        if np.any(uv < 20) or np.any(uv[:, 0] > 940) or np.any(uv[:, 1] > 520):
            continue
        if not (.15 <= Tct[2, 3] <= 1.2):
            continue
        view = Tc[:3, 3] - T_base_board[:3, 3]
        view /= np.linalg.norm(view)
        if np.dot(z_b, view) < np.cos(np.radians(max_normal_deg)):
            continue
        cands.append((q, Tw, Tct, uv))
    if len(cands) < n_poses:
        return dict(ok=False, reason='too few visible candidates', candidates=len(cands))
    # Greedy max-min rotation spread: start from the first candidate, add the farthest-in-rotation one.
    sel = [0]
    rots = [c[1][:3, :3] for c in cands]
    while len(sel) < n_poses:
        best, bestv = None, -1.
        for k in range(len(cands)):
            if k in sel:
                continue
            v = min(np.linalg.norm(Rotation.from_matrix(rots[k].T @ rots[s]).as_rotvec()) for s in sel)
            if v > bestv:
                best, bestv = k, v
        sel.append(best)
    W, C, Ctrue_err = [], [], []
    for k in sel:
        q, Tw, Tct, uv = cands[k]
        uv_noisy = uv + rng.normal(0, sigma_px, uv.shape)
        ok, rvec, tvec = cv2.solvePnP(obj[:, :2 + 1].astype(np.float64), uv_noisy.astype(np.float64), K, None,
                                      flags=cv2.SOLVEPNP_ITERATIVE)
        if not ok:
            continue
        Cm = _pose(cv2.Rodrigues(rvec)[0], tvec.ravel())
        qn = q + rng.normal(0, SIGMA_ENC, 43)
        if enc_offset is not None:  # Amendment 4g2 study only: systematic encoder reading error, default None
            qn = qn + enc_offset
        _, dn = _fk(root, qn)
        Hn = dn.body('right_wrist_yaw_link')
        W.append(_pose(Hn.xmat.reshape(3, 3), Hn.xpos))
        C.append(Cm)
        Ctrue_err.append(float(np.degrees(np.linalg.norm(Rotation.from_matrix(Cm[:3, :3].T @ Tct[:3, :3]).as_rotvec()))))
    if len(W) < n_poses:
        return dict(ok=False, reason='pnp failure')
    X = he.solve_ax_xb(W, C)
    res = he.residuals(W, C, X)
    cov, nb = he.bootstrap_covariance(W, C, X, rng=np.random.default_rng(seed + 7))
    err_t = (X[:3, 3] - X_true[:3, 3]) * 1000.
    err_r = np.degrees(np.linalg.norm(Rotation.from_matrix(X_true[:3, :3].T @ X[:3, :3]).as_rotvec()))
    return dict(ok=True, X=X, X_true=X_true, cov=cov, bootstrap=nb, residual=res, spread_min_deg=float(_spread(W)),
                cond=_conditioning(W, C), err_t_norm_mm=float(np.linalg.norm(err_t)), err_r_deg=float(err_r),
                pose_tilt_err_median_deg=float(np.median(Ctrue_err)), candidates=len(cands), n_poses=len(W), W=W, C=C)


def simulate_single_4c(root, q0, seed, sigma_px):
    """4c configuration (single tag, 12 poses, 60 deg rule), returning conditioning for comparison."""
    r = simulate(root, q0, 0, sigma_px, seed)
    return r
