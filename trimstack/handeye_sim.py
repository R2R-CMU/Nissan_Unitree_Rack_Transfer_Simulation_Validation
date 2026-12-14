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
    return dict(ok=True, X=X, X_true=X_true, cov=cov, bootstrap=nb, residual=res, spread_deg=spread, C_err_mm=C_err_mm, C_err_deg=C_err_deg,
                err_t_mm=err_t.tolist(), err_t_norm_mm=float(np.linalg.norm(err_t)), err_r_deg=float(err_r), tries=tries)
