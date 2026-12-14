"""On-robot hand-eye calibration of X = T_wrist_cam (Amendment 4c), eye-in-hand AX = XB.

Policy side: AprilTag 36h11 detection (cv2.aruco), PnP for each target pose, encoder FK for each
wrist pose (the caller supplies the wrist poses; base at identity), the PARK solver, the AX-XB
residual, and a bootstrap covariance over the calibration poses. No target world pose is used.
"""
import cv2
import numpy as np
from scipy.spatial.transform import Rotation

TAG_SIZE_M = .060
N_POSES = 12
BOOTSTRAP = 300


def _detector():
    params = cv2.aruco.DetectorParameters()
    return cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11), params)


def tag_pose(gray, K, detector=None):
    """Return T_cam_tag (4x4) for the tag ID 0 corners in a grayscale image, or None if not detected."""
    det = detector or _detector()
    corners, ids, _ = det.detectMarkers(gray)
    if ids is None or 0 not in ids.ravel():
        return None
    c = corners[list(ids.ravel()).index(0)].reshape(4, 2)
    h = TAG_SIZE_M / 2.
    obj = np.array([[-h, h, 0.], [h, h, 0.], [h, -h, 0.], [-h, -h, 0.]])
    ok, rvec, tvec = cv2.solvePnP(obj, c.astype(float), K, None, flags=cv2.SOLVEPNP_IPPE_SQUARE)
    if not ok:
        return None
    T = np.eye(4)
    T[:3, :3] = cv2.Rodrigues(rvec)[0]
    T[:3, 3] = tvec.ravel()
    return T


def _pose(R, t):
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = t
    return T


def _inv(T):
    return _pose(T[:3, :3].T, -T[:3, :3].T @ T[:3, 3])


def solve_ax_xb(W, C):
    """W: list of wrist poses in base (eye-in-hand gripper2base); C: list of tag poses in camera (target2cam).
    Returns X = cam-to-wrist (4x4) by PARK."""
    R, t = cv2.calibrateHandEye([w[:3, :3] for w in W], [w[:3, 3] for w in W],
                                [c[:3, :3] for c in C], [c[:3, 3] for c in C],
                                method=cv2.CALIB_HAND_EYE_PARK)
    # Project onto SO(3): the solver output can be slightly non-orthogonal.
    U, _, Vt = np.linalg.svd(np.asarray(R, float))
    Rp = U @ Vt
    if np.linalg.det(Rp) < 0:
        U[:, -1] *= -1
        Rp = U @ Vt
    return _pose(Rp, t.ravel())


def residuals(W, C, X):
    """AX-XB residuals over all pairs: rotation (deg) and translation (mm) of A X B^-1-style mismatch."""
    rot, tra = [], []
    for i in range(len(W)):
        for j in range(i + 1, len(W)):
            # Relative camera motion from the tags: A = C_i C_j^-1 (camera_i^-1 camera_j); from the wrist: B = W_i^-1 W_j.
            # With camera = W X this gives B X = X A; M = B^-1 X A X^-1 is the identity when that holds.
            A = C[i] @ _inv(C[j])
            B = _inv(W[i]) @ W[j]
            M = _inv(B) @ X @ A @ _inv(X)
            rot.append(np.degrees(np.linalg.norm(Rotation.from_matrix(M[:3, :3]).as_rotvec())))
            tra.append(np.linalg.norm(M[:3, 3]) * 1000.)
    rot, tra = np.asarray(rot), np.asarray(tra)
    return dict(rot_median_deg=float(np.median(rot)), rot_max_deg=float(rot.max()),
                trans_median_mm=float(np.median(tra)), trans_max_mm=float(tra.max()), pairs=len(rot))


def bootstrap_covariance(W, C, X, rng=None, n=BOOTSTRAP):
    """6x6 covariance of (translation, rotation increment) of X over pose resamples (Amendment 4c)."""
    rng = np.random.default_rng(0) if rng is None else rng
    N = len(W)
    deltas = []
    for _ in range(n):
        idx = rng.integers(0, N, N)
        if len(set(idx)) < 4:
            continue
        try:
            Xb = solve_ax_xb([W[k] for k in idx], [C[k] for k in idx])
            dt = Xb[:3, 3] - X[:3, 3]
            dr = Rotation.from_matrix(X[:3, :3].T @ Xb[:3, :3]).as_rotvec()
        except ValueError:
            continue
        deltas.append(np.r_[dt, dr])
    D = np.asarray(deltas)
    return np.cov(D.T, bias=False), len(deltas)
