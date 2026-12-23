"""Least-squares wrist-camera calibration from board corner observations (simulation and development tooling).

Model: the camera pose in the robot base is W_i X, where W_i is the wrist pose from the joint encoders (forward
kinematics) and X is the camera-to-wrist transform. The board pose in the base is B (unknown, one per shift).
Board point o projects to K inv(W_i X) B o. The unknowns X and B are fitted to all observed corners of all poses
by Gauss-Newton (scipy least squares), started from a Park (AX=XB) solution for X and the mean of W_i X C_i for B.

Inputs are only: wrist poses from encoders, observed corner pixels, board object points, the intrinsics K, and the
start values. No truth, no simulator state, no part or rack pose is read here.
"""
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation


def _pose(R, t):
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = t
    return T


def _inv(T):
    out = np.eye(4)
    out[:3, :3] = T[:3, :3].T
    out[:3, 3] = -T[:3, :3].T @ T[:3, 3]
    return out


def board_start(W, C, X):
    """Start value for the board pose in the base: mean over poses of W_i X C_i (C_i maps board points to camera)."""
    Bs = [np.asarray(Wi) @ np.asarray(X) @ np.asarray(Ci) for Wi, Ci in zip(W, C)]
    R = Rotation.from_matrix([b[:3, :3] for b in Bs]).mean().as_matrix()
    t = np.mean([b[:3, 3] for b in Bs], axis=0)
    return _pose(R, t)


def ls_board_calibration(W, UV, OBJ, K, X0, B0):
    """Least-squares fit of X (camera in wrist) and B (board in base) to the corner observations.

    W: list of 4x4 wrist poses (base to wrist from encoders). UV: list of (n_i, 2) corner pixels. OBJ: list of
    (n_i, 3) board points. K: 3x3 intrinsics. X0, B0: 4x4 start values. Returns (X, rms_px, success).
    """
    K = np.asarray(K, float)
    W = [np.asarray(w, float) for w in W]

    def unpack(p):
        return (_pose(Rotation.from_rotvec(p[:3]).as_matrix(), p[3:6]),
                _pose(Rotation.from_rotvec(p[6:9]).as_matrix(), p[9:12]))

    def resid(p):
        X, B = unpack(p)
        out = []
        for Wi, uv, obj in zip(W, UV, OBJ):
            Pc = (_inv(Wi @ X) @ B @ np.column_stack([obj, np.ones(len(obj))]).T)[:3].T
            proj = (K @ Pc.T).T
            out.append((proj[:, :2] / proj[:, 2:3] - uv).ravel())
        return np.concatenate(out)

    p0 = np.concatenate([Rotation.from_matrix(X0[:3, :3]).as_rotvec(), X0[:3, 3],
                         Rotation.from_matrix(B0[:3, :3]).as_rotvec(), B0[:3, 3]])
    sol = least_squares(resid, p0, method='lm', x_scale='jac')
    X, _ = unpack(sol.x)
    return X, float(np.sqrt(np.mean(sol.fun ** 2))), bool(sol.success)
