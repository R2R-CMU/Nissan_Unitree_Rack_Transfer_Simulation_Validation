"""Camera-to-rack tracking for the hold (NOTES 39bq). DEVELOPMENT, default unused: nothing in the engine,
navigation or controller imports this module.

Estimates the 6-DoF pose of one camera (head or right wrist) in the destination-rack frame from one depth frame,
by point-to-plane registration against the rack CAD boxes (rack_register.raycast, _tau, _tukey, _edges, _masks
are reused). A soft prior holds the camera roll and pitch to the IMU-implied attitude (sigma 0.1 deg, assumed).
Warm start from the previous frame or from a key frame.

Inputs are sensor and policy quantities only: depth, joint encoders (the policy's readings, with their own zero
offsets), IMU roll and pitch, the rack boxes from the CAD, intrinsics and the nominal mount. No truth.

Conventions: camera frame has x right, y up, looking along -z (MuJoCo). A camera ray for pixel (u, v) is
r = ((u - cx)/fx, (cy - v)/fy, -1); a valid depth z places the observed point at camera coordinates z * r.
The camera world pose is T = (R, O): world point = O + R p_cam.
"""
import numpy as np
from scipy.spatial.transform import Rotation as Rot

from . import rack_register as rr

IMU_SIG_RAD = np.radians(0.1)     # IMU roll and pitch prior (39bq; ASSUMED, as the 39bn IMU sigma)
ITERS = 15
CONV_M = 1e-6
CONV_RAD = 1e-7
MAX_RAYS = 900                    # ray budget per frame (39bq; numerical, as rack_register.MAX_RAYS)
INLIER_MIN = 60


JUMP_BASE_M = 0.03            # 39bq amendment 1 (G1): origin jump bound, base (m)
JUMP_RATE_MPS = 0.2           # 39bq amendment 1 (G1): origin jump bound, rate (m/s)
JUMP_ROT_DEG = 3.0            # 39bq amendment 1 (G1): rotation jump bound (deg)
JUMP_CAP_M = 0.10             # 39bq amendment 2 (G1 cap, below the 141 mm plate pitch): no origin jump above this


def jump_ok(R_prev, O_prev, R, O, dt):
    """Plausibility gate (39bq amendment 1, G1): the new pose is within the motion bound of the last accepted pose."""
    if np.linalg.norm(O - O_prev) > min(JUMP_BASE_M + JUMP_RATE_MPS * max(dt, 0.), JUMP_CAP_M):
        return False
    ang = np.degrees(np.linalg.norm(Rot.from_matrix(R_prev.T @ R).as_rotvec()))
    return bool(ang <= JUMP_ROT_DEG)


def rot_exp(w):
    return Rot.from_rotvec(w).as_matrix()


def level_pose(pol, joints, roll, pitch):
    """Level-frame kinematics: pelvis at the origin with IMU roll and pitch, yaw zero. Returns the policy model
    data after kinematics (camera and body poses are read by the caller)."""
    d = pol['data']
    d.qpos[:] = 0.
    d.qpos[3:7] = rr._level_quat(roll, pitch)
    d.qpos[7:50] = np.asarray(joints, float)
    import mujoco as mj
    mj.mj_kinematics(pol['model'], d)
    mj.mj_camlight(pol['model'], d)
    return d


def cam_pose_level(pol, joints, roll, pitch, cam):
    """(R, p) of a camera in the level frame from the policy encoders and IMU roll and pitch."""
    d = level_pose(pol, joints, roll, pitch)
    c = d.cam(cam)
    return np.array(c.xmat, float).reshape(3, 3), np.array(c.xpos, float)


def body_pose_level(pol, joints, roll, pitch, body):
    d = level_pose(pol, joints, roll, pitch)
    b = d.body(body)
    return np.array(b.xmat, float).reshape(3, 3), np.array(b.xpos, float)


def camera_rays(depth, K, keep):
    """Camera-frame rays and depths of valid, kept, non-edge pixels, subsampled to MAX_RAYS."""
    depth = np.asarray(depth, np.float32)
    valid = (depth > .15) & (depth < 3.)
    edge = rr._edges(depth, valid)
    v, u = np.nonzero(valid & ~edge & keep)
    if len(u) > MAX_RAYS:
        sel = np.linspace(0, len(u) - 1, MAX_RAYS).astype(int)
        u, v = u[sel], v[sel]
    z = depth[v, u].astype(float)
    r = np.column_stack(((u - K[0, 2]) / K[0, 0], (K[1, 2] - v) / K[1, 1], -np.ones(len(u))))
    return r, z


def keep_mask(robot, pol, joints, roll, pitch, depth, hand_T_part=None):
    """Robot-only and held-part masks from the policy's own kinematics (rack_register._masks)."""
    fr = rr.Frame(depth=depth, joints=np.asarray(joints, float), height_m=0., roll_rad=float(roll),
                  pitch_rad=float(pitch), hand_T_part=hand_T_part)
    level_pose(pol, joints, roll, pitch)     # 39bq review fix: masks need the current kinematics
    valid_in = np.where((depth > .15) & (depth < 3.), depth, 0.).astype(np.float32)
    return rr._masks(robot, pol, fr, valid_in)


def fit_pose(rack, r, z, R0, O0, R_imu, sig_rot=IMU_SIG_RAD, iters=ITERS):
    """6-DoF Gauss-Newton, point-to-plane against the rack boxes, Tukey IRLS (scale from rack_register._tau).
    Parameters: O (camera origin, world) and R (camera rotation, world), updated as O + dO and exp(dw) R.
    Prior: the world roll and pitch of R (x and y components of log(R R_imu^T)) against R_imu, sigma sig_rot.
    Returns dict(R, O, ok, reason, rms, n_inl, share, sig_t_m, sig_r_rad, iters)."""
    R = np.array(R0, float)
    O = np.array(O0, float)
    tau = rr._tau(z)
    sig_d = tau / rr.TAU_K                     # depth sigma per ray (39bn, as the residual scale)
    Jp = np.zeros((2, 6))
    Jp[0, 3] = 1.
    Jp[1, 4] = 1.
    wp = 1. / sig_rot ** 2
    last = None
    for it in range(iters):
        Dw = r @ R.T
        t, n = rr.raycast(rack, O, Dw)
        fin = np.isfinite(t)
        a = z[:, None] * Dw                    # observed point minus origin
        Q = O + np.where(fin, t, 0.)[:, None] * Dw
        P = O + a
        res = np.sum(n * (P - Q), axis=1)
        agree = fin & (np.abs(z - t) <= tau)
        w = rr._tukey(res, tau) * fin / sig_d ** 2
        J = np.column_stack((n, np.cross(a, n)))   # d(residual)/d(dO, dw)
        A = (J * w[:, None]).T @ J
        g = (J * w[:, None]).T @ res
        e_rot = Rot.from_matrix(R @ R_imu.T).as_rotvec()   # world rotation error of the prior
        A = A + wp * Jp.T @ Jp
        g = g + wp * Jp.T @ e_rot[:2]
        n_inl = int(agree.sum())
        try:
            delta = -np.linalg.solve(A, g)
        except np.linalg.LinAlgError:
            return dict(ok=False, reason='singular', n_inl=n_inl, iters=it)
        O = O + delta[:3]
        R = rot_exp(delta[3:]) @ R
        last = (A, res, agree, fin, n_inl)
        if np.linalg.norm(delta[:3]) < CONV_M and np.linalg.norm(delta[3:]) < CONV_RAD:
            break
    A, res, agree, fin, n_inl = last
    info = depth_info(rack, r, z, R, O)
    # 39bq review fix: the inlier rule is applied at the converged pose, not at the warm start
    if info['n_inl'] < INLIER_MIN:
        return dict(ok=False, reason='too_few_inliers:%d' % info['n_inl'], R=R, O=O, iters=it + 1, **info)
    return dict(ok=True, reason='', R=R, O=O, iters=it + 1, **info)


def depth_info(rack, r, z, R, O):
    """Depth-only information at a pose (no prior): per-axis 1-sigma of the camera pose (m, rad), inlier count,
    inlier RMS (m) and inlier share. Also the number of rays that hit each face class (|n| dominant axis)."""
    Dw = r @ R.T
    t, n = rr.raycast(rack, O, Dw)
    fin = np.isfinite(t)
    a = z[:, None] * Dw
    Q = O + np.where(fin, t, 0.)[:, None] * Dw
    res = np.sum(n * ((O + a) - Q), axis=1)
    tau = rr._tau(z)
    agree = fin & (np.abs(z - t) <= tau)
    sig_d = tau / rr.TAU_K
    J = np.column_stack((n, np.cross(a, n)))
    Ad = (J * (agree / sig_d ** 2)[:, None]).T @ J
    try:
        sig = np.sqrt(np.maximum(np.diag(np.linalg.inv(Ad)), 0.))
    except np.linalg.LinAlgError:
        sig = np.full(6, np.nan)
    ax = np.argmax(np.abs(n), axis=1)
    cls = dict(x_faces=int(np.sum(agree & (ax == 0))), y_faces=int(np.sum(agree & (ax == 1))),
               z_faces=int(np.sum(agree & (ax == 2))))
    n_in = int(agree.sum())
    rms = float(np.sqrt(np.mean(res[agree] ** 2))) if n_in else float('nan')
    return dict(n_inl=n_in, rms=rms, share=float(n_in / max(len(z), 1)), sig_t_m=sig[:3], sig_r_rad=sig[3:],
                face_classes=cls, hit_share=float(fin.mean()) if len(fin) else 0.)


def hand_from_camera(T_cam_world, T_cam_hand):
    """World pose of the hand from the camera pose and the camera-to-hand transform (4x4 each)."""
    return T_cam_world @ T_cam_hand


def make_T(R, p):
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = p
    return T


def inv_T(T):
    Ti = np.eye(4)
    Ti[:3, :3] = T[:3, :3].T
    Ti[:3, 3] = -T[:3, :3].T @ T[:3, 3]
    return Ti
