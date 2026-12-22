"""One-time head-camera calibration per shift (NOTES 39bp task B). DEVELOPMENT; offline; not wired to the policy.

Unknown: the head camera pose in the torso_link frame (X, a 4x4 torso_link <- camera transform: 6 numbers).
Observable: the robot's own right arm and hand (CAD in the robot model; joint encoders give the arm pose
relative to torso_link), seen by the head camera at K free-space arm poses with the arm settled. The rack is
not used: its pose in the torso frame depends on the base pose that the registration estimates, so the mount
and the base cannot be separated with it (39bp, task B).

Policy side (this module, the only part the policy may run): depth frames, encoder readings, the nominal robot
model (XML), the stance joints. It takes arm pixels by a render of the arm group at the nominal camera, and
fits X by trust-region least squares on the depth residual along each ray against the first hit on the arm's visual
meshes (MuJoCo ray cast; XML group 1, the geometry a camera sees; the collision geoms of group 4 are not used), with the
analytic point-to-plane Jacobian (39bs). QA is grouped leave-6-poses-out (5 folds).

Sim side (evaluator and sensor only, never imported by the policy): the mount draw (navigation._head_extrinsic
distribution), the encoder zero offsets and link tolerances (ASSUMED magnitudes, per shift), the encoder reading
noise (ASSUMED), depth noise (navigation._sensor_depth), and the truth X used for the evaluator record.

Limit (stated): contact generation is disabled in both models (collision buffers overflow at standing
stances in this model); self-collision of the sampled arm poses is therefore not checked. The poses are
limited to joint ranges with the hand in the image at 0.35 to 0.85 m; the report states this.

Usage (dev): see the study driver; calibrate(...) and load_head_calibration(...) are the interfaces.
"""
import hashlib
import json
from pathlib import Path

import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation

from . import navigation as nav
from .rack_register import _edges
from .vision import intrinsics

SCHEMA = 'head_calibration/1'
CAMERA = 'g1_head_rgb'
TORSO = 'torso_link'
ARM_ROOT = 'right_shoulder_pitch_link'
HAND = 'right_wrist_yaw_link'
ARM_JOINTS = ['right_shoulder_pitch_joint', 'right_shoulder_roll_joint', 'right_shoulder_yaw_joint',
              'right_elbow_joint', 'right_wrist_roll_joint', 'right_wrist_pitch_joint', 'right_wrist_yaw_joint']
IMG_HW = (270, 480)
N_POSES = 30
MAX_ATTEMPTS = 3
RAYS_PER_POSE = 500
ITERS = 40
FD_STEP = 1e-3               # finite-difference step of the HEAD solver (39bp amendment 3); unused since 39bs
TUKEY_M = 0.006
GRAZE_ND = 0.1               # 39bs: rays with |n.D| below this get no derivative (plane approximation weakest there)
FIT_LOSS = 'soft_l1'           # scipy loss for the depth residuals (f_scale TUKEY_M)
ARM_MASK_M = 0.02
SIL_PX = 3
STEP_T_M = 2e-4
STEP_R_RAD = np.radians(0.02)
QA_MED_MM = 1.5               # a priori (39bp task B; as the wrist calibration)
QA_MAX_MM = 3.0
QA_FOLDS = 5               # grouped leave-6-poses-out (39bp amendment 1)
# ASSUMED magnitudes (not measured; 39bp task B). Encoder reading noise per capture, encoder zero offset per
# joint per shift (systematic: not averaged by poses), link tolerance per arm body per shift (sensor copy only).
ENC_NOISE_RAD = np.radians(0.05)
ENC_ZERO_RAD = np.radians(0.2)
LINK_POS_M = 0.001
LINK_ROT_RAD = np.radians(0.2)
SPEED_RAD_S = 0.5             # ASSUMED joint speed for the time estimate
SETTLE_S = 0.5                # settle before each capture (latency: zero by construction, arm stationary)
# 39bp amendment 3: pixel gates. A pose with fewer arm pixels is dropped (not the attempt); the sampler keeps only
# poses whose predicted arm pixels (nominal render, policy side) pass VIS_PX_CAND. An attempt needs MIN_KEPT_POSES.
MIN_POSE_PX = 1500
VIS_PX_CAND = 1500
MIN_KEPT_POSES = 20


def _load(xml_path):
    """MuJoCo model with a 1 GiB arena: extreme arm poses produce contact buffers above the default stack."""
    spec = mj.MjSpec.from_file(str(xml_path))
    spec.memory = 1024 ** 3
    m = spec.compile()
    m.opt.disableflags |= mj.mjtDisableBit.mjDSBL_CONTACT   # kinematics and rendering only (see module note)
    return m


def _subtree_bodies(m, root_name):
    root = m.body(root_name).id
    out = set()
    for b in range(m.nbody):
        x = b
        while x != 0:
            if x == root:
                out.add(b)
                break
            x = m.body_parentid[x]
    return out


def _arm_bodies(m):
    root = m.body(ARM_ROOT).id
    out = set()
    for b in range(m.nbody):
        x = b
        while x != 0:
            if x == root:
                out.add(b)
                break
            x = m.body_parentid[x]
    return out


def _quat_to_R(q_wxyz):
    return Rotation.from_quat([q_wxyz[1], q_wxyz[2], q_wxyz[3], q_wxyz[0]]).as_matrix()


def _R_to_quat(R):
    x, y, z, w = Rotation.from_matrix(R).as_quat()
    return np.array([w, x, y, z])


class ArmModel:
    """Policy-side model of the right arm, the head camera and the nominal extrinsic (torso_link <- camera)."""

    def __init__(self, xml_path, arm_groups=(1,)):
        m = _load(xml_path)
        arm_b = _arm_bodies(m)
        arm_g = np.array([g for g in range(m.ngeom) if m.geom_bodyid[g] in arm_b and int(m.geom_group[g]) in arm_groups],
                         int)
        m.geom_group[:] = 5
        m.geom_group[arm_g] = 0      # XML group 1 (visual meshes) by default: what the head camera sees
        self.m = m
        self.d = mj.MjData(m)
        self.cam = m.camera(CAMERA).id
        self.torso = m.body(TORSO).id
        self.hand = m.body(HAND).id
        self.qadr = [int(m.jnt_qposadr[m.joint(n).id]) for n in ARM_JOINTS]
        self.K = intrinsics(IMG_HW)
        self.X_nom = np.eye(4)
        self.X_nom[:3, :3] = _quat_to_R(m.cam_quat[self.cam])
        self.X_nom[:3, 3] = m.cam_pos[self.cam]
        self.geomgroup = np.array([1, 0, 0, 0, 0, 0], np.uint8)
        self.renderer = None
        self.xml_sha = hashlib.sha256(Path(xml_path).read_bytes()).hexdigest()

    # --- kinematics -----------------------------------------------------------------------------------------
    def set_pose(self, stance43, arm7):
        d = self.d
        d.qpos[:] = 0.
        d.qpos[3] = 1.
        d.qpos[7:50] = np.asarray(stance43, float)
        for a, v in zip(self.qadr, arm7):
            d.qpos[a] = v
        mj.mj_forward(self.m, d)

    def T_torso(self):
        T = np.eye(4)
        T[:3, :3] = np.array(self.d.xmat[self.torso]).reshape(3, 3)
        T[:3, 3] = np.array(self.d.xpos[self.torso])
        return T

    def snapshot(self):
        """The joint state of the current pose. Kinematics are recomputed from it on every evaluation (a stored
        geometry state was not reliable across evaluations; see 39bp task B notes)."""
        return dict(qpos=self.d.qpos.copy())

    def restore(self, snap):
        self.d.qpos[:] = snap['qpos']
        mj.mj_kinematics(self.m, self.d)

    def hand_in_cam_nominal(self):
        Tcam = self.T_torso() @ self.X_nom
        p = np.linalg.inv(Tcam) @ np.append(np.array(self.d.xpos[self.hand]), 1.)
        return p[:3]

    # --- arm-pixel mask by the nominal render (no truth) ------------------------------------------------
    def arm_count(self):
        """Number of arm-render pixels at the nominal camera for the current state (policy side, for pose choice)."""
        if self.renderer is None:
            self.renderer = mj.Renderer(self.m, height=IMG_HW[0], width=IMG_HW[1], max_geom=8000)
        opt = mj.MjvOption()
        opt.geomgroup[:] = 0
        opt.geomgroup[0] = 1
        self.renderer.update_scene(self.d, camera=CAMERA, scene_option=opt)
        self.renderer.enable_depth_rendering()
        try:
            arm = self.renderer.render().copy()
        finally:
            self.renderer.disable_depth_rendering()
        return int(np.sum((arm > .15) & (arm < 3.)))

    def arm_pixels(self, depth, edge_ok=True):
        if self.renderer is None:
            self.renderer = mj.Renderer(self.m, height=IMG_HW[0], width=IMG_HW[1], max_geom=8000)
        opt = mj.MjvOption()
        opt.geomgroup[:] = 0
        opt.geomgroup[0] = 1
        self.renderer.update_scene(self.d, camera=CAMERA, scene_option=opt)
        self.renderer.enable_depth_rendering()
        try:
            arm = self.renderer.render().copy()
        finally:
            self.renderer.disable_depth_rendering()
        valid = (depth > .15) & (depth < 3.)
        ok = (arm > .15) & (arm < 3.) & valid & (np.abs(depth - arm) < ARM_MASK_M)
        if edge_ok:
            ok &= ~_edges(np.where(valid, depth, 0.).astype(np.float32), valid)
            # silhouette band: pixels within SIL_PX of a depth edge of the arm render are excluded (a small rotation
            # switches the hit geometry there, which made the cost piecewise with spurious minima)
            ar_v = (arm > .15) & (arm < 3.)
            ar_e = _edges(np.where(ar_v, arm, 0.).astype(np.float32), ar_v) & ar_v
            band = ar_e.copy()
            for _ in range(SIL_PX):
                b2 = band.copy()
                b2[1:, :] |= band[:-1, :]
                b2[:-1, :] |= band[1:, :]
                b2[:, 1:] |= band[:, :-1]
                b2[:, :-1] |= band[:, 1:]
                band = b2
            ok &= ~band
        v, u = np.nonzero(ok)
        return u, v, depth[v, u].astype(float)

    # --- rays from a camera pose X (torso <- camera) -------------------------------------------------------
    def _dirs(self, u, v):
        K = self.K
        r = np.column_stack(((u - K[0, 2]) / K[0, 0], (K[1, 2] - v) / K[1, 1], -np.ones(len(u))))
        return r, np.linalg.norm(r, axis=1)

    def predict(self, X, u, v, snap):
        """Parameter t (depth along the ray) to the first arm hit for each pixel; nan where no arm hit."""
        return self.predict_full(X, u, v, snap)[0]

    def predict_full(self, X, u, v, snap):
        """As predict, and the hit information for the analytic Jacobian: world ray directions D, hit distance s,
        hit normals n (world), |r| of the unnormalised pixel rays, the camera rotation and the torso rotation."""
        self.restore(snap)
        Rt = self.T_torso()[:3, :3]
        T = self.T_torso() @ X
        r, nr = self._dirs(u, v)
        Dw = r @ T[:3, :3].T
        Dw /= np.linalg.norm(Dw, axis=1)[:, None]
        n = len(u)
        geomid = np.zeros(n, np.int32)
        dist = np.zeros(n)
        normal = np.zeros(3 * n)
        mj.mj_multiRay(self.m, self.d, np.ascontiguousarray(T[:3, 3]), np.ascontiguousarray(Dw.ravel()),
                       self.geomgroup, False, -1, geomid, dist, normal, n, 3.0)
        hit = (geomid >= 0) & (dist >= 0)
        t = np.where(hit, dist / nr, np.nan)
        info = dict(D=Dw, s=dist, n=normal.reshape(n, 3), nr=nr, hit=hit, Rc=T[:3, :3], Rt=Rt, rhat=r / nr[:, None])
        return t, info


def _delta_X(X_nom, delta):
    """Perturbation of the nominal extrinsic: rotation about the camera's nominal axes (rotvec), translation in torso."""
    X = np.eye(4)
    X[:3, :3] = X_nom[:3, :3] @ Rotation.from_rotvec(delta[:3]).as_matrix()
    X[:3, 3] = X_nom[:3, 3] + delta[3:]
    return X


def _residuals(arm, obs, delta):
    """Stacked residuals (z - t) over all poses for the perturbation delta (kinematics from the snapshots)."""
    X = _delta_X(arm.X_nom, delta)
    rs = []
    for pose in obs:
        t = arm.predict(X, pose['u'], pose['v'], pose['snap'])
        rs.append(pose['z'] - t)
    return np.concatenate(rs)


def _right_jacobian(w):
    """Right Jacobian of SO(3) at the rotation vector w: Exp(w + e) = Exp(w) Exp(Jr(w) e) to first order."""
    th = np.linalg.norm(w)
    W = np.array([[0., -w[2], w[1]], [w[2], 0., -w[0]], [-w[1], w[0], 0.]])
    if th < 1e-8:
        return np.eye(3) - 0.5 * W
    return np.eye(3) - (1. - np.cos(th)) / th ** 2 * W + (th - np.sin(th)) / th ** 3 * (W @ W)


def _eval(arm, obs, delta):
    """Residuals r = z - t and their analytic Jacobian dr/ddelta, from one ray cast per pose. Point-to-plane: the hit
    point p = O + s D lies on the surface with normal n, so ds = -(n.dO + s n.dD) / (n.D), and dt = ds / |r|.
    Rotation columns: D = Rc rhat, dD = Rc (e_k x rhat) (right perturbation, as _delta_X); translation columns: dO
    is the torso rotation times the unit axis. Misses (no arm hit) give residual nan (zero in the fit) and a zero row;
    grazing rays (|n.D| < GRAZE_ND) get a zero row. The rotation columns use the right Jacobian of SO(3) at delta, since
    _delta_X adds the rotation vector (39bs). Replaces the seven-cast forward difference (39bs)."""
    X = _delta_X(arm.X_nom, delta)
    rs, Js = [], []
    E = np.eye(3)
    for pose in obs:
        t, info = arm.predict_full(X, pose['u'], pose['v'], pose['snap'])
        r = pose['z'] - t
        D, s, nrm, nr, hit = info['D'], info['s'], info['n'], info['nr'], info['hit']
        nD = np.einsum('ij,ij->i', nrm, D)
        ok = hit & (np.abs(nD) > GRAZE_ND)
        den = np.where(ok, nD * nr, 1.)
        J = np.zeros((len(t), 6))
        Jr = _right_jacobian(delta[:3])
        for k in range(3):
            dD = (info['Rc'] @ np.cross(Jr[:, k], info['rhat']).T).T
            J[:, k] = (s * np.einsum('ij,ij->i', nrm, dD)) / den
            J[:, 3 + k] = (nrm @ info['Rt'][:, k]) / den
        J[~ok] = 0.
        rs.append(r)
        Js.append(J)
    return np.concatenate(rs), np.vstack(Js)


def _jacobian(arm, obs, delta, r0, scale):
    """Forward-difference Jacobian of the residuals r = z - t: dr/ddelta = -dt/ddelta = (r_k - r_0) / h.
    Rays whose hit appears or disappears under the step get a zero derivative for that column."""
    J = np.zeros((len(r0), 6))
    for k in range(6):
        dk = delta.copy()
        dk[k] += scale[k]
        rk = _residuals(arm, obs, dk)
        diff = rk - r0
        diff[~np.isfinite(diff)] = 0.
        J[:, k] = diff / scale[k]
    return J


def _fit(arm, obs, delta0, iters=ITERS):
    """Trust-region least squares (scipy, soft-L1 loss, f_scale TUKEY_M) on the depth residuals, with the analytic
    point-to-plane Jacobian of _eval (one ray cast per pose per evaluation; the last evaluation is reused for the
    Jacobian at the same point). A plain or damped Gauss-Newton stopped 0.3 to 0.5 deg from the minimum (the hit
    geometry is piecewise); the trust-region solver with a robust loss reached 0.03 deg in the clean case (39bp task B
    notes). Covariance: Gauss-Newton on the Tukey inliers at the solution. Returns (delta, converged, cov, rms_m, n_in)."""
    from scipy.optimize import least_squares
    cache = {}

    def ev(delta):
        delta = np.asarray(delta, float)
        key = delta.tobytes()
        if cache.get('key') != key:
            cache['r'], cache['J'] = _eval(arm, obs, delta)
            cache['key'] = key
        return cache['r'], cache['J']

    def fun(delta):
        return np.nan_to_num(ev(delta)[0], nan=0.0)      # non-hit pixels contribute zero (no depth constraint)

    def jac(delta):
        return ev(delta)[1].copy()                       # scipy scales the Jacobian in place for the robust loss

    res = least_squares(fun, np.asarray(delta0, float), jac=jac, loss=FIT_LOSS,
                        f_scale=TUKEY_M, x_scale=np.array([1e-2] * 3 + [1e-3] * 3), max_nfev=iters * 10)
    delta = res.x
    r, J = ev(delta)
    ok = np.isfinite(r)
    r = r[ok]
    J = J[ok]
    w = np.where(np.abs(r) < TUKEY_M, (1. - np.clip(r / TUKEY_M, -1., 1.) ** 2) ** 2, 0.)
    inl = w > 0
    if inl.sum() < 100:
        return delta, False, None, None, int(inl.sum())
    rms = float(np.sqrt(np.sum(w[inl] * r[inl] ** 2) / np.sum(w[inl])))
    A = (J[inl] * w[inl, None]).T @ J[inl]
    cov = np.linalg.inv(A) * rms ** 2
    return delta, res.status > 0, cov, rms, int(inl.sum())


def _pose_obs(arm, capture_pose, stance, arm7_enc, depth):
    """Policy-side observation of one capture: arm pixels, depth, the kinematic snapshot at the encoder reading."""
    arm.set_pose(stance, arm7_enc)
    u, v, z = arm.arm_pixels(depth)
    n_raw = len(z)
    if len(z) > RAYS_PER_POSE:
        sel = np.linspace(0, len(z) - 1, RAYS_PER_POSE).astype(int)
        u, v, z = u[sel], v[sel], z[sel]
    return dict(u=u, v=v, z=z, arm=np.asarray(arm7_enc, float), stance=np.asarray(stance, float), n_arm=n_raw,
                snap=arm.snapshot())


def sample_poses(arm, stance, seed, n_poses=N_POSES, n_cand=600):
    """Free-space right-arm poses, the hand inside the image at 0.35 to 0.85 m (nominal camera), no arm contact,
    chosen by farthest-point spread over image position, depth and joint configuration. Policy-side only."""
    rng = np.random.default_rng([seed, 0xCA1])
    lo = np.array([m_range[0] for m_range in _joint_ranges(arm)])
    hi = np.array([m_range[1] for m_range in _joint_ranges(arm)])
    span = hi - lo
    cands = []
    tries = 0
    while len(cands) < n_cand and tries < 40 * n_cand:
        tries += 1
        q = lo + span * rng.uniform(0.1, 0.9, len(lo))
        arm.set_pose(stance, q)
        p = arm.hand_in_cam_nominal()
        depth = -p[2]
        if not (0.35 < depth < 0.85):
            continue
        uu = arm.K[0, 0] * p[0] / depth + arm.K[0, 2]
        vv = arm.K[1, 2] - arm.K[1, 1] * p[1] / depth
        if not (0.1 * IMG_HW[1] < uu < 0.9 * IMG_HW[1] and 0.1 * IMG_HW[0] < vv < 0.9 * IMG_HW[0]):
            continue
        if arm.arm_count() < VIS_PX_CAND:
            continue
        cands.append((np.array([uu / IMG_HW[1], vv / IMG_HW[0], depth / 0.5]), q))
    if len(cands) < n_poses:
        return None
    F = np.array([np.concatenate((c[0], 0.5 * (c[1] - lo) / span)) for c in cands])
    chosen = [int(np.argmin(np.linalg.norm(F - F.mean(0), axis=1)))]
    dmin = np.linalg.norm(F - F[chosen[0]], axis=1)
    while len(chosen) < n_poses:
        i = int(np.argmax(dmin))
        chosen.append(i)
        dmin = np.minimum(dmin, np.linalg.norm(F - F[i], axis=1))
    return [cands[i][1] for i in chosen]


def _joint_ranges(arm):
    out = []
    for a in arm.qadr:
        jid = int(np.where(arm.m.jnt_qposadr == a)[0][0])
        out.append(arm.m.jnt_range[jid].copy())
    return out


def motion_time_s(poses):
    """Computed time: greedy nearest-neighbour path through the poses at SPEED_RAD_S, plus settling per capture."""
    P = np.array(poses)
    order = [0]
    left = set(range(1, len(P)))
    path = 0.
    while left:
        last = order[-1]
        nxt = min(left, key=lambda j: np.max(np.abs(P[j] - P[last])))
        path += np.max(np.abs(P[nxt] - P[last])) / SPEED_RAD_S
        order.append(nxt)
        left.remove(nxt)
    return path + SETTLE_S * len(P)


def calibrate(arm, capture, stance, seed, attempts=MAX_ATTEMPTS):
    """Run the calibration. capture(poses) is the sensor side: returns, per pose, (depth image, encoder reading of the
    right arm) for the true arm angles of that pose. Returns a dict with ok, X, cov, qa and the attempt log."""
    log = []
    time_total = 0.                       # 39bs: every sampled pose of every attempt, dropped poses included
    for a in range(attempts):
        poses = sample_poses(arm, stance, seed + 1000 * a)
        if poses is None:
            log.append(dict(attempt=a, ok=False, reason='pose_sampling', time_s=0.))
            continue
        time_att = motion_time_s(poses)
        time_total += time_att
        caps = capture(poses)
        obs = [_pose_obs(arm, p, stance, enc, depth) for (depth, enc), p in zip(caps, poses)]
        keep = [i for i, o in enumerate(obs) if o['n_arm'] >= MIN_POSE_PX]
        if len(keep) < MIN_KEPT_POSES:
            log.append(dict(attempt=a, ok=False, reason='too_few_arm_pixels', kept=len(keep),
                            n=[o['n_arm'] for o in obs], time_s=time_att))
            continue
        obs = [obs[i] for i in keep]
        poses = [poses[i] for i in keep]
        delta, conv, cov, rms, n_in = _fit(arm, obs, np.zeros(6))
        if cov is None:
            log.append(dict(attempt=a, ok=False, reason='fit_failed', n_in=n_in, time_s=time_att))
            continue
        # QA (39bp amendment 1): grouped leave-6-poses-out, 5 folds; each held-out pose is predicted with the fit of
        # the other folds, and its median absolute depth residual (mm) is the QA statistic.
        folds = [list(range(f, len(obs), QA_FOLDS)) for f in range(QA_FOLDS)]
        loo = np.full(len(obs), np.inf)
        for fold in folds:
            rest = [o for i, o in enumerate(obs) if i not in fold]
            dl, cf, cov_f, _, _ = _fit(arm, rest, np.zeros(6))      # fresh start: no held-out information
            if cov_f is None or not cf:
                continue                                              # a failed fold leaves its poses at inf
            X = _delta_X(arm.X_nom, dl)
            for i in fold:
                t = arm.predict(X, obs[i]['u'], obs[i]['v'], obs[i]['snap'])
                r = np.abs(obs[i]['z'] - t)
                r = r[np.isfinite(r)]
                loo[i] = float(np.median(r) * 1000.) if len(r) > 0.5 * len(obs[i]['z']) else np.inf
        qa = dict(median_mm=float(np.median(loo)), max_mm=float(np.max(loo)), per_pose_mm=[float(v) for v in loo],
                  folds=QA_FOLDS, passed=bool(np.median(loo) <= QA_MED_MM and np.max(loo) <= QA_MAX_MM
                                              and np.isfinite(loo).all()))
        # inflation (39bp amendment 3): held-out median residual over the fit's inlier rms, both in mm (the earlier
        # ratio mixed the rotation block in rad^2 with depth residuals in mm)
        infl = max(1., 1.4826 * float(qa['median_mm']) / max(float(rms * 1000.), 1e-9))
        ok_attempt = bool(qa['passed'] and conv)
        log.append(dict(attempt=a, ok=ok_attempt, converged=bool(conv), rms_mm=float(rms * 1000.), n_in=n_in, qa=qa,
                        inflation=infl, dropped_poses=len(caps) - len(keep), time_s=time_att))
        n_used = a + 1
        if ok_attempt:
            return dict(ok=True, X=_delta_X(arm.X_nom, delta), cov=cov * infl ** 2, qa=qa, inflation=infl,
                        attempts_used=n_used, log=log, poses=[list(map(float, p)) for p in poses],
                        pose_arrays=[np.asarray(p, float) for p in poses], time_s=time_total,
                        obs_meta=[dict(u=o['u'], v=o['v'], z=o['z'], enc=o['arm']) for o in obs])
    return dict(ok=False, X=None, cov=None, qa=None, attempts_used=attempts, log=log, time_s=time_total)


def record(result, arm):
    """Policy-visible record (schema head_calibration/1). No truth, no seed, no simulator state."""
    if not result['ok']:
        raise ValueError('no record for a failed calibration')
    X = np.asarray(result['X'], float)
    pose_sha = hashlib.sha256(json.dumps(result['poses']).encode()).hexdigest()
    return dict(schema=SCHEMA, procedure='39bp task B (amendments 1 and 3; 39bs: analytic point-to-plane Jacobian, visual meshes only): free-space right-arm poses with arm pixels '
                                         'gated per pose, trust-region fit on arm-depth residuals, grouped 5-fold QA '
                                         '1.5/3.0 mm median/max, up to 3 attempts, covariance inflation',
                attempts_used=int(result['attempts_used']), qa=dict(median_mm=result['qa']['median_mm'],
                max_mm=result['qa']['max_mm'], passed=True), inflation=float(result['inflation']),
                X=X.tolist(), cov=np.asarray(result['cov']).tolist(), model_sha256=arm.xml_sha,
                poses_sha256=pose_sha, n_poses=len(result['poses']))


def load_head_calibration(path, xml_path):
    """Read and validate calibration.json for the robot model at xml_path. Refuses on schema, QA, hash mismatch or a
    non-rigid X. Returns (X, cov)."""
    d = json.loads(Path(path).read_text())
    if set(d) != {'schema', 'procedure', 'attempts_used', 'qa', 'inflation', 'X', 'cov', 'model_sha256', 'poses_sha256',
                  'n_poses'} or d['schema'] != SCHEMA:
        raise ValueError('head calibration: unexpected schema')
    if d['qa'].get('passed') is not True:
        raise ValueError('head calibration did not pass its QA')
    sha = hashlib.sha256(Path(xml_path).read_bytes()).hexdigest()
    if d['model_sha256'] != sha:
        raise ValueError('head calibration: robot model hash mismatch')
    X = np.asarray(d['X'], float)
    cov = np.asarray(d['cov'], float)
    if X.shape != (4, 4) or not np.allclose(X[:3, :3].T @ X[:3, :3], np.eye(3), atol=1e-6) or not np.isfinite(X).all():
        raise ValueError('head calibration: X is not a rigid transform')
    if cov.shape != (6, 6) or not np.allclose(cov, cov.T, atol=1e-12) or np.linalg.eigvalsh(cov).min() < -1e-12:
        raise ValueError('head calibration: invalid covariance')
    return X, cov


# --- sim side (evaluator and sensor only) ---------------------------------------------------------------------
def shift_zero43(shift):
    """Per-shift encoder zero offsets for all 43 joints (ASSUMED magnitude ENC_ZERO_RAD). The single source for the
    calibration sensor and the study, so one shift has one set of zeros (39bp amendment 3 review)."""
    return np.random.default_rng([shift, 0xE43]).normal(0., ENC_ZERO_RAD, 43)


def draw_mount(seed):
    """Head camera mounting draw, the same distribution and composition as navigation._head_extrinsic."""
    rng = np.random.default_rng([seed, 0x5E1])
    rot = np.radians(rng.uniform(-nav.EXTRINSIC_ROT_DEG, nav.EXTRINSIC_ROT_DEG, 3))
    trans = rng.uniform(-nav.EXTRINSIC_TRANS_M, nav.EXTRINSIC_TRANS_M, 3)
    return rot, trans


class SensorSide:
    """Simulator copy of the robot: mount draw, link tolerances and encoder offsets for one shift; renders depth."""

    def __init__(self, xml_path, shift_seed, stance43, f_px=None, render_groups=(1,)):
        self.m = _load(xml_path)
        self.m.vis.quality.offsamples = 0     # sensor copy only: no antialiasing offset of the depth sample (39bn defect 6)
        self.d = mj.MjData(self.m)
        self.cam = self.m.camera(CAMERA).id
        self.nom_pos = self.m.cam_pos[self.cam].copy()
        self.nom_quat = self.m.cam_quat[self.cam].copy()
        rng = np.random.default_rng([shift_seed, 0xE11])
        self.rot, self.trans = draw_mount(shift_seed)
        qe = np.array([1., 0., 0., 0.])
        for axis, ang in zip(np.eye(3), self.rot):
            q = np.zeros(4)
            mj.mju_axisAngle2Quat(q, axis, ang)
            tmp = np.zeros(4)
            mj.mju_mulQuat(tmp, qe, q)
            qe = tmp
        quat = np.zeros(4)
        mj.mju_mulQuat(quat, self.nom_quat.copy(), qe)
        self.m.cam_quat[self.cam] = quat
        self.m.cam_pos[self.cam] = self.nom_pos + self.trans
        self.X_true = np.eye(4)
        self.X_true[:3, :3] = _quat_to_R(quat)
        self.X_true[:3, 3] = self.nom_pos + self.trans
        self.zero = shift_zero43(shift_seed)[[int(self.m.jnt_qposadr[self.m.joint(n).id]) - 7 for n in ARM_JOINTS]]
        robot_b = _subtree_bodies(self.m, 'pelvis')
        # render only the robot's visual meshes (XML group 1): the camera sees the visual meshes, not the collision
        # geoms (XML group 4). The rack is not drawn (39bp amendment 3).
        rg = np.array([g for g in range(self.m.ngeom) if self.m.geom_bodyid[g] in robot_b
                       and int(self.m.geom_group[g]) in render_groups], int)
        self.m.geom_group[:] = 5
        self.m.geom_group[rg] = 0
        for b in sorted(_arm_bodies(self.m)):
            self.m.body_pos[b] = self.m.body_pos[b] + rng.normal(0., LINK_POS_M, 3)
            dR = Rotation.from_rotvec(rng.normal(0., LINK_ROT_RAD, 3)).as_matrix()
            self.m.body_quat[b] = _R_to_quat(_quat_to_R(self.m.body_quat[b]) @ dR)
        self.stance = np.asarray(stance43, float)
        self.f_px = float(intrinsics(IMG_HW)[0, 0]) if f_px is None else f_px
        self.renderer = mj.Renderer(self.m, height=IMG_HW[0], width=IMG_HW[1], max_geom=8000)
        self.rng = rng

    def _set(self, arm7):
        d = self.d
        d.qpos[:] = 0.
        d.qpos[3] = 1.
        d.qpos[7:50] = self.stance
        qadr = [int(self.m.jnt_qposadr[self.m.joint(n).id]) for n in ARM_JOINTS]
        for a, v in zip(qadr, arm7):
            d.qpos[a] = v
        mj.mj_forward(self.m, d)

    def capture_all(self, poses):
        """Per pose: depth image (noisy) and encoder reading (true angles + zero offset + reading noise)."""
        out = []
        for p in poses:
            self._set(p)
            opt = mj.MjvOption()
            opt.geomgroup[:] = 0
            opt.geomgroup[0] = 1
            self.renderer.update_scene(self.d, camera=CAMERA, scene_option=opt)
            self.renderer.enable_depth_rendering()
            clean = self.renderer.render().copy()
            self.renderer.disable_depth_rendering()
            depth = nav._sensor_depth(clean, self.rng, self.f_px)
            enc = np.asarray(p, float) + self.zero + self.rng.normal(0., ENC_NOISE_RAD, len(p))
            out.append((depth, enc))
        return out


def pose_error(X_est, X_true, dists=(0.6, 1.2)):
    """Residual extrinsic error: rotation (deg), translation (mm), and induced point error (mm) at the given
    distances on the optical axis and at 20 deg off it (camera frame)."""
    dR = X_est[:3, :3].T @ X_true[:3, :3]
    rot_deg = float(np.degrees(np.linalg.norm(Rotation.from_matrix(dR).as_rotvec())))
    trans_mm = float(np.linalg.norm(X_est[:3, 3] - X_true[:3, 3]) * 1000.)
    pts = {}
    for d in dists:
        for name, q in (('axis', np.array([0., 0., -d])),
                        ('off20', d * np.array([np.sin(np.radians(20.)), 0., -np.cos(np.radians(20.))]))):
            pe = (X_est[:3, :3] @ q + X_est[:3, 3]) - (X_true[:3, :3] @ q + X_true[:3, 3])
            pts['%s_%.1fm_mm' % (name, d)] = float(np.linalg.norm(pe) * 1000.)
    return dict(rot_deg=rot_deg, trans_mm=trans_mm, point=pts)


def _bodyT(d, m, name):
    b = m.body(name).id
    T = np.eye(4)
    T[:3, :3] = np.array(d.xmat[b]).reshape(3, 3)
    T[:3, 3] = np.array(d.xpos[b])
    return T


def hand_point_error(arm, sens, stance, X_est, obs_meta, pose_arrays):
    """ADDITIONAL metric (39bp amendment 3, not the pre-registered one): error of the arm-surface points, expressed in
    the right hand frame as the policy computes it (policy FK from the encoder readings, estimated camera X_est)
    against the simulator truth (true joints and links, true camera). Constant arm errors do not cancel here.
    Returns median and p95 of the point error in mm over all kept poses."""
    K = arm.K
    errs = []
    for o, q in zip(obs_meta, pose_arrays):
        pc = np.column_stack(((o['u'] - K[0, 2]) / K[0, 0] * o['z'], (K[1, 2] - o['v']) / K[1, 1] * o['z'], -o['z'],
                              np.ones(len(o['z']))))
        sens._set(q)
        Ht_inv = np.linalg.inv(_bodyT(sens.d, sens.m, HAND))
        P_true = (Ht_inv @ _bodyT(sens.d, sens.m, TORSO) @ np.asarray(sens.X_true) @ pc.T).T[:, :3]
        arm.set_pose(stance, o['enc'])
        Hp_inv = np.linalg.inv(_bodyT(arm.d, arm.m, HAND))
        P_est = (Hp_inv @ arm.T_torso() @ np.asarray(X_est) @ pc.T).T[:, :3]
        errs.append(np.linalg.norm(P_est - P_true, axis=1) * 1000.)
    e = np.concatenate(errs)
    return dict(median_mm=float(np.median(e)), p95_mm=float(np.percentile(e, 95)), n=int(len(e)))

