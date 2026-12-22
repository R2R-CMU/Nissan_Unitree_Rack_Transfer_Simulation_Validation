"""Whole-rack registration of head depth to a rack CAD model (NOTES 39bn). DEVELOPMENT, default unused.

Estimates the robot base pose (x, y, yaw) in the workcell frame from head-depth frames, by point-to-plane
registration of the depth points to the rack boxes (the whole rack, not the front plane only).

Entry point (the only one):

    register_base(frames, rack, robot, stand_m, thresholds=DEFAULT_THRESHOLDS) -> dict

frames: sequence of Frame (depth, joints, height_m, roll_rad, pitch_rad, hand_T_part); no other fields.
rack:   Rack (box centres and half sizes in the workcell frame). The caller builds it from its own CAD model;
        this module knows no rack or slot names.
robot:  Robot (policy-side robot model XML, camera, hand and held-part body names, robot root body for the
        robot mask). The model is loaded from its XML path; no simulator object is accepted.
stand_m: commanded stand-off in metres (the policy's own plan); sets only the coarse x centre.

Inputs are sensor and policy quantities only. No truth, segmentation, object identifier, odometry or fitted
constant. A value that cannot be measured is refused (ok False with a reason). There is no fallback.

Conventions: the level frame L has its origin at the pelvis and attitude Ry(pitch) Rx(roll) (the composition
the simulator uses for its posture quaternion, yaw zero). The base pose (x, y, yaw) gives world points
P = b + Rz(yaw) p_L with b = (x, y, height_m). Depth z is the distance along the ray (camera -z axis).
"""
from dataclasses import dataclass, field
from typing import Optional, Sequence

import mujoco as mj
import numpy as np
from scipy.spatial import cKDTree

from .vision import intrinsics

IMG_HW = (270, 480)
F_PX = float(intrinsics(IMG_HW)[0, 0])
NOISE_FLOOR_M = 0.0006        # nominal depth noise (as NOMINAL_NOISE in unloaded_dock)
NOISE_DISP_PX = 0.08
NOISE_BASELINE_M = 0.07
TAU_FLOOR_M = 0.006           # residual scale floor
TAU_K = 3.0                   # residual scale in noise sigmas
COARSE_YAW_DEG = np.arange(-40.0, 10.0 + 1e-9, 2.5)
COARSE_X_M = np.arange(-0.10, 0.10 + 1e-9, 0.05)      # around the commanded stand
COARSE_Y_M = np.arange(-0.10, 0.10 + 1e-9, 0.02)      # around the lateral origin of the level frame
COARSE_PTS = 150              # pooled points scored at the coarse stage
COARSE_TOL_M = 0.012
MAX_RAYS = 600               # rays per frame used by refinement and scoring
ITERS = 15
STEP_M = 2e-4
STEP_RAD = np.radians(0.02)
PITCH_M = 0.141               # plate lattice pitch of the destination CAD (alias spacing)
ALIAS_MIN_DY_M = 0.05         # a refinement from a pitch offset that lands within this of the best is not an alias
MODE_DY_M = 0.03
MODE_DYAW_DEG = 2.0
FRAMES_MIN = 2
POINTS_MIN = 200
EDGE_M = 0.03                 # depth jump to a 4-neighbour (or a dropout neighbour) that marks a pixel as an edge


@dataclass(frozen=True)
class Thresholds:
    """Refusal thresholds. Set a priori (NOTES 39bn); changed only by a dated amendment."""
    r_max_m: float = 0.003
    f_min: float = 0.5
    sig_x_max_m: float = 0.005
    sig_y_max_m: float = 0.0025
    sig_yaw_max_deg: float = 0.2
    d_xy_m: float = 0.003
    d_yaw_deg: float = 0.3
    m_alias: float = 0.05


DEFAULT_THRESHOLDS = Thresholds()


@dataclass
class Frame:
    depth: np.ndarray                          # (H, W) metres; 0 or out of range is invalid
    joints: np.ndarray                         # (43,) encoder joints in model order
    height_m: float                            # pelvis height above the floor (encoder kinematics)
    roll_rad: float                            # IMU roll
    pitch_rad: float                           # IMU pitch (yaw is not used)
    hand_T_part: Optional[np.ndarray] = None   # 4x4 held part in the wrist frame (in-hand estimate)


@dataclass
class Rack:
    centres: np.ndarray                        # (B, 3) box centres, workcell frame
    halves: np.ndarray                         # (B, 3) box half sizes
    _tree: object = field(default=None, repr=False, compare=False)

    def surface_tree(self, spacing_m=0.006):
        """KD tree over the box faces (built once; used by the coarse score)."""
        if self._tree is None:
            pts = []
            for c, h in zip(self.centres, self.halves):
                for a in range(3):
                    o = [k for k in range(3) if k != a]
                    g = np.stack(np.meshgrid(np.arange(-h[o[0]], h[o[0]] + 1e-9, spacing_m),
                                             np.arange(-h[o[1]], h[o[1]] + 1e-9, spacing_m), indexing='ij'), -1)
                    G = g.reshape(-1, 2)
                    for side in (-1.0, 1.0):
                        P = np.zeros((len(G), 3))
                        P[:, o[0]] = G[:, 0]
                        P[:, o[1]] = G[:, 1]
                        P[:, a] = side * h[a]
                        pts.append(P + c)
            self._tree = cKDTree(np.vstack(pts))
        return self._tree


@dataclass
class Robot:
    xml_path: str
    camera: str
    hand_body: str
    held_body: str
    root_body: str = 'pelvis'
    shape: tuple = IMG_HW
    _pol: object = field(default=None, repr=False, compare=False)

    def policy(self):
        if self._pol is None:
            m = mj.MjModel.from_xml_path(str(self.xml_path))
            pelvis = m.body(self.root_body).id
            robot_bodies = set()
            for b in range(m.nbody):
                x = b
                while x != 0:
                    if x == pelvis:
                        robot_bodies.add(b)
                        break
                    x = m.body_parentid[x]
            robot_geoms = np.array([g for g in range(m.ngeom) if m.geom_bodyid[g] in robot_bodies], int)
            held_geoms = np.array([g for g in range(m.ngeom) if m.geom_bodyid[g] == m.body(self.held_body).id], int)
            m.geom_group[:] = 5
            m.geom_group[robot_geoms] = 0
            m.geom_group[held_geoms] = 1
            jid = m.body_jntadr[m.body(self.held_body).id]
            self._pol = dict(model=m, data=mj.MjData(m), held_qadr=int(m.jnt_qposadr[jid]), renderer=None)
        return self._pol


def _rz(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, -s, 0.], [s, c, 0.], [0., 0., 1.]])


def _level_quat(roll, pitch):
    """wxyz of Ry(pitch) Rx(roll)."""
    qr = np.array([np.cos(roll / 2), np.sin(roll / 2), 0., 0.])
    qp = np.array([np.cos(pitch / 2), 0., np.sin(pitch / 2), 0.])
    q = np.zeros(4)
    mj.mju_mulQuat(q, qp, qr)
    return q


def _level_pose(pol, fr):
    d, m = pol['data'], pol['model']
    d.qpos[:] = 0.
    d.qpos[3:7] = _level_quat(fr.roll_rad, fr.pitch_rad)
    d.qpos[7:50] = np.asarray(fr.joints, float)
    mj.mj_kinematics(m, d)
    mj.mj_camlight(m, d)


def _tau(z):
    sig = np.sqrt(NOISE_FLOOR_M ** 2 + (z ** 2 * NOISE_DISP_PX / (F_PX * NOISE_BASELINE_M)) ** 2)
    return np.maximum(TAU_FLOOR_M, TAU_K * sig)


def _masks(robot, pol, fr, depth):
    """Boolean keep-mask over the image after removing the robot-only and held-part-only renders (level frame)."""
    m, d = pol['model'], pol['data']
    if pol['renderer'] is None:
        pol['renderer'] = mj.Renderer(m, height=robot.shape[0], width=robot.shape[1], max_geom=8000)
    rend = pol['renderer']

    def render(group):
        opt = mj.MjvOption()
        opt.geomgroup[:] = 0
        opt.geomgroup[group] = 1
        rend.update_scene(d, camera=robot.camera, scene_option=opt)
        rend.enable_depth_rendering()
        try:
            return rend.render().copy()
        finally:
            rend.disable_depth_rendering()

    keep = depth > .15
    rob = render(0)
    ok = (rob > .15) & (rob < 3.)
    keep &= ~(ok & (np.abs(depth - rob) < 0.02))
    if fr.hand_T_part is not None:
        hb = d.body(robot.hand_body)
        T_w = np.eye(4)
        T_w[:3, :3] = np.array(hb.xmat).reshape(3, 3)
        T_w[:3, 3] = np.array(hb.xpos)
        T = T_w @ np.asarray(fr.hand_T_part, float)
        q = np.zeros(4)
        mj.mju_mat2Quat(q, T[:3, :3].ravel())
        d.qpos[pol['held_qadr']:pol['held_qadr'] + 3] = T[:3, 3]
        d.qpos[pol['held_qadr'] + 3:pol['held_qadr'] + 7] = q
        mj.mj_kinematics(m, d)
        part = render(1)
        ok = (part > .15) & (part < 3.)
        keep &= ~(ok & (np.abs(depth - part) < 0.02))
    _level_pose(pol, fr)          # restore the level pose used by the rays
    return keep


def _edges(depth, valid):
    """Pixels next to a depth discontinuity (EDGE_M to a 4-neighbour) or next to an invalid pixel. Excluded from scoring."""
    e = np.zeros(depth.shape, bool)
    for dv, du in ((1, 0), (-1, 0), (0, 1), (0, -1)):
        sh = np.zeros(depth.shape, float)
        shv = np.zeros(depth.shape, bool)
        src = np.roll(depth, (dv, du), axis=(0, 1))
        srcv = np.roll(valid, (dv, du), axis=(0, 1))
        sh[:] = src
        shv[:] = srcv
        e |= (~shv) | (np.abs(sh - depth) > EDGE_M)
    e[0, :] = e[-1, :] = e[:, 0] = e[:, -1] = True
    return e & valid


def _frame_rays(robot, pol, fr):
    """Level-frame rays of one frame after masks: (O_L, D_L, z). O_L and D_L are copies (not views of sim state)."""
    depth = np.asarray(fr.depth, np.float32)
    _level_pose(pol, fr)
    cam = pol['data'].cam(robot.camera)
    R_cam = np.array(cam.xmat, float).reshape(3, 3)
    O_L = np.array(cam.xpos, float)
    K = intrinsics(depth.shape)
    valid = (depth > .15) & (depth < 3.)
    edge = _edges(depth, valid)
    v, u = np.nonzero(valid & ~edge)
    z = depth[v, u].astype(float)
    keep_all = np.zeros(depth.shape, bool)
    keep_all[v, u] = True
    keep = _masks(robot, pol, fr, np.where(keep_all, depth, 0.).astype(np.float32))
    sel = keep[v, u]
    u, v, z = u[sel], v[sel], z[sel]
    r = np.column_stack(((u - K[0, 2]) / K[0, 0], (K[1, 2] - v) / K[1, 1], -np.ones(len(u))))
    D_L = r @ R_cam.T
    return O_L, D_L, z


def raycast(rack, O, D):
    """First hit of O + t D against the rack boxes. Returns (t, n): t is inf where there is no hit; n outward normal."""
    Dn = np.where(np.abs(D) < 1e-12, 1e-12, D)
    lo = (rack.centres - rack.halves)[:, None, :]
    hi = (rack.centres + rack.halves)[:, None, :]
    t1 = (lo - O) / Dn[None]
    t2 = (hi - O) / Dn[None]
    tmin = np.minimum(t1, t2)
    tmax = np.maximum(t1, t2)
    tnear = tmin.max(axis=2)
    tfar = tmax.min(axis=2)
    hit = (tnear <= tfar) & (tfar > 0.) & (tnear > 0.)
    tn = np.where(hit, tnear, np.inf)
    b = np.argmin(tn, axis=0)
    idx = np.arange(D.shape[0])
    t = tn[b, idx]
    ax = np.argmax(tmin[b, idx, :], axis=1)
    n = np.zeros((D.shape[0], 3))
    fin = np.isfinite(t)
    n[idx[fin], ax[fin]] = -np.sign(Dn[idx[fin], ax[fin]])
    return t, n


def _tukey(r, c):
    u = np.clip(r / c, -1., 1.)
    return np.where(np.abs(r) < c, (1. - u ** 2) ** 2, 0.)


def _pose_rays(O_L, D_L, th, h):
    b = np.array([th[0], th[1], h])
    R = _rz(th[2])
    return b + R @ O_L, D_L @ R.T, b


def _stats(rack, th, rays, h):
    """Pooled statistics at pose th over all frames' rays (M7, M8). Returns (rows, summary)."""
    rows = []
    agree_n = near_n = far_n = N = hits = 0
    rr_all, J_all = [], []
    for O_L, D_L, z in rays:
        O, D, b = _pose_rays(O_L, D_L, th, h)
        t, n = raycast(rack, O, D)
        fin = np.isfinite(t)
        tau = _tau(z)
        P = O + z[:, None] * D
        Q = O + np.where(fin, t, 0.)[:, None] * D
        r = np.sum(n * (P - Q), axis=1)
        agree = fin & (np.abs(z - t) <= tau)
        near = fin & (z < t - tau)
        far = fin & (t < z - tau)
        agree_n += int(agree.sum())
        near_n += int(near.sum())
        far_n += int(far.sum())
        N += len(z)
        hits += int(fin.sum())
        Jm = np.column_stack((n[:, 0], n[:, 1], -n[:, 0] * (P[:, 1] - b[1]) + n[:, 1] * (P[:, 0] - b[0])))
        rr_all.append(r[agree])
        J_all.append(Jm[agree])
        rows.append((O, D, b, t, n, r, Jm, fin, tau, z))
    summ = dict(S=(agree_n - near_n - far_n) / max(N, 1), agree=agree_n, near=near_n, far=far_n, N=N, hits=hits,
                share=agree_n / max(agree_n + near_n + far_n, 1))
    rr = np.concatenate(rr_all) if rr_all else np.zeros(0)
    J = np.vstack(J_all) if J_all else np.zeros((0, 3))
    summ['n_inl'] = int(len(rr))
    if len(rr) < 50:
        summ.update(rms=None, sig=None)
        return rows, summ
    summ['rms'] = float(np.sqrt(np.mean(rr ** 2)))
    try:
        cov = np.linalg.inv(J.T @ J) * summ['rms'] ** 2
        summ['sig'] = np.sqrt(np.maximum(np.diag(cov), 0.))
    except np.linalg.LinAlgError:
        summ.update(rms=None, sig=None)
    return rows, summ


def _refine(rack, theta0, rays, h):
    """Gauss-Newton on point-to-plane residuals with Tukey IRLS over all rays (M5). Returns (theta, converged, summary)."""
    th = np.array(theta0, float)
    converged = False
    for _ in range(ITERS):
        rows, _ = _stats(rack, th, rays, h)
        A = np.zeros((3, 3))
        g = np.zeros(3)
        n_w = 0
        for (O, D, b, t, n, r, Jm, fin, tau, z) in rows:
            w = _tukey(r, tau) * fin
            n_w += int(np.sum(w > 0))
            A += (Jm * w[:, None]).T @ Jm
            g += (Jm * w[:, None]).T @ r
        if n_w < 50 or np.linalg.cond(A) > 1e12:
            return th, False, None
        delta = -np.linalg.solve(A, g)
        th = th + delta
        if abs(delta[0]) < STEP_M and abs(delta[1]) < STEP_M and abs(delta[2]) < STEP_RAD:
            converged = True
            break
    _, summ = _stats(rack, th, rays, h)
    if summ.get('rms') is None:
        return th, converged, None
    summ['theta'] = th
    return th, converged, summ


def _box_dist(P, rack):
    """Distance from points P (..., 3) to the nearest rack box surface (exact box signed distance, minimum over boxes).
    Returns the array of shape P.shape[:-1]."""
    q = np.abs(P[..., None, :] - rack.centres) - rack.halves
    outside = np.linalg.norm(np.maximum(q, 0.), axis=-1)
    inside = np.minimum(np.max(q, axis=-1), 0.)
    return np.min(np.abs(outside + inside), axis=-1)


def _coarse(rack, Pl, h, x0):
    """Coarse grid over (yaw, x, y) on pooled level-frame points (M4). Returns up to 3 distinct modes."""
    idx = np.linspace(0, len(Pl) - 1, min(COARSE_PTS, len(Pl))).astype(int)
    P = Pl[idx]
    XY = np.array([(x0 + dx, dy) for dx in COARSE_X_M for dy in COARSE_Y_M])
    off = np.column_stack((XY[:, 0], XY[:, 1], np.full(len(XY), h)))
    out = []
    for yd in COARSE_YAW_DEG:
        yaw = np.radians(yd)
        Pr = P @ _rz(yaw).T
        d = _box_dist(Pr[None, :, :] + off[:, None, :], rack)
        score = np.mean(d < COARSE_TOL_M, axis=1)
        for k in range(len(XY)):
            out.append((float(score[k]), np.array([XY[k, 0], XY[k, 1], yaw])))
    out.sort(key=lambda c: -c[0])
    modes = []
    for s, th in out:
        if all(_distinct(th, m[1]) for m in modes):
            modes.append((s, th))
        if len(modes) == 3:
            break
    return modes


def _distinct(a, b):
    return abs(np.degrees(a[2] - b[2])) > MODE_DYAW_DEG or abs(a[1] - b[1]) > MODE_DY_M


def _subsample(O_L, D_L, z):
    sel = np.linspace(0, len(z) - 1, min(MAX_RAYS, len(z))).astype(int)
    return O_L, D_L[sel], z[sel]


def register_base(frames: Sequence[Frame], rack: Rack, robot: Robot, stand_m: float,
                  thresholds: Thresholds = DEFAULT_THRESHOLDS):
    """Fused base pose (x, y, yaw) in the workcell frame, or a refusal reason. See the module docstring."""
    th_ = thresholds
    frames = list(frames)
    for fr in frames:
        if not isinstance(fr, Frame):
            raise TypeError('frames must be Frame records')
    pol = robot.policy()
    out = dict(ok=False, reason='', x_m=None, y_m=None, yaw_rad=None, sigma=None, frames=[], alias=[],
               best=None, modes=[])
    per = []
    for fr in frames:
        O_L, D_L, z = _frame_rays(robot, pol, fr)
        if len(z) >= POINTS_MIN:
            per.append((float(fr.height_m), _subsample(O_L, D_L, z)))
    if len(per) < FRAMES_MIN:
        out['reason'] = 'too_few_points'
        return out
    h = float(np.median([p[0] for p in per]))
    rays = [p[1] for p in per]
    Pl = np.vstack([O + z[:, None] * D for O, D, z in rays])
    modes = _coarse(rack, Pl, h, -(0.50 + float(stand_m)))
    out['modes'] = [dict(coarse=s, theta=[float(v) for v in t]) for s, t in modes]
    cands = []
    for s, t0 in modes:
        th, conv, S = _refine(rack, t0, rays, h)
        if S is not None:
            cands.append((S, conv, th))
    if not cands:
        out['reason'] = 'no_converge'
        return out
    cands.sort(key=lambda c: -c[0]['S'])
    S_best, _, th_best = cands[0]
    out['best'] = dict(S=S_best['S'], theta=[float(v) for v in th_best], rms=S_best['rms'], share=S_best['share'],
                       sig=[float(v) for v in S_best['sig']])
    # pitch alias (M6): refine from one plate pitch either side in y; a result that lands on the best is not an alias
    for sgn in (+1., -1.):
        th_a, conv_a, Sa = _refine(rack, th_best + np.array([0., sgn * PITCH_M, 0.]), rays, h)
        if Sa is None:
            out['alias'].append(dict(sign=sgn, S=None))
            continue
        out['alias'].append(dict(sign=sgn, S=Sa['S'], theta=[float(v) for v in th_a], converged=bool(conv_a),
                                 distinct=bool(abs(th_a[1] - th_best[1]) > ALIAS_MIN_DY_M)))
        if abs(th_a[1] - th_best[1]) > ALIAS_MIN_DY_M and Sa['S'] >= S_best['S'] - th_.m_alias:
            out['reason'] = 'pitch_ambiguous'
            return out
    # other distinct coarse modes (M5, R5)
    for S, conv, th in cands[1:]:
        if _distinct(th, th_best) and S['S'] >= S_best['S'] - th_.m_alias:
            out['reason'] = 'seed_ambiguous'
            return out
    # per-frame refinement from the pooled pose (M9) and refusal rules R1 to R3
    fr_res = []
    for ray in rays:
        _, conv, S = _refine(rack, th_best, [ray], h)
        if S is None:
            fr_res.append(dict(ok=False, reason='no_converge'))
            continue
        why = ''
        if S['rms'] > th_.r_max_m:
            why = 'residual'
        elif S['share'] < th_.f_min:
            why = 'inlier_share'
        elif S['sig'][0] > th_.sig_x_max_m or S['sig'][1] > th_.sig_y_max_m or np.degrees(S['sig'][2]) > th_.sig_yaw_max_deg:
            why = 'information'
        th = S['theta']
        fr_res.append(dict(ok=why == '', reason=why, x=float(th[0]), y=float(th[1]), yaw=float(th[2]),
                           sig=[float(v) for v in S['sig']], rms=float(S['rms']), share=float(S['share']),
                           converged=bool(conv)))
    out['frames'] = fr_res
    acc = [f for f in fr_res if f['ok']]
    if len(acc) < FRAMES_MIN:
        out['reason'] = 'too_few_frames:%d<%d' % (len(acc), FRAMES_MIN)
        return out
    X = np.array([[f['x'], f['y'], f['yaw']] for f in acc])
    med = np.median(X, axis=0)
    if np.max(np.abs(X[:, :2] - med[:2])) > th_.d_xy_m or np.max(np.abs(X[:, 2] - med[2])) > np.radians(th_.d_yaw_deg):
        out['reason'] = 'frames_disagree'
        return out
    out.update(ok=True, reason='fused', x_m=float(med[0]), y_m=float(med[1]), yaw_rad=float(med[2]),
               sigma=[float(v) for v in np.median(np.array([f['sig'] for f in acc]), axis=0)])
    return out
