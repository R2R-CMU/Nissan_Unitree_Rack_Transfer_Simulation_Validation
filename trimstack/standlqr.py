"""DEVELOPMENT, default off (S0-12 Plan C, second road): LQR balance design with both feet planted.

Model: 18 free dofs (pelvis 6 + 12 leg joints). The waist is locked at the switch-in posture (its torques stay on the held-joint
path, outside this design; stated limitation). Both feet are holonomic constraints (foot-body pose fixed): J (12 x 18) from the
foot-body Jacobians, N = null(J) (18 x 6). Reduced dynamics

    Mr zdd = Bf u - br(z) + d(t),   Mr = N' M N,  br(z) = N' bias(q(z)),  Bf = N'[leg rows] (6 x 12)

bias = gravity at zero velocity (mj_rne), linearised by finite differences about the switch-in posture.
States x = [z (6), zdot (6), integral of pelvis xy error (2)]. Input u = 12 leg torques, deviation from the switch-in feedforward.

Measurements (encoders and IMU only): leg joint positions (12), filtered leg joint rates (12), pelvis angular rate from the gyro (3).
Estimate by least squares on the linear measurement map. No simulator truth is read by the controller.
"""
import numpy as np
import mujoco as mj
from scipy.linalg import solve_continuous_are

FOOT_BODIES = ('left_ankle_roll_link', 'right_ankle_roll_link')
LEG_NAMES = ['left_hip_pitch_joint', 'left_hip_roll_joint', 'left_hip_yaw_joint', 'left_knee_joint',
             'left_ankle_pitch_joint', 'left_ankle_roll_joint', 'right_hip_pitch_joint', 'right_hip_roll_joint',
             'right_hip_yaw_joint', 'right_knee_joint', 'right_ankle_pitch_joint', 'right_ankle_roll_joint']
ARM_NAMES = ['right_shoulder_pitch_joint', 'right_shoulder_roll_joint', 'right_shoulder_yaw_joint', 'right_elbow_joint',
             'right_wrist_roll_joint', 'right_wrist_pitch_joint', 'right_wrist_yaw_joint']
SOLE_FORE, SOLE_LAT = 0.065, 0.04     # approximate sole half extents (m); replace with measured collision geometry
DT_CTRL = 0.001                       # controller period of the design (s), matches the sim step
QZ_PEL = 1e5                          # pelvis xy weight (1/m^2 scale); chosen by the offline scan (lqr_check.py)
Q_INT = 1e5                           # integral of pelvis xy error weight
R_CTRL = 10.0                         # torque weight (Nm^2 scale)


def _bias(model, qpos, dofs_nv):
    d = mj.MjData(model)
    d.qpos[:] = qpos
    d.qvel[:] = 0.0
    mj.mj_kinematics(model, d)
    mj.mj_comPos(model, d)
    b = np.zeros(model.nv)
    mj.mj_rne(model, d, 0, b)
    return b, d


class Design:
    def __init__(self, model, qpos_nom):
        self.m = model
        self.qnom = np.array(qpos_nom, float)
        self.dofs = np.r_[0:6, [model.joint(n).dofadr[0] for n in LEG_NAMES]]          # 18 free dofs
        self.legdof = self.dofs[6:]
        self.leg_rows = np.arange(6, 18)
        b, d = _bias(model, self.qnom, None)
        mj.mj_crb(model, d)
        M = np.zeros((model.nv, model.nv)); mj.mj_fullM(model, d, M)
        self.M = M
        self.b0 = b
        Jrows = []
        for name in FOOT_BODIES:
            jp = np.zeros((3, model.nv)); jr = np.zeros((3, model.nv))
            mj.mj_jacBody(model, d, jp, jr, model.body(name).id)
            Jrows.append(np.vstack([jp, jr])[:, self.dofs])
        self.J = np.vstack(Jrows)                                                       # 12 x 18
        _, _, vt = np.linalg.svd(self.J)
        self.N = vt[12:].T                                                              # 18 x 6
        self.Mr = self.N.T @ M[np.ix_(self.dofs, self.dofs)] @ self.N
        self.br0 = self.N.T @ b[self.dofs]
        self.Bf = self.N[self.leg_rows, :].T                                            # 6 x 12
        self.Mr_inv = np.linalg.inv(self.Mr)
        self.G = self._stiffness()                                                      # d(br)/dz, 6 x 6

    def _resid_z(self, dz, W):
        """Reduced generalised residual N'(b(q) - J(q)' W) with the foot wrench W held fixed (so the stiffness includes the
        load term of the constrained system, not only the gravity gradient)."""
        dv = np.zeros(self.m.nv); dv[self.dofs] = self.N @ dz
        q = self.qnom.copy()
        mj.mj_integratePos(self.m, q, dv, 1.0)
        b, d = _bias(self.m, q, None)
        Jrows = []
        for name in FOOT_BODIES:
            jp = np.zeros((3, self.m.nv)); jr = np.zeros((3, self.m.nv))
            mj.mj_jacBody(self.m, d, jp, jr, self.m.body(name).id)
            Jrows.append(np.vstack([jp, jr])[:, self.dofs])
        J = np.vstack(Jrows)
        return self.N.T @ (b[self.dofs] - J.T @ W)

    def _stiffness(self, eps=1e-6):
        b0 = _bias(self.m, self.qnom, None)[0][self.dofs]
        W = np.linalg.pinv(self.J.T[:6, :]) @ b0[:6]          # foot wrench from the base equations at the posture
        G = np.zeros((6, 6))
        for k in range(6):
            e = np.zeros(6); e[k] = eps
            G[:, k] = (self._resid_z(e, W) - self._resid_z(-e, W)) / (2 * eps)
        return G

    def linear(self):
        A = np.zeros((12, 12)); A[:6, 6:] = np.eye(6); A[6:, :6] = -self.Mr_inv @ self.G
        B = np.zeros((12, 12)); B[6:, :] = self.Mr_inv @ self.Bf
        Cp = np.zeros((2, 12)); Cp[:, :6] = self.N[0:2, :]                             # pelvis xy error (world) from z
        Aa = np.zeros((14, 14)); Aa[:12, :12] = A; Aa[12:, :12] = Cp
        Ba = np.zeros((14, 12)); Ba[:12, :] = B
        return Aa, Ba

    def lqr(self, qz=None, qdz=None, qint=1e4, r=1.0 / 20.0 ** 2):
        Aa, Ba = self.linear()
        qz = np.array([1e4, 1e4, 400.0, 400.0, 400.0, 400.0]) if qz is None else np.asarray(qz, float)
        qdz = np.full(6, 100.0) if qdz is None else np.asarray(qdz, float)
        # weights act on the pelvis dofs (N' Q N on the base rows), not on the SVD coordinates of the null space (reviewer)
        Qz = self.N[0:6, :].T @ np.diag(qz) @ self.N[0:6, :]
        Qdz = self.N[0:6, :].T @ np.diag(qdz) @ self.N[0:6, :]
        Q = np.zeros((14, 14))
        Q[:6, :6] = Qz; Q[6:12, 6:12] = Qdz
        Q[12:, 12:] = np.eye(2) * qint
        R = np.eye(12) * r
        P = solve_continuous_are(Aa, Ba, Q, R)
        K = np.linalg.solve(R, Ba.T @ P)
        return Aa, Ba, K

    def com_map(self):
        """3 x 6 map from z to the centre-of-mass displacement (linear)."""
        jc = np.zeros((3, self.m.nv))
        d = mj.MjData(self.m); d.qpos[:] = self.qnom
        mj.mj_kinematics(self.m, d); mj.mj_comPos(self.m, d)
        mj.mj_jacSubtreeCom(self.m, d, jc, self.m.body('pelvis').id)
        return jc[:, self.dofs] @ self.N

    def arm_disturbance(self, route_t, route_q, route_qdd):
        """6-dim generalised disturbance from the right arm along the route: -N'(dbias + M_arm qdd_arm), per sample."""
        arm_dof = np.array([self.m.joint(n).dofadr[0] for n in ARM_NAMES])
        arm_q = np.array([self.m.joint(n).qposadr[0] for n in ARM_NAMES])
        b0, _ = _bias(self.m, self.qnom, None)
        M_arm = self.M[np.ix_(self.dofs, arm_dof)]
        out = np.zeros((len(route_t), 6))
        for i in range(len(route_t)):
            q = self.qnom.copy(); q[arm_q] = route_q[i]
            b, _ = _bias(self.m, q, None)
            out[i] = -(self.N.T @ ((b - b0)[self.dofs] + M_arm @ route_qdd[i]))
        return out


def contact_points_xy(model, data, body_names):
    """Support points (x, y) of the collision geoms of the given bodies, at the current posture: box corners, sphere and capsule
    end points (approximate). Used for the CoP margin instead of the nominal sole box (reviewer: the sole box was too tight)."""
    pts = []
    for name in body_names:
        b = model.body(name).id
        for g in range(model.ngeom):
            if model.geom_bodyid[g] != b or model.geom_contype[g] == 0 and model.geom_conaffinity[g] == 0:
                continue
            pos = data.geom_xpos[g]; R = data.geom_xmat[g].reshape(3, 3)
            typ = model.geom_type[g]; size = model.geom_size[g]
            if typ == 6:                                   # box
                for sx in (-1, 1):
                    for sy in (-1, 1):
                        for sz in (-1, 1):
                            pts.append((pos + R @ (np.array([sx * size[0], sy * size[1], sz * size[2]]))))
            else:                                          # sphere (2), capsule (3): end points along the local z axis
                h = size[1] if typ == 3 else 0.0
                for sz in (-1, 1):
                    pts.append(pos + R @ np.array([0.0, 0.0, sz * h]) + R @ np.array([size[0], 0.0, 0.0]))
                    pts.append(pos + R @ np.array([0.0, 0.0, sz * h]) - R @ np.array([size[0], 0.0, 0.0]))
    P = np.array(pts)
    return P[:, :2]


def hull_halfplanes(points):
    """Inequalities n.x + d <= 0 of the convex hull of the support points, and its centroid (for the 80 % CoM margin)."""
    from scipy.spatial import ConvexHull
    h = ConvexHull(points)
    return h.equations[:, :2], h.equations[:, 2], points.mean(axis=0)


def margin_fraction(p, hp):
    """Ratio r such that c + r (p - c) reaches the hull edge (r = 1.25 is the 80 % region). Returns inf if p is at the centre."""
    n, d, c = hp
    dp = np.asarray(p, float) - c
    k = n @ dp
    num = -(d + n @ c)
    with np.errstate(divide='ignore', invalid='ignore'):
        r = np.where(k > 1e-12, num / k, np.inf)
    return float(np.min(r))


def part_generalized(model, qpos, dofs, wrist_body, part_kg, g=9.81, part_com=None):
    """Generalised force of the held part's weight (the part is a point mass at the wrist body, CAD mass and CoM from the work
    order) on the 18 free dofs: J_wrist' f with f = (0, 0, -m g). Enters the balance as an added load (the part is held).
    part_com: centre of mass of the part in the wrist frame (grasp pose and CAD); None = at the wrist origin (older tables)."""
    if part_kg <= 0.0:
        return np.zeros(len(dofs))
    d = mj.MjData(model)
    d.qpos[:] = qpos
    mj.mj_kinematics(model, d); mj.mj_comPos(model, d)
    jp = np.zeros((3, model.nv))
    if part_com is None:
        mj.mj_jacBody(model, d, jp, None, wrist_body)
    else:
        point = d.xpos[wrist_body] + d.xmat[wrist_body].reshape(3, 3) @ np.asarray(part_com, float)
        mj.mj_jac(model, d, jp, None, point, wrist_body)
    return jp[:, dofs].T @ np.array([0.0, 0.0, -part_kg * g])


def feedforward(design, part_kg=0.0, wrist_body=None):
    """Leg torques that hold the switch-in posture with the part held: the base equations fix the foot wrenches W (least norm),
    the leg equations give tau_leg = (b - part) leg - J_leg' W. The part's load enters as a generalised force on the 18 dofs.
    Residual of the base equations is zero by construction (checked by the caller)."""
    b, _ = _bias(design.m, design.qnom, None)
    b18 = b[design.dofs]
    if part_kg > 0.0 and wrist_body is not None:
        b18 = b18 - part_generalized(design.m, design.qnom, design.dofs, wrist_body, part_kg)
    Jt = design.J.T                                    # 18 x 12
    W = np.linalg.pinv(Jt[:6, :]) @ b18[:6]
    u0 = b18[6:] - Jt[6:, :] @ W
    resid = b18[:6] - Jt[:6, :] @ W
    return u0, resid


SPLIT_MU = 0.6              # friction used for the per-foot split (design value; the model has 1.0 sliding)
SPLIT_MARGIN_M = 0.020      # each pressure point at least 20 mm inside its own sole (coordinator 2026-12-23; 27.5 mm feasible at all rows)
SPLIT_CENTRE_W = 0.0        # weight of the foot-moment penalty (0: least leg torque only; the bound is then active, see notes)


def feedforward_split(design, part_kg=0.0, wrist_body=None, mu=SPLIT_MU, margin=SPLIT_MARGIN_M, centre_weight=SPLIT_CENTRE_W,
                      part_com=None, ftol=1e-10, W_init=None):
    """Leg feedforward with the per-foot wrench split chosen under per-foot limits (replaces the least-norm split of feedforward()).
    The base equations (exact, as feedforward) fix only the sum of the foot wrenches; the split is free and is chosen to minimise
    the leg torques squared subject to, per foot: Fz >= 1 N; pressure point (cop = foot origin + (-My/Fz, Mx/Fz)) at least `margin`
    inside the foot's own contact hull; friction |Fx| + |Fy| <= mu Fz; and the leg torque limits LEG_TORQUE_LIMITS.
    Returns (u0, W, info) with info = dict(ok, Fz, cop_mm, margin_m, msg). Raises ValueError if no split satisfies the limits."""
    from scipy.optimize import minimize
    b, _ = _bias(design.m, design.qnom, None)
    b18 = b[design.dofs]
    if part_kg > 0.0 and wrist_body is not None:
        b18 = b18 - part_generalized(design.m, design.qnom, design.dofs, wrist_body, part_kg, part_com=part_com)
    Jt = design.J.T                                    # 18 x 12
    A_eq, b_eq = Jt[:6, :], b18[:6]
    Bu, bu = Jt[6:, :], b18[6:]
    d = mj.MjData(design.m); d.qpos[:] = design.qnom; mj.mj_kinematics(design.m, d)
    hulls, origins, heights = [], [], []
    for name in FOOT_BODIES:
        hulls.append(hull_halfplanes(contact_points_xy(design.m, d, [name])))
        origins.append(d.xpos[design.m.body(name).id][:2].copy())
        heights.append(_ankle_height(design.m, d, name))
    lim = np.array([leg_torque_limit(n) for n in LEG_NAMES])
    def u_of(W): return bu - Bu @ W
    def cons(W):
        out = []
        for f in range(2):
            Fx, Fy, Fz, Mx, My = W[6*f], W[6*f+1], W[6*f+2], W[6*f+3], W[6*f+4]
            out.append(Fz - 1.0)
            for sx, sy in ((1, 1), (1, -1), (-1, 1), (-1, -1)):
                out.append(mu * Fz - (sx * Fx + sy * Fy))
            n, dd, _ = hulls[f]
            fx, fy = origins[f]; pz = heights[f]
            Mxf, Myf = Mx - pz * Fy, My + pz * Fx                  # moment about the floor point under the ankle
            for (nx, ny), di in zip(n, dd):                       # n.cop + d + margin |n| <= 0, scaled by Fz > 0
                out.append(-(nx * (fx * Fz - Myf) + ny * (fy * Fz + Mxf) + (di + margin * np.hypot(nx, ny)) * Fz))
        return np.r_[np.array(out), lim - np.abs(u_of(W))]
    W0 = np.linalg.pinv(A_eq) @ b_eq if W_init is None else np.asarray(W_init, float)     # H6b: warm start for the derivatives
    mom = [3, 4, 9, 10]                                     # foot moments: a penalty keeps the pressure points central
    res = minimize(lambda W: float(np.sum(u_of(W) ** 2) + centre_weight * np.sum(W[mom] ** 2)), W0, method='SLSQP',
                   constraints=[{'type': 'eq', 'fun': lambda W: A_eq @ W - b_eq}, {'type': 'ineq', 'fun': cons}],
                   options={'maxiter': 500, 'ftol': ftol})
    W = res.x
    cop_mm, fz = [], []
    for f in range(2):
        Fz = W[6*f+2]; fz.append(float(Fz)); pz = heights[f]
        cop_mm.append((1e3 * (-(W[6*f+4] + pz * W[6*f]) / Fz), 1e3 * ((W[6*f+3] - pz * W[6*f+1]) / Fz)))
    ok = bool(res.success) and bool(np.all(cons(W) >= -1e-6)) and bool(np.max(np.abs(A_eq @ W - b_eq)) < 1e-6)
    if not ok:
        raise ValueError('no per-foot split meets the limits: %s' % res.message)
    ratios = [margin_fraction(np.array([origins[f][0] + cop_mm[f][0] / 1e3, origins[f][1] + cop_mm[f][1] / 1e3]), hulls[f])
              for f in range(2)]
    info = dict(ok=ok, Fz=fz, cop_mm=cop_mm, foot_margin=ratios, msg=res.message)
    return u_of(W), W, info


LEG_TORQUE_LIMITS = {'ankle': 50.0, 'hip_pitch_yaw': 88.0, 'hip_roll_knee': 139.0}


def _ankle_height(model, data, body_name):
    """Height (m) of the foot body origin above the lowest point of its own collision geoms (the sole plane)."""
    b = model.body(body_name).id; zmin = np.inf
    for g in range(model.ngeom):
        if model.geom_bodyid[g] != b or (model.geom_contype[g] == 0 and model.geom_conaffinity[g] == 0):
            continue
        R = data.geom_xmat[g].reshape(3, 3); size = model.geom_size[g]; typ = model.geom_type[g]
        if typ == 2:
            ext = size[0]
        elif typ == 3:
            ext = size[0] + size[1] * abs(R[2, 2])
        elif typ == 6:
            ext = float(np.abs(R[2, :]) @ size[:3])
        else:
            ext = float(size[0])
        zmin = min(zmin, data.geom_xpos[g][2] - ext)
    return float(data.xpos[b][2] - zmin)


def leg_torque_limit(name):
    if 'ankle' in name:
        return LEG_TORQUE_LIMITS['ankle']
    if 'hip_pitch' in name or 'hip_yaw' in name:
        return LEG_TORQUE_LIMITS['hip_pitch_yaw']
    return LEG_TORQUE_LIMITS['hip_roll_knee']


def ankle_rel(model, qadr, leg_angles, feet_bodies=FOOT_BODIES):
    """Ankle-roll body positions relative to the pelvis, in the pelvis body frame (pelvis at the origin, identity attitude).
    qadr: qpos addresses of the 12 leg joints (LEG_NAMES order); leg_angles: their encoder angles. Exact forward kinematics."""
    d = mj.MjData(model)
    d.qpos[:] = model.qpos0
    d.qpos[0:3] = 0.0; d.qpos[3:7] = [1.0, 0.0, 0.0, 0.0]
    d.qpos[np.asarray(qadr)] = np.asarray(leg_angles, float)
    mj.mj_kinematics(model, d)
    p = d.xpos[model.body('pelvis').id]
    return np.array([d.xpos[model.body(b).id] - p for b in feet_bodies])


def pelvis_estimate(ank0, R0, R_now, r_now):
    """Pelvis xyz displacement from switch-in and attitude change (rotation vector, body frame), with the planted ankles fixed.
    ank0: ankle positions relative to the pelvis at switch-in (2 x 3, pelvis frame); R0: pelvis attitude at switch-in (scipy
    Rotation); R_now: IMU attitude now; r_now: ankle positions relative to the pelvis now (2 x 3, pelvis frame, from encoders).
    pelvis_now - pelvis_0 = mean over feet of (R0 ank0 - R_now r_now)."""
    pos = np.mean(R0.apply(ank0) - R_now.apply(r_now), axis=0)
    att = (R0.inv() * R_now).as_rotvec()
    return pos, att
