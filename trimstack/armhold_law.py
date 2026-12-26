"""Hold law for a standing body while the right arm follows a known path (constant pelvis reference).
The table law of trimstack.tablelaw is used unchanged; this module only (1) builds a table whose rows follow the ARM path instead
of a pelvis move and (2) lets the planned arm posture be the reference of the arm gravity term, so that the term only carries the
difference between measured and planned arm. Optional: feedforward of the planned arm acceleration (reaction on the pelvis).
Inputs are the planned arm path, the measured joints at the start and the estimated pelvis attitude (no simulator state)."""
import os
import numpy as np
from . import standlqr as LQ
from .tablelaw import TableLaw, prpy, Rot, DT, leg_ik_warm, left_arm_setting
import mujoco as mj


class ForceLimit(ValueError):
    """The leg torque for the forces of the planned movement is above the limit that the caller named: no error of the program."""


def planned_forces(model, q0, at, t, M, dofs, names, wrist_body, part_kg, part_com, most_nm):
    """Leg torque (rows x 12) that carries two forces of the planned movement, which the table does not hold otherwise: the velocity forces (centrifugal and Coriolis) of arm and waist yaw, and the inertia of the held part (mass x planned
    acceleration of its centre). Per row M[k] @ force on the 18 free coordinates, M the map of the table itself. Calculated like the bench (turnbench_v4/make_table_cure_v1.py ff272ff6, function extra) from planned rows only: speeds and
    accelerations are differences of rows of 10 ms, the acceleration with the 50 ms mean that the arm acceleration has. at(s): planned joint positions at the table times s. Legs and body stand still in the posture q0.
    Raises ValueError by name for a value that is not finite, and ForceLimit for one above most_nm in size."""
    if list(names) != list(LQ.ARM_NAMES) + ['waist_yaw_joint']: raise ValueError('forces of the planned movement: columns of the path in another order than arm, waist yaw')
    if part_com is None or not float(part_kg) > 0.0: raise ValueError('forces of the planned movement: they need the held part (mass %s kg); an empty hand has its own table' % part_kg)
    if most_nm is None or not 0.0 < float(most_nm) < np.inf: raise ValueError('forces of the planned movement: no limit named (%s)' % most_nm)
    h = 0.01; n = int(round(t[-1] / h)); q = at(np.arange(n + 20) * h); v = np.gradient(q, h, axis=0); com = np.asarray(part_com, float); d = mj.MjData(model)      # rows behind the end: the mean of the last ones needs them
    qa = [model.joint(x).qposadr[0] for x in names]; va = [model.joint(x).dofadr[0] for x in names]

    def place(i):
        d.qpos[:] = q0; d.qpos[qa] = q[i]; mj.mj_kinematics(model, d); mj.mj_comPos(model, d)
    X = np.zeros((len(q), 3))
    for i in range(len(q)):
        place(i); X[i] = d.xpos[wrist_body] + d.xmat[wrist_body].reshape(3, 3) @ com
    A = np.gradient(np.gradient(X, h, axis=0), h, axis=0); A = np.array([np.convolve(A[:, c], np.ones(5) / 5.0, 'same') for c in range(3)]).T
    uv = np.zeros((len(t), 12)); still, moving, jac = np.zeros(model.nv), np.zeros(model.nv), np.zeros((3, model.nv))
    for k, s in enumerate(t):
        i = int(round(s / h)); place(i); d.qvel[:] = 0.0; mj.mj_comVel(model, d); mj.mj_rne(model, d, 0, still)
        d.qvel[va] = v[i]; mj.mj_comVel(model, d); mj.mj_rne(model, d, 0, moving); mj.mj_jac(model, d, jac, None, X[i], wrist_body)
        uv[k] = M[k] @ (moving - still + jac.T @ (float(part_kg) * A[i]))[dofs]
    if not np.isfinite(uv).all(): raise ValueError('forces of the planned movement: leg torque not finite')
    if not np.abs(uv).max() <= float(most_nm): raise ForceLimit('forces of the planned movement: leg torque %.3f Nm at %.1f s, limit %.2f Nm' % (np.abs(uv).max(), t[int(np.abs(uv).max(axis=1).argmax())], most_nm))
    return uv


def row_acceleration(q):
    """Acceleration of rows of 10 ms [per s2] with a 50 ms mean, per column: what the table holds and the law takes for the reaction of the arm on the legs."""
    qdd = np.gradient(np.gradient(q, 0.01, axis=0), 0.01, axis=0); win = np.ones(5) / 5.0
    return np.array([np.convolve(qdd[:, j], win, 'same') for j in range(qdd.shape[1])]).T


def build_arm_table(model, q0, path_t, path_q, path_names, t_path0, t_end, wrist_body, part_kg, dt_row=0.1, exact_every=5,
                    att_weight=400.0, react=True, ki_att=0.0,
                    part_com=None, pel_shift=(0.0, 0.0, 0.0), shift_t=(0.0, 4.0), forces=False, forces_max_nm=None):
    """q0: full qpos at the start (robot part from encoders and the pose estimate). path_t (s), path_q (n, 8), path_names: joint names
    of the columns (7 arm joints and the waist yaw). The path starts at t_path0; before it the arm holds row 0, after it the last row.
    part_com: centre of mass of the held part in the wrist frame (grasp pose estimate and CAD).
    pel_shift (m, world axes), shift_t (start, duration): the body moves over the planted feet by a smooth step, attitude unchanged.
    forces, forces_max_nm [Nm]: the table also gets the field uv (planned_forces), beside u0 and not in it; only without a body shift. Without it the table has the field forces = False and no uv.
    Raises RuntimeError if the legs cannot reach it with the feet planted.
    Raises ValueError if a row has no load split with both pressure points inside the soles (margin of feedforward_split)."""
    q0 = np.asarray(q0, float); path_t = np.asarray(path_t, float) - float(path_t[0]); path_q = np.asarray(path_q, float)
    names = [str(n) for n in path_names]
    qa = np.array([model.joint(n).qposadr[0] for n in names]); da = np.array([model.joint(n).dofadr[0] for n in names])
    ia = [names.index(n) for n in LQ.ARM_NAMES]; iw = names.index('waist_yaw_joint')
    qadr = np.array([model.joint(n).qposadr[0] for n in LQ.LEG_NAMES])
    n_rows = int(round(t_end / dt_row)) + 1; t = np.arange(n_rows) * dt_row
    at = lambda s: np.array([np.interp(s, path_t, path_q[:, j]) for j in range(path_q.shape[1])]).T
    rows_q = at(np.clip(t - t_path0, 0.0, path_t[-1]))
    ks = sorted(set(range(0, n_rows, exact_every)) | {n_rows - 1}); ex = {}
    sh = np.asarray(pel_shift, float)
    if forces and np.any(sh != 0.0): raise ValueError('forces of the planned movement: not together with a body shift')
    u_ = np.clip((t - shift_t[0]) / shift_t[1], 0.0, 1.0); s_ = 3 * u_ ** 2 - 2 * u_ ** 3
    xyz = q0[0:3] + s_[:, None] * sh; legs = np.tile(q0[qadr], (n_rows, 1))
    if np.any(sh != 0.0):
        data = mj.MjData(model); data.qpos[:] = q0; mj.mj_kinematics(model, data)
        dofadr = np.array([model.joint(n).dofadr[0] for n in LQ.LEG_NAMES]); jid = [model.joint(n).id for n in LQ.LEG_NAMES]
        pos_f = [data.xpos[model.body(b).id].copy() for b in LQ.FOOT_BODIES]
        rot_f = [Rot.from_matrix(data.xmat[model.body(b).id].reshape(3, 3)) for b in LQ.FOOT_BODIES]
        x = q0[qadr].copy()
        for k in range(n_rows):
            qb = q0.copy(); qb[0:3] = xyz[k]
            x, res = leg_ik_warm(model, data, qb, pos_f, rot_f, x, qadr, dofadr, model.jnt_range[jid, 0], model.jnt_range[jid, 1])
            if not res < 1e-6:
                raise RuntimeError('body shift not reachable with planted feet: residual %.2e at row %d' % (res, k))
            legs[k] = x
    for k in ks:
        qq = q0.copy(); qq[0:3] = xyz[k]; qq[qadr] = legs[k]; qq[qa] = rows_q[k]; D = LQ.Design(model, qq)
        u0, _, split = LQ.feedforward_split(D, part_kg=part_kg, wrist_body=wrist_body, part_com=part_com)
        _, _, K = D.lqr(qz=[LQ.QZ_PEL, LQ.QZ_PEL] + [att_weight] * 4, qint=LQ.Q_INT, r=LQ.R_CTRL)
        N = D.N; S = np.linalg.inv(N[0:6, :]); Mm = np.linalg.pinv(D.Bf) @ N.T
        ex[k] = dict(u0=u0, Kp=np.hstack([K[:, 0:6] @ S, K[:, 6:12] @ S, K[:, 12:14]]), M=Mm,
                     V=N[0:6, :] @ np.linalg.pinv(np.vstack([N[6:18, :], N[3:6, :]])), RQ=Mm @ D.M[np.ix_(D.dofs, da)],
                     cop=np.array(split['cop_mm']))
    def rows(key):
        a = np.array([ex[k][key] for k in ks]); f = a.reshape(len(ks), -1)
        return np.array([np.interp(np.arange(n_rows), ks, f[:, j]) for j in range(f.shape[1])]).T.reshape((n_rows,) + a.shape[1:])
    x, y, z, w = q0[4], q0[5], q0[6], q0[3]
    pel = np.hstack([xyz, np.tile(prpy(Rot.from_quat([x, y, z, w])), (n_rows, 1))])
    fine_t = np.arange(0.0, t_end + 1e-9, 0.01); fq = at(np.clip(fine_t - t_path0, 0.0, path_t[-1]))
    qdd = row_acceleration(fq)
    M = rows('M'); more = dict(uv=planned_forces(model, q0, lambda s: at(np.clip(s - t_path0, 0.0, path_t[-1])), t, M, D.dofs, names, wrist_body, part_kg, part_com, forces_max_nm)) if forces else {}
    return dict(more, forces=np.array(bool(forces)), t=t, pel=pel, legs=legs, u0=rows('u0'), Kp=rows('Kp'), M=M, V=rows('V'),
                arm_carry=rows_q[0, ia], wy_carry=np.array(rows_q[0, iw]), q0=q0, arm_rows=rows_q[:, ia], wy_rows=rows_q[:, iw],
                RQ=rows('RQ'), qdd_t=fine_t, qdd=qdd if react else np.zeros_like(qdd), foot_cop_world_mm=rows('cop'),
                att_weight=np.array(float(att_weight)), ki_att=np.array(float(ki_att)), react=np.array(bool(react)))


REFUSE_MM = 10.0    # H6b: a take-over pressure point closer than this to its sole edge is refused (the tick is waited)
FRICTION_FRAC = 0.8 # H6b: a foot with |F_tangential| / Fz above this fraction of the design friction (SPLIT_MU) is refused
TILT_MAX_DEG = 1.0  # H6b: the pressure-point edge check assumes a near-flat foot; a foot tilted more than this is refused
MOMENT_W = 0.05 ** 2  # H6b: weight of the foot moments in the free-body correction (forces weight 1)


def build_split_linear(m, q0, wrist_id, part_kg, com_w):
    """H6b preparation during the H build: the split W_H at the H pose (the table's own solve) with the foot data for the pressure
    point check and the weight S (forces 1, moments MOMENT_W) of the correction. One optimiser solve only."""
    import time as _time
    from . import standlqr as _LQ
    t0 = _time.perf_counter(); q0 = np.asarray(q0, float)
    u_H, W_H, info = _LQ.feedforward_split(_LQ.Design(m, q0), part_kg=part_kg, wrist_body=wrist_id, part_com=com_w)   # same solve as the table (default ftol)
    d = mj.MjData(m); d.qpos[:] = q0; mj.mj_kinematics(m, d)
    hulls = [_LQ.hull_halfplanes(_LQ.contact_points_xy(m, d, [n])) for n in _LQ.FOOT_BODIES]
    origins = [d.xpos[m.body(n).id][:2].copy() for n in _LQ.FOOT_BODIES]
    heights = [_LQ._ankle_height(m, d, n) for n in _LQ.FOOT_BODIES]
    S = np.array([1.0, 1.0, 1.0, MOMENT_W, MOMENT_W, MOMENT_W] * 2)
    return dict(W=np.asarray(W_H, float), u0=np.asarray(u_H, float), S=S, hulls=hulls, origins=origins, heights=heights,
                prep_wall_s=_time.perf_counter() - t0, info=info)


class ArmTableLaw(TableLaw):
    """TableLaw with the planned arm posture (and optionally its acceleration) as part of the reference row."""
    def __init__(self, model, table, wrist_body, part_kg):
        super().__init__(model, table, wrist_body, part_kg)
        self.left_on = left_arm_setting(os.environ)                           # TRIM_LEFT_ARM_TERM: the real left arm in the gravity term, from the first tick
        tb = table if isinstance(table, dict) else np.load(table, allow_pickle=True)
        self.arm_rows = np.asarray(tb['arm_rows'], float); self.wy_rows = np.asarray(tb['wy_rows'], float)
        self._bd = mj.MjData(model)
        self.ki_att = float(tb['ki_att']) if 'ki_att' in tb else 0.0          # 1/s, slow integral of the attitude error (IMU)
        self.att_lim = np.radians(1.5); self.Ia = np.zeros(3)
        self.RQ = np.asarray(tb['RQ'], float); self.qdd_t = np.asarray(tb['qdd_t'], float); self.qdd = np.asarray(tb['qdd'], float)
        self.uv = np.asarray(tb['uv'], float) if 'uv' in tb else None          # leg torque of the forces of the planned movement (planned_forces); None: the law has none

    def start(self, *a, **k):
        self.Ia = np.zeros(3); self._rate = self._uv_rate = 1.0; self._last_ref = self._ran = None; self.fade_s, self.moving = None, False      # moving: a path is being played, set by its owner. fade_s [s]: braking time of the arm on a stop, for the forces of the planned movement only; None: they go with the table time
        super().start(*a, **k)

    def _free_body(self, q, wrist, part_kg, com_w):
        """Same quantities as standlqr.Design (foot Jacobians, gravity bias, held part) without building the design (about 2 ms per call, measured).
        Returns G (6 x 12), Bu (12 x 12), bu (12), be (6) with the 18 free dofs (base 6, legs 12)."""
        d = self._bd; d.qpos[:] = q; d.qvel[:] = 0.0
        mj.mj_kinematics(self.m, d); mj.mj_comPos(self.m, d)
        b = np.zeros(self.m.nv); mj.mj_rne(self.m, d, 0, b)
        Jrows = []
        for name in LQ.FOOT_BODIES:
            jp = np.zeros((3, self.m.nv)); jr = np.zeros((3, self.m.nv)); mj.mj_jacBody(self.m, d, jp, jr, self.m.body(name).id)
            Jrows.append(np.vstack([jp, jr])[:, self.dofs])
        Jt = np.vstack(Jrows).T                                            # 18 x 12
        b18 = b[self.dofs] - LQ.part_generalized(self.m, q, self.dofs, wrist, part_kg, part_com=com_w)
        # foot tilt against the floor (deg): the foot body z axis against world z, from the posture (encoders and IMU only)
        self._tilt = [float(np.degrees(np.arccos(np.clip(d.xmat[self.m.body(n).id].reshape(3, 3)[2, 2], -1.0, 1.0)))) for n in LQ.FOOT_BODIES]
        return Jt[:6, :], Jt[6:, :], b18[6:], b18[:6]

    def retake(self, joints43, imu_quat, pelvis_xyz, W):
        """S0-16a3 H6b (free-body correction, one 6 x 6 solve; about 2 ms per call, measured 23 Dec, warm). The pressure-point edge
        check (from W, foot origins and ankle heights, H hulls) ASSUMES A NEAR-FLAT FOOT and refuses a foot tilted more than 1 deg.
        Refused when: a pressure point is less than 10 mm from its sole edge, Fz < 1 N, (|Fx|+|Fy|)/Fz above 0.8 x SPLIT_MU, or a tilt above 1 deg.
        At the take-over tick the H split W_H (foot wrenches, world axes at
        the foot origins, the frame of the design Jacobian) is corrected so that the six free-body equations hold at the CURRENT
        pose: r = b_base - G W_H with G = the 6 x 12 map of both foot wrenches, dW = S G^T (G S G^T)^-1 r, S = diag(1 for forces,
        (0.05 m)^2 for moments). Then u0 = b_legs - J_legs^T W. Gains Kp, M, V stay from H; the reference attitude, ankles and arm
        are the pose at the take-over. Returns u0, or None if a pressure point is less than REFUSE_MM from its sole edge (the
        law is then not changed and the caller waits for the next tick)."""
        lin = getattr(self, 'linear', None)
        if lin is None or getattr(self, 'retake_ctx', None) is None:
            raise RuntimeError('retake needs the H split: build_hold_law(..., split_prep=True)')
        wrist, part_kg, com_cad, names = self.retake_ctx
        q = np.array(self.m.qpos0, float); q[0:3] = np.asarray(pelvis_xyz, float); q[3:7] = np.asarray(imu_quat, float)
        q[7:50] = np.asarray(joints43, float); Wt = np.asarray(W, float)
        com_w = Wt[:3, :3] @ com_cad + Wt[:3, 3]
        G, Bu, bu, be = self._free_body(q, wrist, part_kg, com_w)
        s = lin['S']; W_H = lin['W']
        r = be - G @ W_H
        dW = s * (G.T @ np.linalg.solve((G * s) @ G.T, r))
        W_new = W_H + dW
        u0 = bu - Bu @ W_new
        fr = [float((abs(W_new[6*f]) + abs(W_new[6*f+1])) / max(W_new[6*f+2], 1e-9)) for f in range(2)]   # design cone |Fx|+|Fy| <= mu Fz
        mz = [float(W_new[6*f+5]) for f in range(2)]; tilt = list(self._tilt)
        cop_d = []
        for f in range(2):
            Fz = W_new[6*f+2]; pz = lin['heights'][f]
            cx = lin['origins'][f][0] + (-(W_new[6*f+4] + pz * W_new[6*f]) / Fz); cy = lin['origins'][f][1] + ((W_new[6*f+3] - pz * W_new[6*f+1]) / Fz)
            nrm, dd, _ = lin['hulls'][f]
            cop_d.append(float(np.min(-(nrm @ np.array([cx, cy]) + dd) / np.hypot(nrm[:, 0], nrm[:, 1]))))
        lim = np.array([LQ.leg_torque_limit(n) for n in LQ.LEG_NAMES])
        resid = be - G @ W_new
        self.W_last = (W_H, W_new)
        self.linear_status = dict(residual_N=float(np.abs(resid[:3]).max()), residual_Nm=float(np.abs(resid[3:]).max()), edge_mm=[1e3 * c for c in cop_d],
                                  friction=fr, friction_limit=LQ.SPLIT_MU * FRICTION_FRAC, mz_Nm=mz, tilt_deg=tilt,
                                  dW_max=float(np.abs(dW).max()), clipped=bool(np.any(np.abs(u0) > lim)), refused=None)
        if np.any(W_new[[2, 8]] < 1.0):
            self.linear_status['refused'] = 'normal force below 1 N (Fz %.1f / %.1f N)' % (W_new[2], W_new[8])
            return None
        if min(cop_d) < REFUSE_MM * 1e-3:
            self.linear_status['refused'] = 'pressure point %.1f mm from the sole edge (limit %.0f mm)' % (1e3 * min(cop_d), REFUSE_MM)
            return None
        if max(fr) > LQ.SPLIT_MU * FRICTION_FRAC:
            self.linear_status['refused'] = 'friction ratio %.3f above %.2f of the design friction %.1f' % (max(fr), FRICTION_FRAC, LQ.SPLIT_MU)
            return None
        if max(tilt) > TILT_MAX_DEG:
            self.linear_status['refused'] = 'foot tilt %.2f deg against the floor (limit %.1f deg)' % (max(tilt), TILT_MAX_DEG)
            return None
        u0 = np.clip(u0, -lim, lim)
        qa = np.array([self.m.joint(n).qposadr[0] for n in names]); ia = [names.index(n) for n in LQ.ARM_NAMES]; iw = names.index('waist_yaw_joint')
        n = len(self.t)
        self.u0 = np.tile(np.asarray(u0, float), (n, 1)); self.legs = np.tile(q[self.qadr], (n, 1)); self.q0 = q.copy()
        self.arm_carry = q[qa][ia].copy(); self.wy_carry = float(q[qa][iw]); self.arm_rows = np.tile(self.arm_carry, (n, 1)); self.wy_rows = np.full(n, self.wy_carry)
        return u0

    def step(self, t, joints43, rates43, imu_quat, gyro, t_ref=None):
        ref = float(t) if t_ref is None else float(t_ref)
        if self._last_ref is not None and float(t) > self._last_ref[0]:            # speed of the reference time: 1 running, 0 frozen
            self._rate = float(np.clip((ref - self._last_ref[1]) / (float(t) - self._last_ref[0]), 0.0, 1.5))
            if self.uv is not None:
                self._uv_rate = self._fading(float(t))
        self._last_ref = (float(t), ref)
        sat = self.status.get('sat', 0)
        tot = super().step(t, joints43, rates43, imu_quat, gyro, t_ref=t_ref)
        e_att = self.lastz[3:6] - self.Ia                                          # lastz contains the shifted reference
        self.lastz[3:6] = e_att
        if self.ki_att > 0.0 and self.status.get('sat', 0) == sat:                 # no integration while a torque is limited
            self.Ia = np.clip(self.Ia + self.ki_att * DT * e_att, -self.att_lim, self.att_lim)
        return tot

    def _bias(self, qpos):
        """Gravity torques at rest. Same steps as standlqr._bias, but with one data object kept (0.1 ms instead of 7 ms per call)."""
        d = self._bd; d.qpos[:] = qpos; d.qvel[:] = 0.0
        mj.mj_kinematics(self.m, d); mj.mj_comPos(self.m, d)
        b = np.zeros(self.m.nv); mj.mj_rne(self.m, d, 0, b)
        return b

    def _fading(self, t):
        """Rate for the forces of the planned movement: that of the table time. On a stop the table time rests from one tick to the next, while the arm brakes with a speed that falls linearly over fade_s; then the rate falls with the speed of the
        arm, counted from the last tick that moved, and the forces with its square. At the end of a path the arm stands before the table time rests: no stop, nothing fades."""
        if self._rate > 0.0 or self.fade_s is None:
            self._ran = (t, self._rate) if self.moving else None
            return self._rate
        return 0.0 if self._ran is None else self._ran[1] * max(0.0, 1.0 - (t - self._ran[0]) / self.fade_s)

    def _ref(self, tau):
        r, p_rel, a_rel = super()._ref(tau)
        tc = float(np.clip(tau, self.t[0], self.t[-1])); i = min(max(int(np.searchsorted(self.t, tc, side='right') - 1), 0), len(self.t) - 2)
        w = (tc - self.t[i]) / (self.t[i + 1] - self.t[i])
        self.arm_carry = (1 - w) * self.arm_rows[i] + w * self.arm_rows[i + 1]           # planned arm now: reference of the gravity term
        self.wy_carry = float((1 - w) * self.wy_rows[i] + w * self.wy_rows[i + 1])
        a = np.array([np.interp(tc, self.qdd_t, self.qdd[:, j]) for j in range(self.qdd.shape[1])])
        r['u0'] = r['u0'] + ((1 - w) * self.RQ[i] + w * self.RQ[i + 1]) @ a * self._rate ** 2               # torque that accelerates the arm
        if self.uv is not None: r['u0'] = r['u0'] + ((1 - w) * self.uv[i] + w * self.uv[i + 1]) * self._uv_rate ** 2      # speeds go with the rate of the table time, forces with its square, like the accelerations
        return r, p_rel, a_rel - self.Ia


def build_hold_law(m, path_q, path_names, joints43, imu_quat, pelvis_xyz, wrist_id, part_kg, W, part_com_cad, dt=0.01, pel_shift=(0.0, 0.0, 0.0), shift_t=(0.0, 4.0), split_prep=False, ki_att=0.0,
                   att_weight=1e4, react=True):
    """Arm hold law built at the take-over of the insert continuation (S0-16). m: the policy model (robot only, nq 50). path_q: the arm
    module's rows (100 Hz, dt). q0 from the encoders, the IMU attitude (wxyz) and the pelvis position (labelled by the
    caller). The held part's CAD centre of mass is passed in the wrist frame as W applied to part_com_cad.
    ki_att: attitude integral (1/s, default 0.0 = off; S0-16a4 sensitivity runs pass 0.5).
    att_weight, react: the attitude weight of the LQR and the reaction feedforward. Defaults 1e4 and True are the values the S0-16a4
    dry runs were built with (unchanged). PLANNED, not yet passed by any caller: the flow (run B) is to pass the S14 balance setting
    att_weight 0.0, react True, ki_att 0.0 (S14 record field att_weight = 0.0), with a start check that prints the three values."""
    import os
    if np.any(np.abs(np.asarray(pel_shift, float)) > 0.0) and os.environ.get('TRIM_TEST_PEL_SHIFT') != '1':
        raise ValueError('nonzero pel_shift refused: a shifted case must pass on the bench first (TRIM_TEST_PEL_SHIFT=1 for tests only)')
    path_q = np.asarray(path_q, float); path_t = np.arange(len(path_q)) * float(dt)
    q0 = np.zeros(m.nq); q0[0:3] = np.asarray(pelvis_xyz, float); q0[3:7] = np.asarray(imu_quat, float)
    q0[7:50] = np.asarray(joints43, float)
    W = np.asarray(W, float); com_w = W[:3, :3] @ np.asarray(part_com_cad, float) + W[:3, 3]
    table = build_arm_table(m, q0, path_t, path_q, [str(n) for n in path_names], 0.0, path_t[-1] + 1.0, wrist_id, part_kg,
                            att_weight=float(att_weight), react=bool(react), ki_att=float(ki_att), part_com=com_w, pel_shift=pel_shift, shift_t=shift_t)
    law = ArmTableLaw(m, table, wrist_id, part_kg)
    law.retake_ctx = (wrist_id, part_kg, np.asarray(part_com_cad, float), [str(n) for n in path_names])
    law.linear = build_split_linear(m, q0, wrist_id, part_kg, com_w) if split_prep else None   # H6b: only for the H take-over
    if split_prep:
        law._free_body(q0, wrist_id, part_kg, com_w)                                           # warm-up: the first real call is not the slow one
    return law
