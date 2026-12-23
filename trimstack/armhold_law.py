"""Hold law for a standing body while the right arm follows a known path (constant pelvis reference).
The table law of trimstack.tablelaw is used unchanged; this module only (1) builds a table whose rows follow the ARM path instead
of a pelvis move and (2) lets the planned arm posture be the reference of the arm gravity term, so that the term only carries the
difference between measured and planned arm. Optional: feedforward of the planned arm acceleration (reaction on the pelvis).
Inputs are the planned arm path, the measured joints at the start and the estimated pelvis attitude (no simulator state)."""
import numpy as np
from . import standlqr as LQ
from .tablelaw import TableLaw, prpy, Rot, DT, leg_ik_warm
import mujoco as mj


def build_arm_table(model, q0, path_t, path_q, path_names, t_path0, t_end, wrist_body, part_kg, dt_row=0.1, exact_every=5,
                    att_weight=400.0, react=True, ki_att=0.0,
                    part_com=None, pel_shift=(0.0, 0.0, 0.0), shift_t=(0.0, 4.0)):
    """q0: full qpos at the start (robot part from encoders and the pose estimate). path_t (s), path_q (n, 8), path_names: joint names
    of the columns (7 arm joints and the waist yaw). The path starts at t_path0; before it the arm holds row 0, after it the last row.
    part_com: centre of mass of the held part in the wrist frame (grasp pose estimate and CAD).
    pel_shift (m, world axes), shift_t (start, duration): the body moves over the planted feet by a smooth step, attitude unchanged.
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
    sh = np.asarray(pel_shift, float); u_ = np.clip((t - shift_t[0]) / shift_t[1], 0.0, 1.0); s_ = 3 * u_ ** 2 - 2 * u_ ** 3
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
    qdd = np.gradient(np.gradient(fq, 0.01, axis=0), 0.01, axis=0)
    win = np.ones(5) / 5.0; qdd = np.array([np.convolve(qdd[:, j], win, 'same') for j in range(qdd.shape[1])]).T   # 50 ms mean
    return dict(t=t, pel=pel, legs=legs, u0=rows('u0'), Kp=rows('Kp'), M=rows('M'), V=rows('V'),
                arm_carry=rows_q[0, ia], wy_carry=np.array(rows_q[0, iw]), q0=q0, arm_rows=rows_q[:, ia], wy_rows=rows_q[:, iw],
                RQ=rows('RQ'), qdd_t=fine_t, qdd=qdd if react else np.zeros_like(qdd), foot_cop_world_mm=rows('cop'),
                att_weight=np.array(float(att_weight)), ki_att=np.array(float(ki_att)), react=np.array(bool(react)))


class ArmTableLaw(TableLaw):
    """TableLaw with the planned arm posture (and optionally its acceleration) as part of the reference row."""
    def __init__(self, model, table, wrist_body, part_kg):
        super().__init__(model, table, wrist_body, part_kg)
        tb = table if isinstance(table, dict) else np.load(table, allow_pickle=True)
        self.arm_rows = np.asarray(tb['arm_rows'], float); self.wy_rows = np.asarray(tb['wy_rows'], float)
        self._bd = mj.MjData(model)
        self.ki_att = float(tb['ki_att']) if 'ki_att' in tb else 0.0          # 1/s, slow integral of the attitude error (IMU)
        self.att_lim = np.radians(1.5); self.Ia = np.zeros(3)
        self.RQ = np.asarray(tb['RQ'], float); self.qdd_t = np.asarray(tb['qdd_t'], float); self.qdd = np.asarray(tb['qdd'], float)

    def start(self, *a, **k):
        self.Ia = np.zeros(3); self._rate = 1.0; self._last_ref = None
        super().start(*a, **k)

    def step(self, t, joints43, rates43, imu_quat, gyro, t_ref=None):
        ref = float(t) if t_ref is None else float(t_ref)
        if self._last_ref is not None and float(t) > self._last_ref[0]:            # speed of the reference time: 1 running, 0 frozen
            self._rate = float(np.clip((ref - self._last_ref[1]) / (float(t) - self._last_ref[0]), 0.0, 1.5))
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

    def _ref(self, tau):
        r, p_rel, a_rel = super()._ref(tau)
        tc = float(np.clip(tau, self.t[0], self.t[-1])); i = min(max(int(np.searchsorted(self.t, tc, side='right') - 1), 0), len(self.t) - 2)
        w = (tc - self.t[i]) / (self.t[i + 1] - self.t[i])
        self.arm_carry = (1 - w) * self.arm_rows[i] + w * self.arm_rows[i + 1]           # planned arm now: reference of the gravity term
        self.wy_carry = float((1 - w) * self.wy_rows[i] + w * self.wy_rows[i + 1])
        a = np.array([np.interp(tc, self.qdd_t, self.qdd[:, j]) for j in range(self.qdd.shape[1])])
        r['u0'] = r['u0'] + ((1 - w) * self.RQ[i] + w * self.RQ[i + 1]) @ a * self._rate ** 2               # torque that accelerates the arm
        return r, p_rel, a_rel - self.Ia


def build_hold_law(m, path_q, path_names, joints43, imu_quat, pelvis_xyz, wrist_id, part_kg, W, part_com_cad, dt=0.01, pel_shift=(0.0, 0.0, 0.0), shift_t=(0.0, 4.0)):
    """Arm hold law built at the take-over of the insert continuation (S0-16). m: the policy model (robot only, nq 50). path_q: the arm
    module's rows (100 Hz, dt). q0 from the encoders, the IMU attitude (wxyz) and the pelvis position (diagnostic truth, labelled by the
    caller). The held part's CAD centre of mass is passed in the wrist frame as W applied to part_com_cad."""
    import os
    if np.any(np.abs(np.asarray(pel_shift, float)) > 0.0) and os.environ.get('TRIM_TEST_PEL_SHIFT') != '1':
        raise ValueError('nonzero pel_shift refused: a shifted case must pass on the bench first (TRIM_TEST_PEL_SHIFT=1 for tests only)')
    path_q = np.asarray(path_q, float); path_t = np.arange(len(path_q)) * float(dt)
    q0 = np.zeros(m.nq); q0[0:3] = np.asarray(pelvis_xyz, float); q0[3:7] = np.asarray(imu_quat, float)
    q0[7:50] = np.asarray(joints43, float)
    W = np.asarray(W, float); com_w = W[:3, :3] @ np.asarray(part_com_cad, float) + W[:3, 3]
    table = build_arm_table(m, q0, path_t, path_q, [str(n) for n in path_names], 0.0, path_t[-1] + 1.0, wrist_id, part_kg,
                            att_weight=1e4, react=True, ki_att=0.0, part_com=com_w, pel_shift=pel_shift, shift_t=shift_t)
    return ArmTableLaw(m, table, wrist_id, part_kg)
