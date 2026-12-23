"""DEVELOPMENT, default off (--standhold-at T, S0-12 Plan C): balance hold for the legs with both feet planted.

torque = static load feedforward (qfrc_inverse at the switch-in posture, feet take the weight equally, part as a point mass
at the wrist) + joint PD about the switch-in leg posture (the navigation PD law, leg gains) + attitude feedback on the pelvis
pitch and roll from the policy-side IMU (relative to the switch-in attitude). Clipped to the actuator force limits.

Sensor inputs only: encoder joints and rates, the pelvis IMU attitude (integrated gyro), and the model. Simulator truth is
not read. Switch-in: only at rest (joint rates and gyro below thresholds for REST_S), so a hold never starts mid-motion.
Gains are starting values, NOT fitted; they are recorded in the registration with each run.
"""
import os

import numpy as np
import mujoco as mj
from scipy.spatial.transform import Rotation as Rot

REST_S = 0.3                      # rest must hold this long (coordinator: median joint speed over 0.3 s)
REST_RATE = 0.05                  # median absolute leg joint rate limit at rest (rad/s)
REST_GYRO = 0.05                  # pelvis angular rate limit at rest, max component (rad/s; coordinator)
SWITCH_DEADLINE_S = 3.0           # hard failure if no switch-in within this time after the request
KP_ANKLE_PITCH, KP_HIP_PITCH = 140.0, 30.0    # Nm per rad of pelvis pitch error (unfitted; ankle total with PD ~ 336 Nm/rad = 1.5 m g h)
KP_ANKLE_ROLL, KP_HIP_ROLL = 60.0, 20.0        # Nm per rad of pelvis roll error (unfitted)
LEG_NAMES = ['left_hip_pitch_joint', 'left_hip_roll_joint', 'left_hip_yaw_joint', 'left_knee_joint',
             'left_ankle_pitch_joint', 'left_ankle_roll_joint', 'right_hip_pitch_joint', 'right_hip_roll_joint',
             'right_hip_yaw_joint', 'right_knee_joint', 'right_ankle_pitch_joint', 'right_ankle_roll_joint']


def _rpy(quat):
    """Roll and pitch (rad) of a wxyz quaternion, ZYX convention."""
    w, x, y, z = quat / np.linalg.norm(quat)
    roll = np.arctan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    pitch = np.arcsin(np.clip(2 * (w * y - z * x), -1, 1))
    return roll, pitch


SLIP_FLAG_MM = 3.0            # foot-disagreement flag (mm), flag only


def pelvis_ramp(target_rel, T=3.0):
    """Take-over pelvis target: smoothstep over T s from zero to target_rel = (dx, dy, dz, droll, dpitch, dyaw). Pure, deterministic."""
    tr = np.asarray(target_rel, float)
    assert tr.shape == (6,), 'target_rel = (dx, dy, dz, droll, dpitch, dyaw)'
    def f(tau):
        u = min(max(float(tau) / T, 0.0), 1.0)
        s_ = 3 * u ** 2 - 2 * u ** 3                   # cubic smoothstep (matches the planner reference)
        return tuple(s_ * tr)
    return f


class BalanceHold:
    def __init__(self, model, wrist_body, part_kg, ids, nav_torque, request_t=0.0, controller='pd', pelvis_ref=None):
        self.request_t = float(request_t)
        self.controller = controller                    # 'pd' (starting gains) or 'lqr' (standlqr planted-feet LQR, integral)
        # take-over pelvis target (lqr only, default None): pure function of the time since take-over returning the relative
        # pelvis shift (dx, dy, dyaw) in the take-over world frame; the reference is a smoothstep over 3 s (see pelvis_ramp)
        self.pelvis_ref = pelvis_ref
        self.u_prev = None                              # take-over: leg torques of the controller being replaced (set by the caller)
        self.blend_s = 0.5                              # offset to u_prev decays linearly over this time (s)
        self.blend_off = None
        self.gyro = np.zeros(3)                         # set by the caller before torque(): pelvis angular rate (body frame)
        self.lqr = None
        self.m = model
        self.part_kg = float(part_kg)
        self.ids = np.asarray(ids, int)                  # actuator ids of the 12 leg actuators, NAMES order
        self.qadr = np.array([model.joint(n).qposadr[0] for n in LEG_NAMES])
        self.dadr = np.array([model.joint(n).dofadr[0] for n in LEG_NAMES])
        self.wrist = model.body(wrist_body).id
        self.left_ankle = model.body('left_ankle_roll_link').id
        self.right_ankle = model.body('right_ankle_roll_link').id
        self.pelvis = model.body('pelvis').id
        self.sd = mj.MjData(model)
        self.nav_torque = nav_torque                     # navigation's joint PD law: (full43 posture, joints, rates) -> tau
        self.active = False
        self.t_sw = None
        self.q0 = None
        self.ff = np.zeros(12)
        self.roll0 = self.pitch0 = 0.0
        self.rest_t0 = None
        self.log = []
        self.tau_max = np.zeros(12)                     # running max |leg torque| per leg joint (NAMES order), Nm
        self.tau_last = None
        self.switch_rest_t = None

    def at_rest(self, t, rates, gyro):
        """True once the median leg joint speed and the pelvis angular rate have stayed under the limits for REST_S."""
        ok = np.median(np.abs(rates[:12])) < REST_RATE and np.max(np.abs(gyro)) < REST_GYRO
        if not ok:
            self.rest_t0 = None
            return False
        if self.rest_t0 is None:
            self.rest_t0 = t
        return t - self.rest_t0 >= REST_S - 1e-9

    def deadline_failed(self, t):
        """True if the hold has not switched in within SWITCH_DEADLINE_S of its request (the run must then fail)."""
        return (not self.active) and (t - self.request_t > SWITCH_DEADLINE_S)

    def switch_in(self, t, joints, imu_quat):
        """Freeze the leg posture, the attitude and the static feedforward from sensor data only."""
        d = self.sd
        d.qpos[:] = 0.0
        d.qpos[3:7] = imu_quat / np.linalg.norm(imu_quat)
        d.qpos[7:50] = joints
        mj.mj_kinematics(self.m, d)
        # the lower sole sits on the floor: lift the base so the lowest ankle is at z = 0 (feet only; no truth)
        low = min(d.xpos[self.left_ankle][2], d.xpos[self.right_ankle][2])
        d.qpos[2] = -low
        mj.mj_comPos(self.m, d)          # kinematics and masses only: no collision pass (mj_inverse would run one)
        mtot = self.m.body_subtreemass[self.pelvis] + self.part_kg
        g = 9.81
        d.qvel[:] = 0.0
        bias = np.zeros(self.m.nv)
        mj.mj_rne(self.m, d, 0, bias)                    # gravity (and zero Coriolis at zero velocity)
        # support and part as external forces at fixed bodies: tau_joint = bias - sum_i J_i^T f_i
        tau = bias.copy()
        jacp = np.zeros((3, self.m.nv)); jacr = np.zeros((3, self.m.nv))
        # The support is a vertical force at the ankle midpoint plus a pitch moment that puts the centre of pressure under the
        # centre of mass (no base-pitch residual left unbalanced; reviewer finding). Moment about +y: -dx * W, dx = CoM - ankle mid.
        com = (d.subtree_com[self.pelvis] * self.m.body_subtreemass[self.pelvis] + self.part_kg * d.xpos[self.wrist]) / mtot
        amid = (d.xpos[self.left_ankle] + d.xpos[self.right_ankle]) / 2
        M_pitch = -(com[0] - amid[0]) * mtot * g            # about +y
        M_roll = (com[1] - amid[1]) * mtot * g              # about +x (balances the lateral offset)
        for body, fz, mom in ((self.left_ankle, mtot * g / 2, (M_roll / 2, M_pitch / 2)), (self.right_ankle, mtot * g / 2, (M_roll / 2, M_pitch / 2)),
                              (self.wrist, -self.part_kg * g, (0.0, 0.0))):
            mj.mj_jacBody(self.m, d, jacp, jacr, body)
            tau -= jacp.T @ np.array([0.0, 0.0, fz]) + jacr.T @ np.array([mom[0], mom[1], 0.0])
        self.base_residual = np.asarray(tau[:6], float).copy()     # should be ~0 with the moment balanced
        self.ff = np.asarray(tau[self.dadr], float).copy()
        self.q0 = np.asarray(joints[:12], float).copy()
        self.roll0, self.pitch0 = _rpy(imu_quat)
        self.active = True
        self.t_sw = float(t)
        self.switch_joints = np.asarray(joints, float).copy()
        if self.controller == 'lqr':
            self._lqr_setup(joints, imu_quat)
        self.log.append(dict(t=round(float(t), 4), ff_nm=[round(float(x), 2) for x in self.ff]))

    def _lqr_setup(self, joints, imu_quat):
        """Planted-feet LQR (standlqr.py) at the switch-in posture: model posture from the encoders and the IMU attitude."""
        from . import standlqr as LQ
        q = self.m.qpos0.copy()
        q[7:50] = np.asarray(joints, float)
        q[3:7] = np.asarray(imu_quat, float)
        D = LQ.Design(self.m, q)
        Aa, Ba, K = D.lqr(qz=[LQ.QZ_PEL, LQ.QZ_PEL, 400.0, 400.0, 400.0, 400.0], qint=LQ.Q_INT, r=LQ.R_CTRL)
        Hq = D.N[6:18, :]
        # Pelvis position and attitude: exact forward kinematics + IMU (see _lqr_torque). Velocity: linear rate rows.
        R0 = Rot.from_quat([imu_quat[1], imu_quat[2], imu_quat[3], imu_quat[0]])     # MuJoCo wxyz -> scipy xyzw
        j0 = np.asarray(joints, float)[self.qadr - 7]
        Hdot = np.vstack([Hq, D.N[3:6, :]])                                           # rate rows: encoder rates and gyro
        lim = np.array([self.m.jnt_actfrcrange[self.m.joint(n).id][1] for n in LQ.LEG_NAMES])
        u0, resid = LQ.feedforward(D, part_kg=self.part_kg, wrist_body=self.wrist)
        route = None
        if self.pelvis_ref is not None and os.environ.get('LQR_ROUTE', ''):
            raise ValueError('pelvis_ref and LQR_ROUTE are exclusive (both set the pelvis reference)')
        rp = os.environ.get('LQR_ROUTE', '')                 # DEVELOPMENT: planner lead/route file for arm motion (default off)
        if rp:
            zf = np.load(rp)
            route = dict(t_join=float(zf['t_join']), dxy=np.asarray(zf['base_end'] - zf['base_start'], float)[:2],
                         arm_qadr=np.array([self.m.joint(n).qposadr[0] for n in LQ.ARM_NAMES]),
                            waist_yaw_qadr=int(self.m.joint('waist_yaw_joint').qposadr[0]))
        b0 = LQ._bias(self.m, D.qnom, None)[0]
        pg0 = np.zeros(self.m.nv); pg0[D.dofs] = LQ.part_generalized(self.m, D.qnom, D.dofs, self.wrist, self.part_kg)
        b0 = b0 - pg0                                       # robot gravity minus the held part's load (reference)
        dd = mj.MjData(self.m); dd.qpos[:] = q; mj.mj_kinematics(self.m, dd); mj.mj_comPos(self.m, dd)
        hp = LQ.hull_halfplanes(LQ.contact_points_xy(self.m, dd, ('left_ankle_roll_link', 'right_ankle_roll_link')))
        com0 = dd.subtree_com[self.m.body('pelvis').id][:2].copy()
        self.lqr = dict(D=D, K=K, lim=lim, u0=u0, I=np.zeros(2), route=route, b0=b0,
                        R0=R0, ank0=LQ.ankle_rel(self.m, self.qadr, j0), j0=j0, Hdot_pinv=np.linalg.pinv(Hdot),
                        hp=hp, com0=com0, Ccom=D.com_map(), zref_prev=np.zeros(6), guard_frozen=0,
                        Bpinv=np.linalg.pinv(D.Bf), G=D.G, N=D.N, arm0=np.asarray(joints, float)[29:36].copy(), tau0=None,
                        joints0=np.asarray(joints, float)[self.qadr - 7].copy(),
                        resid=resid, log=[], sat=0)

    def _lqr_torque(self, t, joints, rates, imu_quat, legs_motor_ids):
        from . import standlqr as LQ
        L = self.lqr
        D = L['D']
        drate = np.asarray(rates, float)[self.dadr - 6]                          # encoder rates of the 12 leg joints
        # Pelvis position and attitude by exact forward kinematics: the planted ankles stay where they were at switch-in, so
        # pelvis = ankle_ref - R_imu * r_ankle(encoders) (averaged over both feet). Attitude from the IMU. Velocity from the
        # linearised rate rows (small signals).
        Rimu = Rot.from_quat([imu_quat[1], imu_quat[2], imu_quat[3], imu_quat[0]])
        r_now = LQ.ankle_rel(self.m, self.qadr, np.asarray(joints, float)[self.qadr - 7])
        pos, att = LQ.pelvis_estimate(L['ank0'], L['R0'], Rimu, r_now)
        # planted-feet monitor (flag only, no control change): the two feet must give the same pelvis position; a slip or a
        # tilt of a foot shows as a disagreement. Attitude errors of 0.2 deg give about 0.7 mm here (standlqr test).
        pf = L['R0'].apply(L['ank0']) - Rimu.apply(r_now)
        slip_mm = 1e3 * float(np.linalg.norm(pf[0, :2] - pf[1, :2]))
        L['slip_max_mm'] = max(L.get('slip_max_mm', 0.0), slip_mm)
        if slip_mm > SLIP_FLAG_MM:
            L['slip_flags'] = L.get('slip_flags', 0) + 1
        ydot = np.r_[drate, np.asarray(self.gyro, float)]
        # the law's state is the null-space coordinate z, with pelvis dofs = N[0:6] z (reviewer: pelvis coordinates break the loop)
        z_est = np.linalg.solve(L['N'][0:6, :], np.r_[pos, att])
        xh = np.r_[z_est, L['Hdot_pinv'] @ ydot]
        # CoP guard (reviewer): centre of mass outside the 80 % region of the support polygon freezes the planned shift and the integral
        com_xy = L['com0'] + L['Ccom'][:2] @ xh[:6]
        guard_ok = LQ.margin_fraction(com_xy, L['hp']) >= 1.25
        if not guard_ok:
            L['guard_frozen'] += 1
        zref = np.zeros(6); u_extra = np.zeros(12)
        if self.pelvis_ref is not None:
            pr = np.asarray(self.pelvis_ref(float(t - self.t_sw)), float)
            zref = np.linalg.solve(L['N'][0:6, :], pr)     # linear map: exact only near the switch-in posture (see offline IK check)
            if guard_ok:
                L['zref_prev'] = zref.copy()
            else:
                zref = L['zref_prev'].copy()
        if L['route'] is not None:
            qa = np.asarray(joints, float)[29:36]                                # right arm encoders (43-vector order)
            qfull = D.qnom.copy(); qfull[L['route']['arm_qadr']] = qa
            qfull[L['route']['waist_yaw_qadr']] = float(np.asarray(joints, float)[12])     # waist yaw (reviewer: 1.4 -> 0.3 deg)
            bb = LQ._bias(self.m, qfull, None)[0]
            pg = np.zeros(self.m.nv); pg[D.dofs] = LQ.part_generalized(self.m, qfull, D.dofs, self.wrist, self.part_kg)
            u_extra = L['Bpinv'] @ (L['N'].T @ ((bb - pg)[D.dofs] - L['b0'][D.dofs]))   # arm gravity and the held part's weight (encoders only)
            if L['tau0'] is None and float(np.max(np.abs(qa - L['arm0']))) > 2e-3:
                L['tau0'] = float(t)                                             # arm motion detected: route clock starts
            if L['tau0'] is not None:
                frac = min((t - L['tau0']) / L['route']['t_join'], 1.0)
                # planned pelvis xy shift only: height, roll, pitch, yaw of the pelvis held at the switch-in values (reviewer)
                zref = np.linalg.solve(L['N'][0:6, :], np.r_[L['route']['dxy'] * frac, np.zeros(4)])
                if guard_ok:
                    L['zref_prev'] = zref.copy()
                else:
                    zref = L['zref_prev'].copy()                  # held at the last accepted shift
                u_extra = u_extra + L['Bpinv'] @ (L['G'] @ zref)
        du = -L['K'] @ np.r_[xh[:6] - zref, xh[6:], L['I']]
        tot = L['u0'] + u_extra + du
        saturated = bool(np.any(np.abs(tot) > L['lim']))
        tot = np.clip(tot, -L['lim'], L['lim'])
        if saturated:
            L['sat'] += 1
        elif not guard_ok:
            pass                                          # guard: integral frozen outside the 80 % region
        else:                                             # anti-windup: integrate only while not saturated
            L['I'] = L['I'] + LQ.DT_CTRL * (D.N[0:2, :] @ (xh[:6] - zref))
        if self.u_prev is not None:                     # take-over offset: starts at the measured torque, decays to the law (no step)
            if self.blend_off is None:
                self.blend_off = np.asarray(self.u_prev, float) - tot
            w = max(0.0, 1.0 - (float(t) - self.t_sw) / self.blend_s)
            tot = np.clip(tot + w * self.blend_off, -L['lim'], L['lim'])
        self.tau_last = tot.copy()                      # logging only: the same record the PD path keeps
        self.tau_max = np.maximum(self.tau_max, np.abs(tot))
        if int(round(t / LQ.DT_CTRL)) % 500 == 0:
            L['log'].append(dict(t=round(float(t), 3), z=[round(float(v), 5) for v in xh[:6]], pelvis_xyz=[round(float(v), 5) for v in pos], att=[round(float(v), 5) for v in att], I=[round(float(v), 5) for v in L['I']],
                                 tau=[round(float(v), 2) for v in tot]))
        return tot

    def torque(self, t, joints, rates, imu_quat, legs_motor_ids):
        """Returns the 12 leg torques (actuator order = NAMES order), clipped by the caller."""
        if self.controller == 'lqr':
            return self._lqr_torque(t, joints, rates, imu_quat, legs_motor_ids)
        full = np.zeros(43)
        full[legs_motor_ids] = self.q0
        tau_pd = np.asarray(self.nav_torque(full, joints, rates), float)[legs_motor_ids]
        tau = tau_pd + self.ff
        self._tau_pre = tau.copy()
        roll, pitch = _rpy(imu_quat)
        dr, dp = roll - self.roll0, pitch - self.pitch0
        # Sign (see planC_sign.txt): the pelvis receives the reaction -tau of each joint torque. A positive pitch or roll
        # error needs a nose-up / upright torque on the pelvis, so the restoring joint torque is positive.
        tau[4] += KP_ANKLE_PITCH * dp
        tau[10] += KP_ANKLE_PITCH * dp
        tau[0] += KP_HIP_PITCH * dp
        tau[6] += KP_HIP_PITCH * dp
        tau[5] += KP_ANKLE_ROLL * dr
        tau[11] += KP_ANKLE_ROLL * dr
        tau[1] += KP_HIP_ROLL * dr
        tau[7] += KP_HIP_ROLL * dr
        self.tau_last = tau.copy()
        self.tau_max = np.maximum(self.tau_max, np.abs(tau))
        return tau


def summary(bal):
    """Run record of the balance hold (saved to run.json): switch-in time and posture, feedforward, torque maxima and limits."""
    if bal is None:
        return None
    return dict(request_t=bal.request_t, t_switch=bal.t_sw, switch_joints=None if bal.q0 is None else [round(float(x), 4) for x in bal.q0],
                ff_nm=[round(float(x), 2) for x in bal.ff], base_residual=None if getattr(bal, 'base_residual', None) is None
                else [round(float(x), 4) for x in bal.base_residual], tau_max_nm=[round(float(x), 2) for x in bal.tau_max],
                tau_last_nm=None if bal.tau_last is None else [round(float(x), 2) for x in bal.tau_last],
                kp_ankle_pitch=KP_ANKLE_PITCH, kp_hip_pitch=KP_HIP_PITCH, kp_ankle_roll=KP_ANKLE_ROLL, kp_hip_roll=KP_HIP_ROLL,
                part_kg=bal.part_kg, leg_names=LEG_NAMES, log=bal.log, controller=bal.controller,
                push_n=os.environ.get('PUSH_N', '0'), push_t=os.environ.get('PUSH_T', ''), lqr_route=os.environ.get('LQR_ROUTE', ''),
                lqr_log=None if bal.lqr is None else bal.lqr['log'], lqr_saturated_ticks=None if bal.lqr is None else bal.lqr['sat'],
                route_tau0=None if bal.lqr is None or bal.lqr.get('tau0') is None else round(float(bal.lqr['tau0']), 4),
                slip_flags=None if bal.lqr is None else bal.lqr.get('slip_flags', 0), slip_max_mm=None if bal.lqr is None else round(bal.lqr.get('slip_max_mm', 0.0), 3))
