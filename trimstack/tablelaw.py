"""Take-over law with a precomputed ramp table (leg reference, feedforward u0, gain K, null-space map N, Bpinv per 0.1 s).

Interface:
  law = TableLaw(model, table_path, wrist_body, part_kg)
  law.start(t_take, joints43, imu_quat)            # take-over tick: measured joints and IMU attitude
  tau = law.step(t, joints43, rates43, imu_quat, gyro)   # 12 leg torques (actuator order = standlqr.LEG_NAMES), per 1 ms tick
  law.status: dict(guard, slip_flags, slip_max_mm, sat, I)
Uses only encoders (joints, rates), the IMU quaternion and the gyro. The table (planner-convention ramp, slerp attitude, the
arm at the carry posture) is the reference; the measured arm gravity difference from the carry posture is added each tick.
Pure except for the integral and the flags. Table time 0 is the take-over tick (the table is built from the arrival state).
"""
import numpy as np
import mujoco as mj
from scipy.spatial.transform import Rotation as Rot
from . import standlqr as LQ

DT = 0.001


def _prot(rpy):                    # planner convention: Rot.from_euler('zyx', [yaw, pitch, roll])
    return Rot.from_euler('zyx', [rpy[2], rpy[1], rpy[0]])


class TableLaw:
    def __init__(self, model, table_path, wrist_body, part_kg):
        self.m = model
        tb = np.load(table_path, allow_pickle=True)
        self.t = np.asarray(tb['t'], float)
        self.pel = np.asarray(tb['pel'], float)            # xyz + planner rpy
        self.legs = np.asarray(tb['legs'], float)
        self.u0 = np.asarray(tb['u0'], float)
        self.Kp = np.asarray(tb['Kp'], float)               # (n, 12, 14) gains on [e, edot, I] (pelvis coordinates)
        self.M = np.asarray(tb['M'], float)                 # (n, 12, 18) arm gravity map Bpinv N^T (basis-free)
        self.V = np.asarray(tb['V'], float)                 # (n, 6, 12+3) pelvis-rate map from the encoder rates and gyro, per row
        self.arm_carry = np.asarray(tb['arm_carry'], float)
        self.wy_carry = float(tb['wy_carry'])
        self.q0 = np.asarray(tb['q0'], float)
        self.part_kg = part_kg
        self.wrist = wrist_body
        self.qadr = np.array([model.joint(n).qposadr[0] for n in LQ.LEG_NAMES])
        self.dofs = np.r_[0:6, [model.joint(n).dofadr[0] for n in LQ.LEG_NAMES]]
        self.ARMQ = [model.joint(n).qposadr[0] for n in LQ.ARM_NAMES]
        self.WY = model.joint('waist_yaw_joint').qposadr[0]
        self.lim = np.array([model.jnt_actfrcrange[model.joint(n).id][1] for n in LQ.LEG_NAMES])
        self.t0 = None
        self.I = np.zeros(2)
        self.u_prev = None
        self.blend_s = 0.5
        self.blend_off = None
        self.status = dict(guard=False, slip_flags=None, slip_max_mm=None, sat=0)     # guard and slip monitor NOT ported: None, not a claim
        self.lastz = None

    def _row(self, tau):
        """Linear interpolation between 0.1 s rows (clamped at the ends)."""
        tau = float(np.clip(tau, self.t[0], self.t[-1]))
        i = int(np.searchsorted(self.t, tau, side='right') - 1)
        i = min(max(i, 0), len(self.t) - 2)
        w = (tau - self.t[i]) / (self.t[i + 1] - self.t[i])
        lerp = lambda a: (1 - w) * a[i] + w * a[i + 1]
        return dict(pel=lerp(self.pel), legs=lerp(self.legs), u0=lerp(self.u0), Kp=lerp(self.Kp), M=lerp(self.M), V=lerp(self.V))

    def start(self, t_take, joints43, imu_quat, u_prev=None, blend_s=0.5):
        self.t0 = float(t_take)
        self.u_prev = None if u_prev is None else np.asarray(u_prev, float)
        self.blend_s = float(blend_s)
        self.blend_off = None
        q = np.asarray(joints43, float)
        self.R_take = Rot.from_quat([imu_quat[1], imu_quat[2], imu_quat[3], imu_quat[0]])
        self.ank0 = LQ.ankle_rel(self.m, self.qadr, q[self.qadr - 7])
        self.R_arr = _prot(self.pel[0, 3:6])                # table start attitude (arrival)

    def _ref(self, tau):
        r = self._row(tau)
        p_rel = r['pel'][:3] - self.pel[0, :3]              # displacement of the reference from the take-over pose
        R_ref = _prot(r['pel'][3:6])
        a_rel = (self.R_arr.inv() * R_ref).as_rotvec()     # attitude reference relative to the arrival attitude
        return r, p_rel, a_rel

    def step(self, t, joints43, rates43, imu_quat, gyro):
        tau = float(t) - self.t0
        q = np.asarray(joints43, float)
        R_now = Rot.from_quat([imu_quat[1], imu_quat[2], imu_quat[3], imu_quat[0]])
        r_now = LQ.ankle_rel(self.m, self.qadr, q[self.qadr - 7])
        pos, att = LQ.pelvis_estimate(self.ank0, self.R_take, R_now, r_now)     # displacement from take-over, measured
        r, p_ref, a_ref = self._ref(tau)
        e = np.r_[pos - p_ref, att - a_ref]                 # pelvis error (xyz, rotvec) relative to the reference
        y = np.r_[np.asarray(rates43, float)[self.dofs[6:] - 6], np.asarray(gyro, float)]
        edot = r['V'] @ y                                   # pelvis rate with the row's own geometry
        x = np.r_[e, edot, self.I]
        du = -r['Kp'] @ x
        # measured arm gravity relative to the carry posture (encoders only)
        qfull_ref = self.m.qpos0.copy()
        qfull_ref[self.qadr] = r['legs']
        qfull_ref[0:3] = self.pel[0, :3] + p_ref
        qfull_meas = qfull_ref.copy()
        qfull_meas[self.ARMQ] = q[np.array(self.ARMQ) - 7]
        qfull_meas[self.WY] = q[self.WY - 7]
        qfull_ref[self.ARMQ] = self.arm_carry
        qfull_ref[self.WY] = self.wy_carry
        bm = self._bias(qfull_meas)
        br = self._bias(qfull_ref)
        u_arm = r['M'] @ (bm - br)[self.dofs]
        raw = r['u0'] + u_arm + du
        if self.blend_off is None and self.u_prev is not None:
            self.blend_off = self.u_prev - raw            # take-over step: the law starts at the previous torque
        if self.blend_off is not None:
            raw = raw + self.blend_off * max(0.0, 1.0 - tau / self.blend_s)   # offset decays to zero over blend_s
        tot = np.clip(raw, -self.lim, self.lim)
        saturated = bool(np.any(np.abs(raw) > self.lim))
        if saturated:
            self.status['sat'] += 1
        else:
            self.I = self.I + DT * e[0:2]                  # equals N[0:2] z of the row basis: pelvis integral
        self.status['I'] = self.I.copy()
        self.lastz = e.copy()
        return tot

    def _bias(self, qpos):
        d = mj.MjData(self.m)
        d.qpos[:] = qpos
        mj.mj_forward(self.m, d)
        return np.array(LQ._bias(self.m, qpos, None)[0]).ravel()
