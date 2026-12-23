"""DEVELOPMENT, default off (TRIM_INSERT_CONT=<path npz> or 'hold'): continuation after the transit test (S0-15).

Take-over: the first tick at which legs_quiet holds (see below) after the transit leg has ended with ok; the foot
distance is checked from the leg encoders. From that tick the legs are the BalanceHold torques (standhold.py,
controller 'lqr'), with the difference between the applied torque at take-over and the balance torque at take-over
decaying with (1 - w), so the first output equals the torque applied on the previous tick and the feedback is kept.
The waist and right arm follow the joint path file (PD about the path, with its derivative), unless the run is
hold-only. The run ends after the hold. Falls (IMU tilt above TILT_FAIL_RAD) and a missed rest gate end the run
with a FAILED reason.
Path file (npz): t (N,), q (N, 8), joint_names: the 8 names of PATH_JOINTS in any order (mapped by name).
"""
import hashlib
import json
import os

import numpy as np
import mujoco as mj

PATH_JOINTS = ('right_shoulder_pitch_joint', 'right_shoulder_roll_joint', 'right_shoulder_yaw_joint', 'right_elbow_joint',
               'right_wrist_roll_joint', 'right_wrist_pitch_joint', 'right_wrist_yaw_joint', 'waist_yaw_joint')   # planner order
BLEND_S = 0.5          # blend from the applied torque at take-over to the balance torque (s)
HOLD_S = 1.0           # hold of the last path posture before the end (path runs, s)
# legs_quiet: closeout.windowed_quiet (dev/dock-one-controller bff4ac62d) without its camera term, by coordinator decision
# (2026-12-23): same 0.3 s window, same leg-rate and gyro limits; the foot test is the encoder foot-distance check.
REST_WIN_S = 0.3
REST_LEG_MEAN = 0.25   # mean L2 norm of the 12 leg joint rates over the window (rad/s)
REST_GYRO_MEAN = 0.15  # mean L2 norm of the pelvis gyro over the window (rad/s)
FOOT_DRIFT_M = 0.003   # the two ankle bodies move less than 3 mm relative to each other over the window
DEADLINE_S = 3.0       # no legs_quiet within this time after the transit leg ended: FAILED
TILT_FAIL_RAD = 0.26   # tilt of the pelvis z axis away from its reference attitude above this ends the run (15 deg; coordinator)


def load_path(fn):
    """Read and check the path file. Columns are mapped by joint name to PATH_JOINTS. Raises ValueError on a missing,
    extra or repeated name, a wrong shape, non-increasing time or non-finite values."""
    z = np.load(fn)
    names = [str(x) for x in z['joint_names']]
    if sorted(names) != sorted(PATH_JOINTS) or len(set(names)) != len(names):
        raise ValueError('path joint_names must be the 8 path joints (each once), got %s' % (names,))
    t = np.asarray(z['t'], float)
    q_file = np.asarray(z['q'], float)
    if q_file.ndim != 2 or q_file.shape != (len(t), len(names)) or len(t) < 2:
        raise ValueError('path q must be (N, 8) with N = len(t) >= 2')
    q = q_file[:, [names.index(n) for n in PATH_JOINTS]]
    if np.any(np.diff(t) <= 0):
        raise ValueError('path t must be strictly increasing')
    if not (np.all(np.isfinite(t)) and np.all(np.isfinite(q))):
        raise ValueError('path contains non-finite values')
    return t, q


def arm_gains(m, arm, names=PATH_JOINTS):
    """kp, kd, force limit of the path joints. The carry's arm arrays are indexed by ACTUATOR id (motion._Arm: kp (nu),
    limit = jnt_actfrcrange of each actuator's joint); mapping is by actuator name."""
    act = np.array([int(m.actuator(n).id) for n in names])
    return np.asarray(arm.kp, float)[act], np.asarray(arm.kd, float)[act], np.asarray(arm.limit, float)[act]


def leg_limits(m, leg_ids):
    """Torque limit of each leg actuator: the range of its joint (the actuator forcerange is zero in this model)."""
    return np.array([m.jnt_actfrcrange[int(m.actuator_trnid[int(i), 0]), 1] for i in leg_ids], float)


def feet_fn(m, ankle_bodies=('left_ankle_roll_link', 'right_ankle_roll_link')):
    """Foot distance from the leg encoders and the IMU attitude: the ankle body positions with the pelvis at the IMU
    attitude (so a sway of the pelvis does not count as foot motion). Returns f(joints43, imu_quat) -> 3-vector."""
    d = mj.MjData(m)
    lid, rid = m.body(ankle_bodies[0]).id, m.body(ankle_bodies[1]).id

    def f(joints, quat):
        d.qpos[:] = 0.0
        d.qpos[3:7] = np.asarray(quat, float) / np.linalg.norm(quat)
        d.qpos[7:50] = np.asarray(joints, float)
        mj.mj_kinematics(m, d)
        return d.xpos[lid] - d.xpos[rid]
    return f


def _z_axis(quat):
    w, x, y, z = np.asarray(quat, float) / np.linalg.norm(quat)
    return np.array([2 * (x * z + w * y), 2 * (y * z - w * x), 1 - 2 * (x * x + y * y)])


def tilt_rad(imu_quat, ref_quat):
    """Angle between the pelvis z axis now and at the reference attitude (MuJoCo wxyz). The reference is the attitude at
    the end of the transit's last lat_hold, so the 6 deg roll of the later target does not count as a fall."""
    c = float(np.dot(_z_axis(imu_quat), _z_axis(ref_quat)))
    return float(np.arccos(np.clip(c, -1.0, 1.0)))


def legs_quiet(leg_mean, gyro_mean, foot_drift):
    """True when the window means are under their limits and the foot distance moved less than FOOT_DRIFT_M.
    None (window not full) is not quiet."""
    return (leg_mean is not None and gyro_mean is not None and foot_drift is not None
            and leg_mean < REST_LEG_MEAN and gyro_mean < REST_GYRO_MEAN and foot_drift < FOOT_DRIFT_M)


def path_ref(t, q, s):
    """Reference posture and rate at s seconds after take-over. Holds the last posture after the path end."""
    qd_all = np.gradient(q, t, axis=0)
    if s >= t[-1]:
        return q[-1].copy(), np.zeros(q.shape[1])
    s = max(s, t[0])
    qr = np.array([np.interp(s, t, q[:, j]) for j in range(q.shape[1])])
    qd = np.array([np.interp(s, t, qd_all[:, j]) for j in range(q.shape[1])])
    return qr, qd


def blend_weight(s):
    """Smoothstep from 0 to 1 over BLEND_S (zero slope at both ends)."""
    u = min(max(s / BLEND_S, 0.0), 1.0)
    return 10 * u ** 3 - 15 * u ** 4 + 6 * u ** 5


def _sha(fn):
    return hashlib.sha256(open(fn, 'rb').read()).hexdigest()


class Continuation:
    """State machine: 'wait' -> 'cont' -> 'done'. Call update() once per control tick."""

    def __init__(self, path_file, m, leg_ids, make_balance, arm_gain, arm_lim, leg_lim, feet, log=print,
                 hold_s=HOLD_S, log_file=None, min_arm_s=0.0, gate=None):
        # path_file None: hold-only run (legs only; the arm stays with the carry's own hold). Ends hold_s after take-over.
        self.hold_only = path_file is None
        self.hold_s = float(hold_s)
        if self.hold_only:
            self.t_path, self.q_path = np.array([0.0, 1.0]), np.zeros((2, len(PATH_JOINTS)))
        else:
            self.t_path, self.q_path = load_path(path_file)
        self.path_file = path_file
        self.arm_ids = np.array([int(m.actuator(n).id) for n in PATH_JOINTS])
        self.arm_q = np.array([int(m.joint(n).qposadr[0]) - 7 for n in PATH_JOINTS])   # index into obs.joints (43)
        self.leg_ids = np.asarray(leg_ids, int)
        self.make_balance = make_balance       # (t, joints, imu_quat) -> BalanceHold-like object (not yet switched in)
        self.arm_kp, self.arm_kd = arm_gain
        self.arm_lim = np.asarray(arm_lim, float)
        self.leg_lim = np.asarray(leg_lim, float)
        self.feet = feet
        self.log = log
        self.log_file = log_file
        self.gate = gate                      # optional callable(t) -> None or a refusal reason, checked on the take-over tick
        self.min_arm_s = float(min_arm_s)     # the chain: no take-over earlier than this after the 'docked' arm (0 = run 1)
        self.state = 'wait'
        self.t_leg = None
        self.t0 = None
        self.bal = None
        self.prev0 = None            # applied leg torque at take-over (fixed)
        self.bal0 = None             # balance torque at take-over (fixed)
        self.first_step = None
        self.hist = []              # (t, leg L2, gyro L2, foot vector) over the window
        self.imu_ref = None         # pelvis attitude at the end of the last lat_hold (tilt reference)
        self.rows = []
        self.reason = ''

    def _quiet(self, t, joints, rates, gyro, imu_quat):
        leg = float(np.linalg.norm(np.asarray(rates, float)[:12]))
        g = float(np.linalg.norm(np.asarray(gyro, float)))
        self.hist.append((float(t), leg, g, np.asarray(self.feet(joints, imu_quat), float)))
        self.hist = [h for h in self.hist if t - h[0] <= REST_WIN_S + 1e-9]
        if t - self.hist[0][0] < REST_WIN_S * 0.95:
            return False
        leg_mean = float(np.mean([h[1] for h in self.hist]))
        gyro_mean = float(np.mean([h[2] for h in self.hist]))
        drift = float(max(np.linalg.norm(h[3] - self.hist[-1][3]) for h in self.hist))
        return legs_quiet(leg_mean, gyro_mean, drift)

    def update(self, t, joints, rates, gyro, imu_quat, leg_done, applied_legs):
        """Return (leg torques (12) or None, arm torques (8) or None, reason) for this tick. None = unchanged.
        leg_done: the final transit leg has ended with ok (set by the caller)."""
        if self.state == 'done':
            return None, None, self.reason
        if self.state == 'wait':
            if not leg_done:
                return None, None, ''
            if self.t_leg is None:
                self.t_leg = float(t)
                self.imu_ref = np.asarray(imu_quat, float).copy()
                self.bal = self.make_balance(t, joints, imu_quat)
                self.bal.gyro = np.asarray(gyro, float)
            if tilt_rad(imu_quat, self.imu_ref) > TILT_FAIL_RAD:
                self._finish('FAILED: pelvis tilt above %.2f rad from the reference at %.3f s (fall)' % (TILT_FAIL_RAD, t))
                return None, None, self.reason
            if float(t) - self.t_leg < self.min_arm_s:
                self._quiet(t, joints, rates, gyro, imu_quat)     # the quiet history fills from the arm
                return None, None, ''
            if not self._quiet(t, joints, rates, gyro, imu_quat):
                if float(t) - self.t_leg > DEADLINE_S:
                    self._finish('FAILED: legs_quiet not met within %.1f s of the transit leg end' % DEADLINE_S)
                    return None, None, self.reason
                return None, None, ''
            if self.gate is not None:
                why = self.gate(float(t))
                if why:
                    self._finish('FAILED: ' + why)
                    return None, None, self.reason
            self.bal.switch_in(t, joints, imu_quat)
            self.state = 'cont'
            self.t0 = float(t)
            self.prev0 = np.asarray(applied_legs, float).copy()
            self.bal.gyro = np.asarray(gyro, float)
            self.log(f'insert-cont take-over at {t:.3f} s; first leg torque equals applied previous tick')
            self.first_step = dict(t=round(float(t), 4), applied=[round(float(x), 3) for x in self.prev0])
        s = float(t) - self.t0
        if tilt_rad(imu_quat, self.imu_ref) > TILT_FAIL_RAD:
            self._finish('FAILED: pelvis tilt above %.2f rad from the reference at %.3f s (fall)' % (TILT_FAIL_RAD, t))
            return None, None, self.reason
        self.bal.gyro = np.asarray(gyro, float)
        tau_bal = np.asarray(self.bal.torque(t, joints, rates, imu_quat, self.leg_ids), float)   # called once per tick
        if self.bal0 is None:            # the balance torque of the first continuation tick (w = 0): legs equal prev0 there
            self.bal0 = tau_bal.copy()
            self.first_step['balance'] = [round(float(x), 3) for x in self.bal0]
        w = blend_weight(s)
        # the feedback stays intact: the difference at take-over decays, it is not a scaled torque
        legs = np.clip(tau_bal + (1 - w) * (self.prev0 - self.bal0), -self.leg_lim, self.leg_lim)
        if self.hold_only:
            arm = None
            qr = np.zeros(len(PATH_JOINTS))
        else:
            qr, qd = path_ref(self.t_path, self.q_path, s)
            q = np.asarray(joints, float)[self.arm_q]
            qdot = np.asarray(rates, float)[self.arm_q]
            arm = np.clip(self.arm_kp * (qr - q) + self.arm_kd * (qd - qdot), -self.arm_lim, self.arm_lim)
        self.rows.append(dict(t=round(float(t), 4), s=round(s, 4), w=round(w, 4), legs=[round(float(x), 3) for x in legs],
                              arm_ref=[round(float(x), 4) for x in qr], arm_tau=None if arm is None else [round(float(x), 3) for x in arm]))
        end = self.hold_s if self.hold_only else self.t_path[-1] + self.hold_s
        if s >= end:
            self._finish('insert continuation complete (hold %.1f s)' % self.hold_s)
        return legs, arm, self.reason if self.state == 'done' else ''

    def fail(self, reason):
        """End the continuation with a FAILED reason (navigation done, carry failure, any other exit). No-op after the end."""
        if self.state != 'done':
            self._finish(reason)

    def _finish(self, reason):
        self.state = 'done'
        self.reason = reason
        if self.log_file:
            from . import standhold as SH
            os.makedirs(os.path.dirname(os.path.abspath(self.log_file)), exist_ok=True)
            with open(self.log_file, 'w') as f:
                json.dump(dict(reason=reason, path_file=self.path_file, path_sha=_sha(self.path_file) if self.path_file else None,
                               first_step=self.first_step, rows=self.rows, balance=SH.summary(self.bal)),
                          f, default=float)
