"""Fused hold-state estimate: planted-foot leg pose plus rack-camera hand measurements (39bx, FUSION_NOTES.md).

DEVELOPMENT, default off: nothing in the engine, navigation or controller imports this module.

Inputs are policy-side only: 12 leg encoders, 3 waist encoders, the pelvis IMU quaternion and the sensed right-arm
encoders (for the hand in the base frame), the key base pose from the camera key frame, and camera hand poses in the
rack frame stamped at exposure. No truth is read here.

Model. The base pose in the rack frame is
    T(t) = Exp(d) * Rz(b (t - t0)) * T_key * T_leg(t0)^-1 * T_leg(t),
where T_leg is the planted-foot pose (PlantedBase variant V3), T_key the key base pose, and the state x = (dp, dth, b):
dp, dth the odom-to-rack offset (translation, rotation vector) and b the gyro yaw-rate bias. x is an error state
with a random-walk process model; the measurement is the camera hand pose, predicted as T(t_e) * H(t_e), where H is the
hand in the base frame from the sensed arm.

Delay. A measurement stamped at exposure t_e is released at t_e + delay + compute. The update is applied at t_e from
the buffered state and the correction is carried to the current state (the random-walk model makes that exact).

Gates (each rejection is counted with its reason): position innovation at most POS_CAP_M, rotation at most ROT_CAP_RAD,
Mahalanobis d^2 at most CHI2_6_999, and the offset translation at most pitch/2 where the pitch is a parameter read
from the rack CAD. Ten consecutive rejections set the 'invalid' flag; nothing is re-accepted silently.
"""
from collections import deque

import numpy as np
from scipy.spatial.transform import Rotation as Rot

from .planted_base import PlantedBase, PLANTED_VARIANTS, _quat_to_R, _yaw_R

CHI2_6_999 = 22.46            # chi-square, 6 dof, 99.9 %
POS_CAP_M = 0.010             # absolute position innovation cap (39bx pre-registration, gate b)
ROT_CAP_RAD = np.radians(1.0)  # absolute rotation innovation cap (gate b)
REJECT_RUN = 10               # consecutive rejections that set 'invalid' (gate e), latched
INVALID_P_FACTOR = 100.0      # ASSUMED: variance inflation of the offset block on 'invalid' (no factor in 39bx; registered here)
HIST_S = 1.0                  # buffer length for delayed measurements (s)
EPS = np.array([1e-6, 1e-6, 1e-6, 1e-7, 1e-7, 1e-7, 1e-5])


def make_T(R, p):
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = p
    return T


def _exp6(x):
    """Left perturbation: rotation exp(dth) about the world origin, translation dp (x[0:3] dp, x[3:6] dth)."""
    T = np.eye(4)
    T[:3, :3] = Rot.from_rotvec(x[3:6]).as_matrix()
    T[:3, 3] = x[0:3]
    return T


class HoldFusion:
    def __init__(self, leg_model, rack_pitch_m, s_pos_m, s_rot_rad, delay_s=0.10, compute_s=0.02,
                 q_pos=2.5e-6, q_rot=np.radians(0.01) ** 2, q_bias=np.radians(0.002) ** 2,
                 p0_pos=(3e-3) ** 2, p0_rot=np.radians(0.3) ** 2, p0_bias=np.radians(0.1) ** 2):
        """leg_model: the MuJoCo model for PlantedBase. rack_pitch_m: plate pitch from the rack CAD (parameter).
        s_pos_m, s_rot_rad: measurement sigmas per axis (the dev-record rule of 39bx, item 7).
        q_*: process spectral densities (per s). p0_*: initial variances at the key."""
        self.leg = PlantedBase(leg_model, **PLANTED_VARIANTS['V3'])
        self.d_max = 0.5 * float(rack_pitch_m)
        # s_pos_m, s_rot_rad: per-axis sigmas (scalar or length-3), item 7 of 39bx
        self.R = np.diag(np.concatenate([np.broadcast_to(np.asarray(s_pos_m, float), (3,)) ** 2,
                                         np.broadcast_to(np.asarray(s_rot_rad, float), (3,)) ** 2]))
        self.delay = float(delay_s) + float(compute_s)
        self.Q = np.array([q_pos] * 3 + [q_rot] * 3 + [q_bias])
        self.P = np.diag([p0_pos] * 3 + [p0_rot] * 3 + [p0_bias])
        self.x = np.zeros(7)            # dp (3), dth (3), b (1)
        self.t0 = None
        self.T_key = None
        self.T_leg0_inv = None
        self.t = None
        self.hist = deque()             # (t, x, P, T_leg, H) for the last HIST_S seconds
        self.pending = []               # measurements not yet released: (t_e, T_hand_meas, H)
        self.consec_rej = 0
        self.invalid = False
        self.counts = dict(accepted=0, rej_pos=0, rej_rot=0, rej_maha=0, rej_bound=0, late_lookup=0)

    # ---- leg side
    def push_leg(self, t, legs12, waist3, imu_quat):
        """One 100 Hz leg step. Returns the leg pose T_leg (4x4) in the leg frame."""
        o = self.leg.step(legs12, waist3, imu_quat)
        R = _yaw_R(o[3]) @ _quat_to_R(np.asarray(imu_quat, float))
        return make_T(R, o[:3])

    def set_key(self, t0, T_key, T_leg_t0):
        """Key base pose in the rack frame at hold start t0 (from the camera key frame; T_key is None if refused)."""
        self.t0 = float(t0)
        if T_key is None:              # key refused: no output (gate a)
            self.T_key = None
            self.T_leg0_inv = None
            self.t = None
            return
        self.T_key = np.asarray(T_key, float)
        self.T_leg0_inv = np.linalg.inv(np.asarray(T_leg_t0, float))
        self.t = float(t0)

    def pose(self, x, t, T_leg):
        """Base pose in the rack frame for state x at time t with leg pose T_leg."""
        dt = t - self.t0
        Rz = _yaw_R(x[6] * dt)
        Tz = make_T(Rz, np.zeros(3))
        return _exp6(x[:6]) @ Tz @ self.T_key @ self.T_leg0_inv @ T_leg

    def predict_hand(self, x, t, T_leg, H):
        return self.pose(x, t, T_leg) @ H

    # ---- filter steps
    def _store(self, t, T_leg, H):
        self.hist.append((t, self.x.copy(), self.P.copy(), T_leg, H))
        while self.hist and t - self.hist[0][0] > HIST_S:
            self.hist.popleft()

    def step(self, t, T_leg, H):
        """Advance to time t (100 Hz tick): random-walk propagation of the offset state, buffer the state."""
        if self.T_key is None:
            return None
        if self.t is not None and t > self.t:
            self.P = self.P + np.diag(self.Q) * (t - self.t)
        self.t = float(t)
        self._store(t, T_leg, H)
        return self.pose(self.x, t, T_leg)

    def offer(self, t_e, T_hand_meas, H_at_e):
        """A camera hand measurement stamped at exposure t_e (arrives at t_e + delay)."""
        self.pending.append((float(t_e), np.asarray(T_hand_meas, float), np.asarray(H_at_e, float)))

    def release(self, t_now):
        """Apply every pending measurement whose release time is at or before t_now (in exposure order)."""
        if self.T_key is None:
            return
        due = sorted([m for m in self.pending if m[0] + self.delay <= t_now + 1e-9], key=lambda m: m[0])
        self.pending = [m for m in self.pending if m[0] + self.delay > t_now + 1e-9]
        for t_e, Tm, H in due:
            self._update(t_e, Tm, H)

    def _state_at(self, t_e):
        for h in reversed(self.hist):
            if abs(h[0] - t_e) < 1e-9:
                return h
        return None

    def _update(self, t_e, Tm, H):
        h = self._state_at(t_e)
        if h is None:
            self.counts['late_lookup'] += 1
            return None
            return
        _, x_e, P_e, T_leg_e, _ = h
        pred = self.predict_hand(x_e, t_e, T_leg_e, H)
        r = np.concatenate([Tm[:3, 3] - pred[:3, 3], Rot.from_matrix(Tm[:3, :3] @ pred[:3, :3].T).as_rotvec()])
        if np.linalg.norm(r[:3]) > POS_CAP_M:
            return self._reject('rej_pos')
        if np.linalg.norm(r[3:]) > ROT_CAP_RAD:
            return self._reject('rej_rot')
        J = np.zeros((6, 7))
        for k in range(7):
            e = np.zeros(7)
            e[k] = EPS[k]
            pp = self.predict_hand(x_e + e, t_e, T_leg_e, H)
            pm = self.predict_hand(x_e - e, t_e, T_leg_e, H)
            J[:3, k] = (pp[:3, 3] - pm[:3, 3]) / (2 * EPS[k])
            J[3:, k] = Rot.from_matrix(pp[:3, :3] @ pm[:3, :3].T).as_rotvec() / (2 * EPS[k])
        S = J @ P_e @ J.T + self.R
        d2 = float(r @ np.linalg.solve(S, r))
        if d2 > CHI2_6_999:
            return self._reject('rej_maha')
        K = P_e @ J.T @ np.linalg.inv(S)
        dx = K @ r
        if np.linalg.norm(dx[:3] + x_e[:3]) > self.d_max:
            return self._reject('rej_bound')
        I = np.eye(7)
        P_new = (I - K @ J) @ P_e @ (I - K @ J).T + K @ self.R @ K.T
        dP = P_new - P_e
        # carry the correction and the covariance change to the buffered states after t_e and to the current state
        self.x = self.x + dx
        self.P = self.P + dP
        for i, (t_h, x_h, P_h, Tl, Hh) in enumerate(self.hist):
            if t_h >= t_e - 1e-9:
                self.hist[i] = (t_h, x_h + dx, P_h + dP, Tl, Hh)
        self.consec_rej = 0          # a later accept does not clear 'invalid' (latched, gate e)
        self.counts['accepted'] += 1

    def _reject(self, key):
        self.counts[key] += 1
        self.consec_rej += 1
        if self.consec_rej >= REJECT_RUN and not self.invalid:
            self.invalid = True
            self.P = self.P.copy()
            self.P[:6, :6] *= INVALID_P_FACTOR   # inflate the offset block once; no re-acceptance (gate e)
        return None
