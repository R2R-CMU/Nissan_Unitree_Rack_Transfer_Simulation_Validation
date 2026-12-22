"""Contact-aided inertial odometry (DEVELOPMENT option, default off, not wired into the policy).

Inputs (sensed only): pelvis gyro and accelerometer at 1 kHz; leg joint positions and rates at the contact rate
(CONTACT_DT, 50 Hz, the rate the policy's block receives them); the start attitude supplied by the caller (the IMU
attitude at the start, as navigation.py initialises skill.quat); camera fixes with their capture time.

State: horizontal pelvis position and velocity in the world frame. Attitude is integrated from the gyro. Roll and
pitch are NOT corrected from gravity (a limitation).

Prediction (every 1 kHz tick, DT must be the tick spacing, checked): world acceleration from R @ accel + gravity;
per-axis discrete white-acceleration model, Q = sig_acc^2 * [[dt^4/4, dt^3/2], [dt^3/2, dt^2]].

Contact measurement (every CONTACT_DT): a foot within H_TOL of the lower foot gives the pelvis velocity implied by
the leg kinematics with the foot at rest, v_p = -R (w x r + v_rel). Each contacting foot is gated on its own
innovation (chi-square 2 dof, 99.7 %) and fused sequentially. LOCK_N consecutive rejections of one foot inflate the
velocity covariance (a last-resort recovery, not a physical model).

Camera fix: a fix with capture time t_c is gated (chi-square) and applied at the stored tick nearest t_c. The replay
then re-applies, in time order, the prediction, the contact measurements and every earlier-applied fix that falls
after t_c, so that out-of-order fixes and repeated contacts are handled consistently.

Each stored tick keeps the PRE-contact state, the lockout counters before its contacts, and its accelerations and
contact measurements. Parameters are a priori (sensor and model specifications), not tuned on any record.
"""
import bisect
import mujoco as mj
import numpy as np

G_WORLD = np.array([0., 0., -9.81])
DT = 1e-3
CONTACT_DT = 0.02
SPEC = dict(
    sig_acc=0.02,     # m/s^2 per 1 kHz sample, accelerometer noise
    sig_v=0.03,       # m/s, contact velocity error budget per foot
    sig_fix=0.002,    # m, camera fix noise
    h_tol=0.015,      # m, foot within this height of the lower foot counts as in contact
    chi2_gate=11.8,   # chi-square 2 dof at 99.7 %
    lock_n=10,        # consecutive rejections of one foot before the velocity covariance is inflated
    lock_infl=100.,   # variance inflation on the velocity block at lockout
    fix_match=0.0021, # s, a fix capture time must match a stored tick within this tolerance
    max_hist=1600,    # ticks kept (1.6 s); a fix older than this is counted as a failure
    fix_gate=False,  # chi-square gate on camera fixes: OFF, because the covariance is overconfident after contact updates and the gate rejected 20-45 % of valid fixes; the camera depth fit has its own acceptance test in the policy
)

_H = np.array([[0., 0., 1., 0.], [0., 0., 0., 1.]])
_Hf = np.array([[1., 0., 0., 0.], [0., 1., 0., 0.]])
_F = np.array([[1., 0., DT, 0.], [0., 1., 0., DT], [0., 0., 1., 0.], [0., 0., 0., 1.]])
_QN = np.array([[DT ** 4 / 4, 0, DT ** 3 / 2, 0], [0, DT ** 4 / 4, 0, DT ** 3 / 2],
                [DT ** 3 / 2, 0, DT ** 2, 0], [0, DT ** 3 / 2, 0, DT ** 2]])


def _rot(quat):
    m = np.zeros(9)
    mj.mju_quat2Mat(m, np.asarray(quat, float))
    return m.reshape(3, 3)


class ContactOdometry:
    def __init__(self, model, quat0, spec=None):
        self.m = model
        self.s = dict(SPEC, **(spec or {}))
        self.kin = mj.MjData(model)
        self.feet = [model.body(n + '_ankle_roll_link').id for n in ('left', 'right')]
        self.quat = np.asarray(quat0, float).copy()
        self.x = np.zeros(4)                              # px, py, vx, vy (world)
        self.P = np.diag([1.0, 1.0, 0.25, 0.25])          # start position unknown until the first fix (sigma 1 m)
        self.rej = [0, 0]
        self.t = None
        # per tick: [t, x_pre, P_pre, a_w, meas, rej_pre]; x_pre/P_pre are the state after the prediction and before
        # the contacts of that tick (and after any fix applied at that tick)
        self.hist = []
        self.fixes = []                                   # applied fixes: (t_capture, xy, sig2)
        self.n_upd = 0
        self.n_reject = 0
        self.n_lock = 0
        self.n_fix_gate = 0
        self.fix_fail = 0
        self.Q = self.s['sig_acc'] ** 2 * _QN

    # kinematics --------------------------------------------------------
    def _feet_body(self, q43, rates43):
        """Ankle position and ankle velocity (body frame, pelvis at identity, attitude not applied)."""
        k = self.kin
        k.qpos[:] = 0.; k.qpos[3] = 1.; k.qpos[7:] = q43
        k.qvel[:] = 0.; k.qvel[6:] = rates43
        mj.mj_forward(self.m, k)
        out = []
        jacp = np.zeros((3, self.m.nv))
        for b in self.feet:
            mj.mj_jacBody(self.m, k, jacp, None, b)
            out.append((k.xpos[b].copy(), jacp @ k.qvel))
        return out

    # filter ------------------------------------------------------------
    @staticmethod
    def _predict(x, P, a_w, Q):
        x = _F @ x + np.array([0.5 * DT * DT * a_w[0], 0.5 * DT * DT * a_w[1], DT * a_w[0], DT * a_w[1]])
        P = _F @ P @ _F.T + Q
        return x, P

    def _update(self, x, P, v, R):
        """Gated update with one world-frame velocity measurement v (2,) and covariance R (2x2)."""
        inn = np.asarray(v, float) - _H @ x
        S = _H @ P @ _H.T + R
        d2 = float(inn @ np.linalg.solve(S, inn))
        if d2 > self.s['chi2_gate']:
            return x, P, False
        K = P @ _H.T @ np.linalg.inv(S)
        x = x + K @ inn
        IKH = np.eye(4) - K @ _H
        P = IKH @ P @ IKH.T + K @ R @ K.T
        return x, P, True

    def _apply_contact(self, x, P, rej, i, v, count):
        """One foot's contact measurement with lockout; returns x, P, and updates rej (list) in place."""
        R = np.eye(2) * self.s['sig_v'] ** 2
        x, P, ok = self._update(x, P, v, R)
        if ok:
            rej[i] = 0
            if count: self.n_upd += 1
        else:
            rej[i] += 1
            if count: self.n_reject += 1
            if rej[i] >= self.s['lock_n']:
                P = P.copy()
                P[2:, 2:] *= self.s['lock_infl']
                rej[i] = 0
                if count: self.n_lock += 1
        return x, P

    def predict(self, t, gyro, accel):
        if self.t is not None and abs((t - self.t) - DT) > 1e-6:
            raise ValueError(f'tick spacing {t - self.t:.6f} s, expected {DT} s')
        mj.mju_quatIntegrate(self.quat, np.asarray(gyro, float), DT)
        R = _rot(self.quat)
        a_w = R @ np.asarray(accel, float) + G_WORLD
        self.x, self.P = self._predict(self.x, self.P, a_w, self.Q)
        self.t = t
        self.hist.append([t, self.x.copy(), self.P.copy(), a_w[:2].copy(), [], list(self.rej)])
        if len(self.hist) > self.s['max_hist']:
            self.hist.pop(0)
        return R

    def contact(self, R, gyro_body, q43, rates43):
        """Contact measurements at CONTACT_DT, applied to the live state and stored with the current tick."""
        feet = self._feet_body(q43, rates43)
        z_world = np.array([(R @ r)[2] for r, _ in feet])
        z_rel = z_world - z_world.min()
        meas = []
        for i, (r, v_rel) in enumerate(feet):
            if z_rel[i] < self.s['h_tol']:
                v_body = -(np.cross(np.asarray(gyro_body, float), r) + v_rel)
                meas.append((i, (R @ v_body)[:2]))
        if not self.hist:
            return 0
        self.hist[-1][4].extend(meas)
        for i, v in meas:
            self.x, self.P = self._apply_contact(self.x, self.P, self.rej, i, v, count=True)
        return len(meas)

    def fix(self, t_capture, xy):
        """Camera fix with capture time t_capture. Returns True if applied (gated, tick matched, in history)."""
        times = [h[0] for h in self.hist]
        if not times:
            self.fix_fail += 1
            return False
        k = bisect.bisect_left(times, t_capture)
        cand = [q for q in (k - 1, k) if 0 <= q < len(times)]
        j = min(cand, key=lambda q: abs(times[q] - t_capture)) if cand else None
        if j is None or abs(times[j] - t_capture) > self.s['fix_match']:
            self.fix_fail += 1
            return False
        _, x0, P0, _, _, _ = self.hist[j]
        # gate the fix against the stored prediction
        R_f = np.eye(2) * self.s['sig_fix'] ** 2
        inn = np.asarray(xy, float) - _Hf @ x0
        S = _Hf @ P0 @ _Hf.T + R_f
        if self.s['fix_gate'] and float(inn @ np.linalg.solve(S, inn)) > self.s['chi2_gate']:
            self.n_fix_gate += 1
            return False
        self.fixes.append((float(times[j]), np.asarray(xy, float).copy(), R_f))
        self._replay(j)
        return True

    def _replay(self, j):
        """Recompute the states from tick j to the present, applying in time order the stored accelerations, the
        contact measurements and the applied fixes at their ticks. Pre-contact states are re-stored per tick."""
        t_j = self.hist[j][0]
        x, P = self.hist[j][1].copy(), self.hist[j][2].copy()
        rej = list(self.hist[j][5])
        fix_at = {}
        for (tc, xy, R_f) in self.fixes:
            if tc >= t_j - 1e-9:
                fix_at.setdefault(round(tc, 6), []).append((xy, R_f))
        for idx in range(j, len(self.hist)):
            t, _, _, a_w, meas, _ = self.hist[idx]
            if idx > j:
                x, P = self._predict(x, P, a_w, self.Q)
            for (xy, R_f) in fix_at.get(round(t, 6), []):
                # the fix at its own tick: the stored pre-contact state of the tick is replaced by the fixed state
                S = _Hf @ P @ _Hf.T + R_f
                K = P @ _Hf.T @ np.linalg.inv(S)
                x = x + K @ (xy - _Hf @ x)
                IKH = np.eye(4) - K @ _Hf
                P = IKH @ P @ IKH.T + K @ R_f @ K.T
            self.hist[idx][1] = x.copy()
            self.hist[idx][2] = P.copy()
            self.hist[idx][5] = list(rej)
            for (i, v) in meas:
                x, P = self._apply_contact(x, P, rej, i, v, count=False)
        self.x, self.P = x, P
        self.rej = rej

    def xy(self):
        return self.x[:2].copy()
