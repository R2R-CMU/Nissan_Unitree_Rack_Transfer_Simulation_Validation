"""v14 rest pose, policy side only.

After the stop the policy runs the destination rack fit on its own head depth frames while the pelvis is at rest. The attitude
used by the fit is a slow complementary fusion: the gyro is integrated from the policy's own attitude at the carry start, and
roll and pitch are pulled toward the accelerometer gravity direction with time constant TAU_S (yaw comes from the gyro only).
A fit is accepted when REST_CONS_N consecutive fits agree (range, edge, heading spread) and no heading refusal applies.
If nothing is accepted within REFUSE_S seconds of the stop, the status is 'rest pose not measured' and no pose is handed over.

No reference pose and no simulator state is read here: the inputs are gyro, accelerometer, joint encoders and depth only. The fit is
injected by the caller (the carry's own dest fit).
"""
import math
import os
import time

import mujoco as mj
import numpy as np

TAU_S = float(os.environ.get('TRIM_REST_TAU', '5.0'))
FUSION_STRIDE = 10                       # ticks between accelerometer corrections (1 ms clock: 10 ms)
REST_FIT_FROM_S = 1.0                    # first fit this long after the stop (pelvis settling)
REFUSE_S = 4.0                           # no accepted fit this long after the stop: 'rest pose not measured'
REST_CONS_N = 5
REST_CONS_EDGE_M = 0.005
REST_CONS_RANGE_M = 0.020
STANCE_YAW_RAD = math.radians(1.0)
REST_HEAD_LIMIT_RAD = math.radians(5.0)
REST_GYRO_TOL_RAD = math.radians(3.0)
POST_EDGE_Y = -0.150
# Height window of the points that give the gap edge, i.e. the sideways place, in the transit rest fit (rest_feet). 'floor' (also when not set): -0.50 to 0.47 m above the FLOOR, as
# before. 'pelvis': the same two numbers relative to the PELVIS, as unloaded_dock.rack_front meant them; the rest fit puts the base at PLACE_BASE_Z, so the shelf fronts higher than
# 0.47 m were thrown away. Only the points of the edge change; plane, vote and heading (rest_feet.rack_front_k) keep their window. Read once, here: rest_feet does not read settings.
EDGE_WINDOWS = ('floor', 'pelvis')


def edge_window(env):
    """The setting TRIM_REST_EDGE_WINDOW: 'floor' (also when it is not set) or 'pelvis'. Everything else, also an empty text, raises ValueError by name."""
    v = env.get('TRIM_REST_EDGE_WINDOW', EDGE_WINDOWS[0])
    if v not in EDGE_WINDOWS:
        raise ValueError('TRIM_REST_EDGE_WINDOW must be unset, %s (got %r)' % (' or '.join(EDGE_WINDOWS), v))
    return v


EDGE_WINDOW = edge_window(os.environ)
ATTITUDE_SOURCE = 'gyro_integration_from_policy_start_with_accel_roll_pitch_fusion'
STATUS_MEASURED = 'rest pose measured'
STATUS_NOT_MEASURED = 'rest pose not measured'


def _finite(*xs):
    return all(math.isfinite(float(x)) for x in xs)


def quat_yaw_deg(q):
    """Yaw (degrees) of a wxyz quaternion."""
    w, x, y, z = q
    return math.degrees(math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)))


def quat_rot(q):
    """Body-to-world rotation matrix of a wxyz quaternion."""
    w, x, y, z = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


class AttitudeFusion:
    """Gyro integration with a slow accelerometer gravity correction (complementary filter, time constant tau)."""

    def __init__(self, q0, tau=TAU_S, stride=FUSION_STRIDE):
        q = np.asarray(q0, float)
        self.q = q / np.linalg.norm(q)
        self.tau = float(tau)
        self.stride = int(stride)
        self.n = 0

    def update(self, gyro, accel):
        mj.mju_quatIntegrate(self.q, np.asarray(gyro, float), 0.001)
        self.n += 1
        if self.n % self.stride == 0:
            self._correct(np.asarray(accel, float), self.stride * 0.001 / self.tau)
        return self.q

    def _correct(self, accel, k):
        nrm = np.linalg.norm(accel)
        if not np.isfinite(nrm) or nrm < 1e-6:
            return
        a = accel / nrm
        u_pred = quat_rot(self.q).T @ np.array([0., 0., 1.])
        axis = np.cross(a, u_pred)
        s = np.linalg.norm(axis)
        if s < 1e-12:
            return
        ang = math.atan2(s, float(np.dot(a, u_pred))) * k
        dq = np.zeros(4)
        mj.mju_axisAngle2Quat(dq, axis / s, ang)
        out = np.zeros(4)
        mj.mju_mulQuat(out, self.q, dq)
        self.q = out / np.linalg.norm(out)


def rest_refusal(heading_rad, gyro_rad=None):
    """Reason a rest fit is refused on its heading, or None ('heading_limit' or 'gyro_disagree')."""
    if not math.isfinite(heading_rad):
        return None
    if abs(heading_rad) >= REST_HEAD_LIMIT_RAD:
        return 'heading_limit'
    if gyro_rad is not None and math.isfinite(gyro_rad) and abs(heading_rad - gyro_rad) > REST_GYRO_TOL_RAD:
        return 'gyro_disagree'
    return None


class RestConsistency:
    """REST_CONS_N consecutive fits agree in range, edge (pelvis frame) and heading."""

    def __init__(self, n=REST_CONS_N):
        self.n = n
        self.buf = []

    def push(self, rng, edge_pelvis, heading_rad):
        if not _finite(rng, edge_pelvis, heading_rad) or rest_refusal(heading_rad) is not None:
            self.buf = []
            return False
        self.buf = (self.buf + [(rng, edge_pelvis, heading_rad)])[-self.n:]
        return self.ok()

    def ok(self):
        if len(self.buf) < self.n:
            return False
        rs = [b[0] for b in self.buf]
        es = [b[1] for b in self.buf]
        hs = [b[2] for b in self.buf]
        return (max(rs) - min(rs) <= REST_CONS_RANGE_M and max(es) - min(es) <= REST_CONS_EDGE_M
                and max(hs) - min(hs) <= STANCE_YAW_RAD)


class RestPose:
    """Runs the rest fit on the policy's own frames and hands over the first accepted pose.

    fit(depth, joints, q_wxyz, b) -> (range, heading_rad, lateral) or None. The q passed must be the attitude the fit uses. The
    carry's dest fit reads self.imu and seeds the yaw only with TRIM_DEST_FIT_IMU_YAW=1, so the caller must pass q that way and
    require that flag (otherwise the yaw is counted twice).
    step(t, gyro, accel, joints, depth=None): call every control tick (gyro and accel) and with a depth frame at the carry rate.
    """

    def __init__(self, imu_start, t_stop, fit, b_range, tau=TAU_S, attitude_label=None, refuse_s=REFUSE_S):
        self.refuse_s = float(refuse_s)
        self.fusion = AttitudeFusion(imu_start, tau)
        self.t_stop = None if t_stop is None else float(t_stop)
        self.fit = fit
        self.b = None if b_range is None else float(b_range)
        self.cons = RestConsistency()
        self.done = False
        self.rows = []
        self.fit_s = []
        self.record = dict(attitude_source=attitude_label or ATTITUDE_SOURCE, tau_s=float(tau), t_stop=self.t_stop,
                           status=None, accepted=False, first_accept_t=None, gate_reason=None,
                           range=None, lateral=None, yaw=None, t=None)
        self.record['t_stop'] = self.t_stop

    def set_stop(self, t_stop):
        """The stop time becomes known during the walk; the fusion has already run from the carry start."""
        self.t_stop = float(t_stop)
        self.record['t_stop'] = self.t_stop

    def step(self, t, gyro, accel, joints, depth=None):
        self.fusion.update(gyro, accel)
        if self.done:
            return None
        t = float(t)
        if self.t_stop is None:
            return None
        if t - self.t_stop > self.refuse_s + 1e-6:
            self._finish(STATUS_NOT_MEASURED, reason='no accepted fit within %.1f s of the stop' % self.refuse_s)
            return None
        if depth is None or t - self.t_stop < REST_FIT_FROM_S:
            return None
        q = self.fusion.q.copy()
        t0 = time.perf_counter()
        f = self.fit(depth, joints, q, self.b)
        self.fit_s.append(time.perf_counter() - t0)
        row = dict(t=round(t, 3), accepted=False, range=None, lateral=None, yaw=None, gate_reason=None)
        if f is None:
            row['gate_reason'] = 'no_fit'
            self.cons.buf = []
        else:
            rng, head, lat = float(f[0]), float(f[1]), float(f[2])
            yaw = quat_yaw_deg(q) + math.degrees(head)
            row.update(range=rng, lateral=lat, yaw=yaw)
            refusal = rest_refusal(head)
            if refusal is not None:
                row['gate_reason'] = refusal
                self.cons.buf = []
            else:
                edge = POST_EDGE_Y - lat
                ok = self.cons.push(rng, edge, head)
                row['gate_reason'] = 'accepted' if ok else 'consistency_wait'
                row['accepted'] = bool(ok)
                if ok:
                    self.record.update(accepted=True, first_accept_t=row['t'], range=rng, lateral=lat, yaw=yaw, t=row['t'],
                                       gate_reason='accepted')
                    self.rows.append(row)
                    self._finish(STATUS_MEASURED, reason='accepted')
                    return self.record
        self.rows.append(row)
        return None

    def _finish(self, status, reason):
        self.done = True
        self.record['status'] = status
        if status == STATUS_NOT_MEASURED:
            self.record['gate_reason'] = reason
        self.record['rows'] = self.rows
        self.record['fit_ms_mean'] = round(1000 * float(np.mean(self.fit_s)), 3) if self.fit_s else None


# ---- (b) under the hold -------------------------------------------------------------------------------------------------
# Limits from the S0-15 recording (recorded S0-15 hold run), worst 1 s spread over 33.0 to 49.5 s:
# gyro sd 7.9e-5 rad/s and accel sd 6.2e-4 m/s2 per axis; the limits are 3x those. These do NOT hold from take-over (27.6 s)
# are checked on the trailing window only; the limits were set from 33.0 to 49.5 s, and the test accepts a fit at 30.5 s
# (2.86 s after take-over) on those same limits. Not checked for the rest of 27.6 to 33.0 s.
HOLD_GYRO_MEAN_LIM = 0.01        # rad/s, mean gyro norm over the window (a steady rotation is not still)
HOLD_WINDOW_S = 1.0
HOLD_GYRO_SD_LIM = 2.4e-4        # rad/s, per axis, over the trailing HOLD_WINDOW_S
HOLD_ACCEL_SD_LIM = 1.9e-3       # m/s2, per axis
HOLD_FRAMES = 5                  # depth frames averaged (5 consecutive gate-accepted fits)
HOLD_REFUSE_S = 6.0              # no measured pose within this time of the take-over: rest pose not measured (the insertion module must FAIL with the part held; the wiring is not in this commit)
HOLD_SOURCE = ('hold: roll and pitch from the accelerometer mean over the trailing 1 s still window (gyro sd < %.1e rad/s, '
               'accel sd < %.1e m/s2); yaw from the depth fit (seed = policy gyro yaw, TRIM_DEST_FIT_IMU_YAW=1)') % (HOLD_GYRO_SD_LIM, HOLD_ACCEL_SD_LIM)


def require_yaw_flag(flag):
    """One yaw source: the depth fit seeds its yaw from the policy attitude only with TRIM_DEST_FIT_IMU_YAW=1. Refuse otherwise."""
    if not flag:
        raise ValueError('rest pose refused: TRIM_DEST_FIT_IMU_YAW must be 1 (otherwise the yaw is counted twice)')


class RestHold:
    """Rest pose under the hold. Attitude: accelerometer mean over a still window of HOLD_WINDOW_S (gyro and accel spread
    below the limits). Yaw: the depth fit's heading on the policy's gyro yaw seed. HOLD_FRAMES consecutive accepted fits are
    averaged; the uncertainty is the sample sd over those fits (the mean's sd is sd/sqrt(n)).

    fit(depth, joints, q_wxyz, b) -> (range, heading_rad, lateral) or None, as for RestPose.
    step(t, gyro, accel, joints, depth=None, q_policy=None). q_policy: the policy's own attitude (for logging and the yaw seed).
    """

    def __init__(self, t0, fit, b_range=None, flag_yaw=False):
        require_yaw_flag(flag_yaw)
        self.t0 = float(t0)
        self.fit = fit
        self.b = None if b_range is None else float(b_range)
        self.n = int(round(HOLD_WINDOW_S * 1000))
        self.g = []
        self.a = []
        self.cons = RestConsistency(n=HOLD_FRAMES)
        self.yaw_hist = []
        self.done = False
        self.vals = []
        self.rows = []
        self.policy_imu_at_takeover = None
        self.record = dict(attitude_source=HOLD_SOURCE, t_takeover=self.t0, status=None, accepted=False, t=None,
                           range=None, lateral=None, yaw=None, sd_range=None, sd_lateral=None, sd_yaw=None, n=0,
                           roll_deg=None, pitch_deg=None, policy_imu_at_takeover=None)

    def _still(self):
        g = np.asarray(self.g[-self.n:], float); a = np.asarray(self.a[-self.n:], float)
        return (len(g) == self.n and bool(np.all(g.std(0) < HOLD_GYRO_SD_LIM) and np.all(a.std(0) < HOLD_ACCEL_SD_LIM))
                and float(np.linalg.norm(g.mean(0))) < HOLD_GYRO_MEAN_LIM)

    def step(self, t, gyro, accel, joints, depth=None, q_policy=None):
        self.g.append(np.asarray(gyro, float)); self.a.append(np.asarray(accel, float))
        if len(self.g) > self.n:
            self.g = self.g[-self.n:]; self.a = self.a[-self.n:]
        if self.policy_imu_at_takeover is None and q_policy is not None:
            self.policy_imu_at_takeover = [float(x) for x in q_policy]
            self.record['policy_imu_at_takeover'] = self.policy_imu_at_takeover
        if self.done:
            return None
        t = float(t)
        if t - self.t0 > HOLD_REFUSE_S + 1e-6:
            self._finish(STATUS_NOT_MEASURED, 'no measured pose within %.1f s of the take-over' % HOLD_REFUSE_S)
            return None
        if depth is None or q_policy is None:
            return None
        if not self._still():
            # a disturbance breaks the chain: the consistency set must not straddle it (the reviewer's finding 5)
            self.cons.buf = []
            self.yaw_hist = []
            return None
        acc = np.mean(np.asarray(self.a[-self.n:]), axis=0)
        nrm = np.linalg.norm(acc)
        if not np.isfinite(nrm) or nrm < 1e-6:
            return None
        acc = acc / nrm
        roll = math.atan2(acc[1], acc[2]); pitch = math.atan2(-acc[0], math.hypot(acc[1], acc[2]))
        yaw0 = quat_yaw_deg(q_policy)
        q_seed = euler_zyx_to_quat(math.radians(yaw0), pitch, roll)
        f = self.fit(depth, joints, q_seed, self.b)
        row = dict(t=round(t, 3), gate_reason=None, range=None, lateral=None, yaw=None)
        if f is None:
            row['gate_reason'] = 'no_fit'
            self.cons.buf = []
            self.yaw_hist = []
        else:
            rng, head, lat = float(f[0]), float(f[1]), float(f[2])
            yaw = yaw0 + math.degrees(head)
            row.update(range=rng, lateral=lat, yaw=yaw, roll_deg=math.degrees(roll), pitch_deg=math.degrees(pitch))
            if rest_refusal(head) is not None:
                row['gate_reason'] = rest_refusal(head)
                self.cons.buf = []
                self.yaw_hist = []
            else:
                ok = self.cons.push(rng, POST_EDGE_Y - lat, head)
                self.yaw_hist = (self.yaw_hist + [yaw])[-HOLD_FRAMES:]
                row['gate_reason'] = 'accepted' if ok else 'consistency_wait'
                if ok:
                    self.rows.append(row)
                    self._accepted(t, roll, pitch)
                    return self.record
        self.rows.append(row)
        return None

    def _accepted(self, t, roll, pitch):
        buf = self.cons.buf
        r = np.array([b[0] for b in buf]); e = np.array([b[1] for b in buf])
        lat = POST_EDGE_Y - e
        yaws = np.array(self.yaw_hist, float)
        sd = lambda x: float(np.std(x, ddof=1)) if len(x) > 1 else 0.0
        self.record.update(accepted=True, t=round(t, 3), range=float(r.mean()), lateral=float(lat.mean()), yaw=float(yaws.mean()),
                           sd_range=sd(r), sd_lateral=sd(lat), sd_yaw=sd(yaws), n=int(len(buf)), roll_deg=math.degrees(roll),
                           pitch_deg=math.degrees(pitch))
        self._finish(STATUS_MEASURED, 'accepted')

    def _finish(self, status, reason):
        self.done = True
        self.record['status'] = status
        if status == STATUS_NOT_MEASURED:
            self.record['gate_reason'] = reason
        self.record['rows'] = self.rows


def euler_zyx_to_quat(yaw, pitch, roll):
    """wxyz quaternion from ZYX Euler angles (radians)."""
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    return np.array([cr * cp * cy + sr * sp * sy, sr * cp * cy - cr * sp * sy,
                     cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy])
