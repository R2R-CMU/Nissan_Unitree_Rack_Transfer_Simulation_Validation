"""S0 release phase for the CAND-T joined table (--release). Simulation only.

After the last table row the bench (1) settles, (2) opens the right hand, (3) withdraws the hand along the reversed route
and (4) stands for END_STAND_S. This module holds the pure parts: constants, the quiet detector and its threshold, the
timeline arithmetic and the finger fraction helper. s0_run drives the bench with them. Nothing here reads truth.

Quiet condition: the pelvis angular rate and the leg joint speed are both below their thresholds for QUIET_HOLD_S. The
online detector reads the policy-side IMU attitude (legs.imu) and the leg encoders. The offline threshold is taken from a
recording, which holds the simulator's pelvis quaternion instead of the IMU attitude; that difference is in the registration.
"""
import numpy as np

SETTLE_STEP_S = 0.01            # settle is run in 10 ms chunks; the detector samples each chunk end (on the 5 ms tick grid)
QUIET_HOLD_S = 0.3              # the quiet condition must hold this long
SETTLE_MAX_S = 1.5              # then the run goes on anyway (case 'timeout')
QUIET_PCT = 99.0                # percentile of the recording for the threshold
QUIET_FACTOR = 2.0              # threshold = factor * percentile
OPEN_S = 0.5                    # finger opening profile length
OPEN_FRAC = 0.85                # opening = 0.85 of the way from the closure to the library open posture
OPEN_ROWS = 51                  # rows of the opening profile (10 ms)
JOINT_MARGIN_RAD = 0.03         # joint margin for the finger targets and the withdraw path
WITHDRAW_X_M = -0.10            # hand: forward-most hand geometry at x <= this (rack front plane is x = 0)
WITHDRAW_VMAX = 0.5             # rad/s per joint
WITHDRAW_AMAX = 2.0             # rad/s^2 per joint
END_STAND_S = 2.0               # stand after the withdrawal (end of the run)
LEG_COLS = slice(10, 22)        # recording columns of the 12 leg joints (sensed 0..11); recorder layout, see balance_s0.Recorder
QUAT_COLS = slice(5, 9)         # recording columns of the pelvis quaternion (wxyz)
RECORD_T_COL = 0


# S0-13 options (default off; the default path is unchanged). Per-finger opening: fractions of the closure-to-open travel
# per finger, the setting of the Dec 19-20 series (thumb 1.0, middle 0.5, index 1.0; NOTES, per-finger release).
FINGER_OPEN_PER_FINGER = {'thumb': 1.0, 'middle': 0.5, 'index': 1.0}
# Rest lean of the part (settle study, D01 stick median: final pose against release pose): unit rotation axis in the
# planner world frame and the angle (15.6 deg). Used by the pre-opening tilt about the lower edge.
REST_LEAN_AXIS = np.array([0.9980595336, 0.0622543890, 0.0012483730])
REST_LEAN_DEG = 15.613


def per_finger_targets(names, close, opened):
    """Opening targets with the per-finger fractions (thumb 1.0, middle 0.5, index 1.0) of the closure-to-open travel."""
    frac = []
    for n_ in names:
        key = [k for k in FINGER_OPEN_PER_FINGER if k in n_]
        if len(key) != 1:
            raise ValueError('finger %s is not thumb, middle or index' % n_)
        frac.append(FINGER_OPEN_PER_FINGER[key[0]])
    frac = np.asarray(frac, float)
    return np.asarray(close, float) + frac * (np.asarray(opened, float) - np.asarray(close, float))


def smooth_rows(a, b, n):
    """n rows from a to b (smoothstep), excluding a and including b. a, b: 1-D arrays of equal length."""
    a, b = np.asarray(a, float), np.asarray(b, float)
    u = smoothstep(np.arange(1, n + 1) / float(n))
    return a[None, :] + (b - a)[None, :] * u[:, None]


def smoothstep(u):
    u = np.clip(np.asarray(u, float), 0.0, 1.0)
    return u * u * (3.0 - 2.0 * u)


def quat_angle(qa, qb):
    """Angle (rad) between two unit quaternions (wxyz)."""
    qa = np.asarray(qa, float) / np.linalg.norm(qa)
    qb = np.asarray(qb, float) / np.linalg.norm(qb)
    return float(2.0 * np.arccos(np.clip(abs(float(np.dot(qa, qb))), 0.0, 1.0)))


def rate_pair(quat_prev, quat_now, leg_prev, leg_now, dt):
    """The two quiet signals over one sample step: pelvis angular rate (rad/s) and the largest leg joint speed (rad/s).
    Shared by the offline threshold (recording) and the online detector, so both use the same window and step."""
    if dt <= 0:
        raise ValueError('sample step must be positive')
    return quat_angle(quat_prev, quat_now) / dt, float(np.max(np.abs(np.asarray(leg_now, float) - np.asarray(leg_prev, float)))) / dt


def quiet_threshold_from_rows(rows, t_lo, t_hi, step_s=SETTLE_STEP_S, rec_dt=0.001):
    """Threshold of each quiet signal: QUIET_FACTOR times the QUIET_PCT percentile of the rates over [t_lo, t_hi], sampled on
    the detector grid (every step_s) from the recording rows (1 ms). Returns a dict with both thresholds and the sample count."""
    rows = np.asarray(rows, float)
    t = rows[:, RECORD_T_COL]
    stride = int(round(step_s / rec_dt))
    idx = np.where((t >= t_lo - 1e-9) & (t <= t_hi + 1e-9))[0][::stride]
    if len(idx) < 3:
        raise ValueError('window [%g, %g] s has too few samples' % (t_lo, t_hi))
    rp, rl = [], []
    for a, b in zip(idx[:-1], idx[1:]):
        dt = float(t[b] - t[a])
        p, l = rate_pair(rows[a, QUAT_COLS], rows[b, QUAT_COLS], rows[a, LEG_COLS], rows[b, LEG_COLS], dt)
        rp.append(p)
        rl.append(l)
    rp, rl = np.asarray(rp), np.asarray(rl)
    return dict(pelvis_rate_p99=float(np.percentile(rp, QUIET_PCT)), leg_speed_p99=float(np.percentile(rl, QUIET_PCT)),
                thr_pelvis_rad_s=QUIET_FACTOR * float(np.percentile(rp, QUIET_PCT)),
                thr_leg_rad_s=QUIET_FACTOR * float(np.percentile(rl, QUIET_PCT)), samples=int(len(rp) + 1), window_s=[float(t_lo), float(t_hi)],
                step_s=float(step_s))


class QuietDetector:
    """Online settle detector. update(t, quat, leg_q) is called at each settle sample. Returns 'moving', 'quiet' (the quiet
    condition held for QUIET_HOLD_S) or 'timeout' (SETTLE_MAX_S elapsed without it; the run goes on anyway)."""

    def __init__(self, thr_pelvis, thr_leg, hold_s=QUIET_HOLD_S, max_s=SETTLE_MAX_S):
        self.thr_p, self.thr_l = float(thr_pelvis), float(thr_leg)
        self.hold_s, self.max_s = float(hold_s), float(max_s)
        self.prev = None
        self.t0 = None
        self.since = None
        self.case = None
        self.last = None

    def update(self, t, quat, leg_q):
        if self.case is not None:
            raise RuntimeError('detector already finished: %s' % self.case)
        t = float(t)
        if self.prev is None:
            self.t0 = t
            self.prev = (t, np.asarray(quat, float).copy(), np.asarray(leg_q, float).copy())
            return 'moving'
        tp, qp, lp = self.prev
        p, l = rate_pair(qp, quat, lp, leg_q, t - tp)
        self.prev = (t, np.asarray(quat, float).copy(), np.asarray(leg_q, float).copy())
        self.last = dict(t=round(t, 4), pelvis_rate=round(p, 5), leg_speed=round(l, 5))
        if p < self.thr_p and l < self.thr_l:
            if self.since is None:
                self.since = t
            if t - self.since >= self.hold_s - 1e-9:
                self.case = 'quiet'
                return 'quiet'
        else:
            self.since = None
        if t - self.t0 >= self.max_s - 1e-9:
            self.case = 'timeout'
            return 'timeout'
        return 'moving'


def finger_release_fractions(u, thumb_mask, release_order):
    """Opening fraction of each finger at release time u in [0, 1]. release_order None: all together (u); 'thumb_first': the
    thumb over the first half and the other fingers over the second half (the old insert_plan rule); 'thumb' and 'fingers'
    (the S0 release orders) use the same two halves, the thumb first or the other fingers first. 'all' is None."""
    u = float(u)
    thumb_mask = np.asarray(thumb_mask, bool)
    early = np.full(len(thumb_mask), min(1.0, u / 0.5))
    late = np.full(len(thumb_mask), max(0.0, (u - 0.5) / 0.5))
    if release_order in (None, 'all'):
        return np.full(len(thumb_mask), u)
    if release_order in ('thumb_first', 'thumb'):
        return np.where(thumb_mask, early, late)
    if release_order == 'fingers':
        return np.where(thumb_mask, late, early)
    raise ValueError('release_order must be None, thumb_first, thumb or fingers')


def timeline(stand_s, table_s, settle_s, open_s=OPEN_S, withdraw_s=0.0, end_s=END_STAND_S):
    """Phase start and end times (s) of the executed run, from the stand and table lengths and the settle and withdraw
    durations. Nothing here is a literal run length: every length is passed in."""
    phases = [('stand', stand_s), ('table', table_s), ('settle', settle_s), ('open', open_s), ('withdraw', withdraw_s), ('stand end', end_s)]
    out, t = [], 0.0
    for name, dur in phases:
        out.append(dict(phase=name, start_s=round(t, 4), end_s=round(t + dur, 4), length_s=round(dur, 4)))
        t += dur
    out.append(dict(phase='run end', start_s=round(t, 4), end_s=round(t, 4), length_s=0.0))
    return out
