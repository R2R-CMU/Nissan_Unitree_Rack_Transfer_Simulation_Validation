"""Release as phases of the continuous run (after 'seated'): lowering, load change, opening, withdrawal, standing,
placement check. Development label, no launch.

Inputs are robot signals only: the arm torque residual (measured arm torques minus model gravity, projected on the vertical
at the part centre of mass), the finger estimate (release_phase.finger_torque_estimate), joint angles and the IMU. The
simulator never enters. Failures are named; a failed phase keeps the hand CLOSED. There is no blind opening.

Load change: the two leg tables (part 0.135 kg, part 0 kg) are built in a background thread at take-over. The output is
u = (1 - w) uA + w uB with w ramping 0 -> 1 over RAMP_S. The part-weight factor for the arm (part comp) is (1 - w). The hand
opens only when w == 1.
"""
import threading
import numpy as np

from . import release_phase as RP

LOAD_WINDOW_S = 0.050           # signal mean window (s)
LOAD_HOLD_S = 0.100             # the drop must hold this long (s)
DROP_MIN_N = 0.2                # trigger: 50 ms mean this far below the pre-lowering baseline (N), or 4 x noise if larger
CONFIRM_DROP_N = 0.66           # CONFIRM after the part weight has faded: the drop must exceed this (N), else the hand stays closed
NOISE_K = 4.0                   # threshold = max(DROP_MIN_N, NOISE_K x measured noise sd)
RAMP_S = 0.5                    # blend between the two leg tables (s)
OPEN_TIMEOUT_S = 2.0            # the fingers must reach the open posture within this after the opening starts (s)
WITHDRAW_TIMEOUT_S = 2.0        # extra time allowed for the withdrawal before it fails (s)


class TableBlend:
    """Two leg tables built in a background thread at take-over. ready() is True only for a finished build without error;
    get(timeout) never blocks the control loop past the timeout and raises on a build error (BaseException included)."""

    def __init__(self, build_a, build_b):
        self._build_a, self._build_b = build_a, build_b
        self._a = self._b = None
        self._err = None
        self._thread = None

    def start(self):
        def run():
            try:
                self._a = self._build_a()
                self._b = self._build_b()
                if self._a is None or self._b is None:
                    raise RuntimeError('a table build returned None')
            except BaseException as exc:      # surfaced by get(), never silent (SystemExit included)
                self._err = exc
        self._thread = threading.Thread(target=run, daemon=True)
        self._thread.start()
        return self

    def ready(self):
        return self._thread is not None and not self._thread.is_alive() and self._err is None and self._a is not None

    def get(self, timeout=5.0):
        if self._thread is None:
            raise RuntimeError('table build not started')
        self._thread.join(timeout)
        if self._thread.is_alive():
            raise RuntimeError('table build still running after %.1f s' % timeout)
        if self._err is not None:
            raise RuntimeError('table build failed: %s' % self._err)
        return self._a, self._b


def blend_weight(t, t_trigger):
    """w: 0 before the trigger, a linear ramp to 1 over RAMP_S."""
    if t_trigger is None or t < t_trigger:
        return 0.0
    return float(min(1.0, (t - t_trigger) / RAMP_S))


def blend_u(u_a, u_b, w):
    """u = (1 - w) uA + w uB: the feedforward only; the reference is the same for both tables."""
    u_a, u_b = np.asarray(u_a, float), np.asarray(u_b, float)
    return (1.0 - w) * u_a + w * u_b


def part_factor(w):
    """The part comp (arm torque for the part weight) uses the same factor."""
    return 1.0 - float(w)


class LoadDetector:
    """Shelf contact from the measured signal: the vertical hand force from the applied arm torques minus arm gravity (least
    squares on the vertical Jacobian). Baseline = the mean before the lowering. Trigger: the 50 ms mean is more than the
    threshold below the baseline for 100 ms. The threshold is max(DROP_MIN_N, NOISE_K x noise sd); the noise sd is a required
    measured input, refused when missing.

    Known limit (bench): joint friction of 0.1 Nm per joint could shift the signal by up to 0.29 N; the friction is not in the
    model, so the threshold must be re-checked on the robot."""

    def __init__(self, dt, noise_N):
        if noise_N is None or not np.isfinite(float(noise_N)) or float(noise_N) <= 0.0:
            raise ValueError('LoadDetector needs the measured signal noise sd (N, > 0); no default is assumed')
        self.noise = float(noise_N)
        self.thr = max(DROP_MIN_N, NOISE_K * self.noise)
        self.dt = float(dt)
        self.n_win = max(1, int(round(LOAD_WINDOW_S / dt)))
        self.n_hold = max(1, int(round(LOAD_HOLD_S / dt)))
        self.buf = []
        self.below = 0
        self.baseline = None
        self.last_mean = None

    def set_baseline(self, samples):
        """Baseline = mean of the samples taken before the lowering (at least one window)."""
        x = np.asarray(samples, float)
        if x.size < self.n_win:
            raise ValueError('baseline needs at least %d samples' % self.n_win)
        if not np.all(np.isfinite(x)):
            raise ValueError('baseline samples must be finite')
        self.baseline = float(np.mean(x))

    def drop(self):
        """Current drop below the baseline (N), from the last 50 ms mean."""
        if self.baseline is None or self.last_mean is None:
            return None
        return self.baseline - self.last_mean

    def update(self, signal_N):
        if self.baseline is None:
            raise RuntimeError('LoadDetector: set_baseline first')
        self.buf.append(float(signal_N))
        if len(self.buf) > self.n_win:
            self.buf.pop(0)
        if len(self.buf) < self.n_win:
            return False
        self.last_mean = float(np.mean(self.buf))
        self.below = self.below + 1 if self.drop() > self.thr else 0
        return self.below >= self.n_hold


class ReleasePhases:
    """Phase machine. tick() returns the status dict: phase, hand ('closed' or 'open'), w, part_factor, failure, trigger, arm,
    arm_q (the arm command from the plan, or None without a plan).

    Phases: lowering, load_change, opening, withdrawal, standing, placement, done, failed, stopped_in_opening, raise,
    not_confirmed. Terminal: done, failed, stopped_in_opening, not_confirmed.

    The arm command is taken from the plan inside this module: the opening starts at the first tick of the opening phase and the
    withdrawal starts at the withdrawal entry (fingers open), never on a clock of the caller.
    plan: dict with q_lower (N x 8, the lowering path), q_open (M x 8, opening, from the lowering end to the lift),
    q_out (K x 8, the withdrawal from the lift), dt_plan (s). None: no arm command.

    Confirm failure: the weight is ramped back to 0 over RAMP_S while the arm raises along the reversed lowering path; the state is
    'not_confirmed' (hand closed). retries_left tells the caller whether it may try once more with a new measurement."""

    def __init__(self, t_lowering_end, baseline_samples, dt, withdraw_s, noise_N, placement_check=None, plan=None,
                 retries_left=1):
        self.t_low_end = None if t_lowering_end is None else float(t_lowering_end)   # None: no deadline and no opening gate
        self.det = LoadDetector(dt, noise_N)
        self.det.set_baseline(baseline_samples)
        self.dt = float(dt)
        self.withdraw_s = float(withdraw_s)
        self.placement_check = placement_check
        self.plan = None if plan is None else {k: np.asarray(v, float) for k, v in plan.items() if k != 'dt_plan'}
        self.dt_plan = None if plan is None else float(plan['dt_plan'])
        self.retries_left = int(retries_left)
        self.phase = 'lowering'
        self.t0 = None
        self.t_trigger = None
        self.t_open0 = None
        self.t_w0 = None
        self.t_stand0 = None
        self.t_raise0 = None
        self.raise_why = None
        self.failure = None
        self.hand = 'closed'
        self.arm = 'follow'
        self.w = 0.0
        self.arm_q = None
        self.arm_qd = None
        self._now = None

    def _sample(self, path, s):
        i = int(round(max(0.0, s) / self.dt_plan))
        return path[min(i, len(path) - 1)]

    def _lin_index(self, path, x, sign):
        """Plan row at fractional index x (rows of dt_plan), linearly interpolated; sets self.arm_qd = sign * plan velocity (rad/s).
        Lowering uses sign +1 (time forward), raise sign -1 (the plan is run backwards)."""
        x = min(max(float(x), 0.0), len(path) - 1.0); i = int(np.floor(x))
        if i >= len(path) - 1:
            self.arm_qd = np.zeros_like(path[-1]); return path[-1]
        f = x - i; self.arm_qd = sign * (path[i + 1] - path[i]) / self.dt_plan
        return path[i] * (1.0 - f) + path[i + 1] * f

    def _lin_arm(self, path, s):
        """Plan row linearly interpolated at time s (s); sets self.arm_qd, the plan velocity (rad/s) of the same segment."""
        x = min(max(float(s), 0.0) / self.dt_plan, len(path) - 1.0); i = int(np.floor(x))
        if i >= len(path) - 1:
            self.arm_qd = np.zeros_like(path[-1]); return path[-1]
        f = x - i; self.arm_qd = (path[i + 1] - path[i]) / self.dt_plan
        return path[i] * (1.0 - f) + path[i + 1] * f

    def _arm_for_phase(self, t):
        if self.plan is None:
            return None
        ph = self.phase
        if ph == 'lowering':
            return self._lin_index(self.plan['q_lower'], max(0.0, t - self.t0) / self.dt_plan, 1.0)      # v13: interpolated at the control tick
        if ph == 'load_change':
            return self._lin_index(self.plan['q_lower'], min(max(0.0, t - self.t0) / self.dt_plan, len(self.plan['q_lower']) - 1.0), 1.0)   # v13: keep the plan (no jump to the last row)
        if ph == 'raise':
            n = len(self.plan['q_lower']) - 1
            x_raw = n - max(0.0, t - self.t_raise0) / self.dt_plan                # v13: interpolated, reversed in time
            q_ = self._lin_index(self.plan['q_lower'], x_raw, -1.0)
            if x_raw <= 0.0: self.arm_qd = np.zeros_like(q_)                      # the plan is used up: hold, no velocity
            return q_
        if ph == 'opening':
            return self._lin_arm(self.plan['q_open'], t - self.t_open0)     # interpolated at the control tick (no 10 ms staircase)
        if ph == 'withdrawal':
            return self._lin_arm(self.plan['q_out'], t - self.t_w0)
        if ph in ('standing', 'placement', 'done'):
            return self.plan['q_out'][-1]
        return self.arm_q                       # failure states: hold the last command

    def _fail(self, why):
        """Named failure. Before the opening the hand closes (it is not holding anything yet). From the start of the opening on,
        the hand NEVER closes (a closure would grab or push the part): it stays open and the arm and body hold. A failure during
        the opening itself is 'stopped_in_opening'; no automatic retreat."""
        if self.phase in ('lowering', 'load_change'):
            self.phase, self.hand = 'failed', 'closed'
        elif self.phase == 'opening':
            self.phase = 'stopped_in_opening'                  # hand stays open
        else:
            self.phase = 'failed'                              # hand stays open
        self.failure, self.arm = why, 'hold'
        return self._status(self.w)

    def _status(self, w):
        self.w = float(w)                         # the last weight is kept: a failure never steps u back
        self.arm_qd = None                        # plan velocity: set by the interpolated lowering, raise, opening and withdrawal rows
        if self.phase in ('lowering', 'load_change', 'opening', 'withdrawal', 'standing', 'placement', 'done', 'raise'):      # load_change follows the lowering plan (no jump)
            self.arm_q = self._arm_for_phase(self._now) if self._now is not None else None
        out = dict(phase=self.phase, hand=self.hand, w=self.w, part_factor=part_factor(self.w), failure=self.failure,
                   trigger=self.t_trigger, arm=self.arm, arm_q=self.arm_q, arm_qd=self.arm_qd)
        if self.phase == 'not_confirmed':
            out['retry_allowed'] = self.retries_left > 0
        return out

    def _low_end(self):
        """Failure deadline for the load change: the given lowering end, else t0 plus the plan length (a load change is never waited for forever)."""
        if self.t_low_end is not None: return self.t_low_end
        if self.plan is not None and self.t0 is not None: return self.t0 + (len(self.plan['q_lower']) - 1) * self.dt_plan
        return None

    def tick(self, t, residual_N, fingers_open=False, withdraw_ok=None):   # residual_N: the measured shelf signal (N)
        """withdraw_ok is required in the withdrawal phase (True when the arm follows the path, False otherwise)."""
        t = float(t)
        if not np.isfinite(t):
            if self.phase in ('done', 'failed', 'stopped_in_opening', 'not_confirmed'):
                return self._status(self.w)
            return self._fail('signal: time not finite; hand stays closed, arm holds')   # A4: never move on a bad clock
        self._now = t
        if self.t0 is None:
            self.t0 = t
        if self.phase in ('done', 'failed', 'stopped_in_opening', 'not_confirmed'):
            return self._status(self.w)
        if self.phase == 'raise':
            w = max(0.0, 1.0 - (t - self.t_raise0) / RAMP_S)
            if t - self.t_raise0 >= max(RAMP_S, (len(self.plan['q_lower']) - 1) * self.dt_plan if self.plan is not None else RAMP_S):
                self.phase, self.hand, self.arm = 'not_confirmed', 'closed', 'hold'
                self.failure = self.raise_why
                return self._status(0.0)
            return self._status(w)
        if self.phase in ('lowering', 'load_change') and not np.isfinite(residual_N):
            return self._fail('signal: residual not finite at %.3f s; hand stays closed' % t)
        if self.phase == 'lowering':
            t_end = self._low_end()
            if t_end is not None and t > t_end and self.t_trigger is None:    # the deadline first
                return self._fail('lowering: no load change by the end of the lowering path (%.3f s)' % t_end)
            if self.det.update(residual_N):
                self.t_trigger = t
                self.phase = 'load_change'
        elif self.phase == 'load_change' and t > self.t_trigger:   # the trigger tick already updated the detector
            self.det.update(residual_N)                       # keep the drop current through the fade (confirm uses it)
        if self.phase == 'load_change':
            w = blend_weight(t, self.t_trigger)
            if w >= 1.0 and self.t_low_end is not None and t < self.t_low_end:
                return self._status(w)                        # the opening waits for the end of the lowering path
            if w >= 1.0:
                # CONFIRM after the part weight has faded: the drop must exceed CONFIRM_DROP_N, else raise and not_confirmed
                drop = self.det.drop()
                if drop is None or not (np.isfinite(drop) and drop > CONFIRM_DROP_N):
                    self.raise_why = ('confirm: drop %s N not above %.2f N' % ('n/a' if drop is None else '%.3f' % drop,
                                                                              CONFIRM_DROP_N))
                    self.phase, self.t_raise0, self.arm = 'raise', t, 'raise'
                    self.failure = None
                    return self._status(1.0)
                self.phase, self.t_open0 = 'opening', t
            return self._status(w)
        if self.phase == 'opening':
            self.hand = 'open'
            if fingers_open:
                self.phase, self.t_w0 = 'withdrawal', t
            elif t - self.t_open0 > OPEN_TIMEOUT_S:
                return self._fail('opening: fingers did not reach the open posture within %.1f s; hand closed' % OPEN_TIMEOUT_S)
            return self._status(1.0)
        if self.phase == 'withdrawal':
            self.hand = 'open'
            if withdraw_ok is None:
                raise ValueError('withdrawal phase needs withdraw_ok (True or False)')
            if t - self.t_w0 >= self.withdraw_s:
                if withdraw_ok:
                    self.phase, self.t_stand0 = 'standing', t
                elif t - self.t_w0 > self.withdraw_s + WITHDRAW_TIMEOUT_S:
                    return self._fail('withdrawal: arm did not follow the withdrawal path')
            return self._status(1.0)
        if self.phase == 'standing':
            self.hand = 'open'
            if t - self.t_stand0 >= RP.STAND_S:
                self.phase = 'placement'
            return self._status(1.0)
        if self.phase == 'placement':
            if self.placement_check is None:
                return self._fail('placement: no check configured')
            try:
                ok, why = self.placement_check()[:2]
            except Exception as exc:            # a check error is a named failure, never an escape with the hand open
                return self._fail('placement: check raised %s' % exc)
            if ok is None:
                return self._fail('placement: not decided (%s)' % why)
            if ok:
                self.phase = 'done'
                return self._status(1.0)
            return self._fail('placement: not placed (%s)' % why)
        return self._status(self.w)
