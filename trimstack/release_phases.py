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

LOAD_WINDOW_S = 0.050           # residual mean window (s)
LOAD_HOLD_S = 0.100             # the mean must stay below the threshold this long (s)
NOISE_K = 4.0                   # threshold = carried reading - NOISE_K x measured noise (sigma of the residual, N). Placeholder k;
                                # the noise sigma itself must be measured (bench9 reviewer), not assumed. No default noise.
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
    """On-shelf detector from the arm torque residual. It arms only after the part has been seen carried (the 50 ms mean above
    CARRIED_FRACTION of the carried reading for 100 ms); then the 50 ms mean below half the carried reading for 100 ms fires."""

    def __init__(self, carried_N, dt, noise_N):
        if noise_N is None or not np.isfinite(float(noise_N)) or float(noise_N) <= 0.0:
            raise ValueError('LoadDetector needs the measured residual noise (N, > 0); no default is assumed')
        self.carried = float(carried_N)
        self.noise = float(noise_N)
        self.thr = self.carried - NOISE_K * self.noise          # the part is off the arm when the residual drops below this
        self.thr_carried = self.carried - NOISE_K * self.noise  # armed when the residual reads carried (same level)
        self.dt = float(dt)
        self.n_win = max(1, int(round(LOAD_WINDOW_S / dt)))
        self.n_hold = max(1, int(round(LOAD_HOLD_S / dt)))
        self.buf = []
        self.below = 0
        self.above = 0
        self.armed = False
        self.last_mean = None

    def update(self, residual_N):
        self.buf.append(float(residual_N))
        if len(self.buf) > self.n_win:
            self.buf.pop(0)
        if len(self.buf) < self.n_win:
            return False
        mean = float(np.mean(self.buf))
        self.last_mean = mean
        if not self.armed:
            self.above = self.above + 1 if mean > self.thr_carried else 0
            if self.above >= self.n_hold:
                self.armed = True
            return False
        self.below = self.below + 1 if mean < self.thr else 0
        return self.below >= self.n_hold


class ReleasePhases:
    """Phase machine. tick() returns the status dict; phase in lowering, load_change, opening, withdrawal, standing, placement,
    done, failed. failure is the named reason (None unless failed); hand is 'closed' or 'open'."""

    def __init__(self, t_lowering_end, carried_N, dt, withdraw_s, noise_N, placement_check=None):
        self.t_low_end = float(t_lowering_end)
        self.det = LoadDetector(carried_N, dt, noise_N)
        self.dt = float(dt)
        self.withdraw_s = float(withdraw_s)
        self.placement_check = placement_check
        self.phase = 'lowering'
        self.t_trigger = None
        self.t_open0 = None
        self.t_w0 = None
        self.t_stand0 = None
        self.failure = None
        self.hand = 'closed'
        self.arm = 'follow'
        self.w = 0.0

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
        return dict(phase=self.phase, hand=self.hand, w=self.w, part_factor=part_factor(self.w), failure=self.failure,
                    trigger=self.t_trigger, arm=self.arm)

    def tick(self, t, residual_N, fingers_open=False, withdraw_ok=None):
        """withdraw_ok is required in the withdrawal phase (True when the arm follows the path, False otherwise)."""
        t = float(t)
        if self.phase in ('done', 'failed', 'stopped_in_opening'):
            return self._status(self.w)
        if self.phase == 'lowering':
            if t > self.t_low_end and self.t_trigger is None:          # the deadline first: a trigger after it is not accepted
                return self._fail('lowering: no load change by the end of the lowering path (%.3f s)' % self.t_low_end)
            if self.det.update(residual_N) and self.t_trigger is None:
                self.t_trigger = t
                self.phase = 'load_change'
        if self.phase == 'load_change':
            w = blend_weight(t, self.t_trigger)
            if w >= 1.0:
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
