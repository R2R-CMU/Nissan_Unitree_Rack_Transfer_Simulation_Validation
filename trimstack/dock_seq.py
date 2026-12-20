"""Sequenced dock law (TRIM_DOCK_SEQ, experiment, default off). Pure logic on sensor-side estimates only.

Measured SONIC response (validation/insert_tail_study/loco_step_curve_20261220.json, yaw_step_curve_20261220.json):
forward realises only at commands >= 0.20 m/s, lateral only at >= 0.25 (about 0.16 realised), turn has no deadband
(about 0.55 realised). Every translational command here is either 0 or above threshold. Heading is set by turning in
place. Lateral corrections are turn, straight walk, turn back. No continuous heading steer during the walk.

Inputs per tick: est = None (no fresh rack estimate) or dict(ex, ey, yaw): ex = range + goal_x (m, positive = pelvis
short of the goal), ey = goal_y - y (m), yaw = base heading (rad). gyro = |angular rate| (rad/s).
Output: body twist (vx, vy, wz). Events are recorded per state change with the reason.
"""
import math

VX = .25            # walk speed command (m/s), realises about 0.26
WZ_MIN, WZ_MAX = .10, .30
TURN_KP = 1.2       # P gain on the yaw error (rad/s per rad), clamped to [WZ_MIN, WZ_MAX] in magnitude
YAW_TOL = math.radians(1.5)
GYRO_TOL = .10      # rad/s (matches the settle tolerance of the destination stance check)
GYRO_GATE = False   # the hold no longer gates on the 3-axis gyro norm: gait sway keeps it above GYRO_TOL (see test_dock_seq)
ABORT_YAW = math.radians(8.)   # walk abort: filtered heading beyond this stops the walk and re-turns
GAIT_S = .67        # yaw filter window: one gait cycle at about 1.5 Hz (assumed; to be measured at wz = 0)
HOLD_S = .5         # heading within tolerance and gyro quiet for this long before a walk
SETTLE_S = .8       # zero command before each tag check
BRAKE_LEAD_M = .05  # brake this far before the goal (measured coast about 0.03-0.05 m at 0.26 m/s)
STEER_YAW = math.radians(3.)
STEER_MAX = .05     # wz cap for the optional walk-time correction, applied only when |yaw| > 3 deg
BACK_M = .08        # fixed walk-back distance per attempt (m)
WALK_MARGIN_M = .10  # walk time cap: distance at entry plus this margin, at VX
PULSE_MAX = 2       # short forward pulses per attempt for a residual between the acceptance bound and BRAKE_LEAD_M
EX_TARGET = -.015   # pulse aim point (m): centre of the range acceptance band
LAT_TRIG_M = .035   # acceptance and lateral trigger (m)
EX_OK = (-.060, .030)
YAW_OK = (math.radians(-5.), math.radians(3.))
MAX_CYCLES = 3
MAX_TIME_S = 60.


def wz_turn(err):
    """P law on the yaw error: rotate to reduce err, magnitude clamped to [WZ_MIN, WZ_MAX]. No deadband above YAW_TOL."""
    mag = min(WZ_MAX, max(WZ_MIN, TURN_KP * abs(err)))
    return -math.copysign(mag, err)


def turn_cmd(err):
    """Turn command toward zero error: zero inside YAW_TOL (the hold timer decides), P law outside."""
    return 0. if abs(err) <= YAW_TOL else wz_turn(err)


def accepted(est):
    return (est is not None and abs(est['ey']) <= LAT_TRIG_M and EX_OK[0] <= est['ex'] <= EX_OK[1]
            and YAW_OK[0] <= est['yaw'] <= YAW_OK[1])


class DockSequencer:
    def __init__(self, max_cycles=MAX_CYCLES):
        self.max_cycles = max_cycles
        self.cycle = 1               # the first attempt is cycle 1; each new attempt increments it
        self.state = 'turn'
        self.t0 = None
        self.t_state = 0.
        self.hold_t = None
        self.lat_target = None
        self.done = None             # 'ok' or 'fail' when finished
        self.reason = ''
        self.pulses = 0
        self.pulse_end = 0.
        self.back_dist = 0.
        self.yaw_buf = []            # (t, yaw) over the last GAIT_S, for the filtered heading
        self.span_ok = False
        self.backs = 0              # walk-backs in this attempt (one allowed; a second overshoot starts a new attempt)
        self.walk_end = None         # time cap for walk and lat_walk (distance at entry + WALK_MARGIN_M)
        self.events = []

    def _log(self, t, state, why):
        self.events.append(dict(t=round(float(t), 3), cycle=self.cycle, state=state, reason=why))

    def _go(self, t, state, why):
        self.state, self.t_state, self.hold_t = state, t, None
        self._log(t, state, why)

    def _finish(self, t, ok, why):
        self.done, self.reason = ('ok' if ok else 'fail'), why
        self._log(t, self.done, why)

    def _next_attempt(self, t, why):
        if self.cycle >= self.max_cycles:
            self._finish(t, False, 'cycles exhausted: ' + why)
            return
        self.cycle += 1
        self.pulses = 0
        self.backs = 0
        self._go(t, 'turn', why)

    def _hold_heading(self, t, err, gyro, target_err_fn=None):
        """True once |err| <= YAW_TOL and gyro quiet for HOLD_S. Keeps the timer across ticks."""
        if self.span_ok and abs(err) <= YAW_TOL and (not GYRO_GATE or gyro <= GYRO_TOL):
            if self.hold_t is None:
                self.hold_t = t
            return t - self.hold_t >= HOLD_S
        self.hold_t = None
        return False

    def step(self, t, est, gyro):
        if self.t0 is None:
            self.t0 = t
        if self.done is not None:
            return (0., 0., 0.)
        if t - self.t0 > MAX_TIME_S:
            self._finish(t, False, 'time limit')
            return (0., 0., 0.)
        if est is None:
            self.yaw_buf = []
            self.hold_t = None                       # no fresh tag estimate: hold still, and the heading hold restarts
            return (0., 0., 0.)
        s = self.state
        yaw_raw = est['yaw']
        self.yaw_buf = [(tt, y) for tt, y in self.yaw_buf if t - tt < GAIT_S] + [(t, yaw_raw)]
        est = dict(est, yaw=sum(y for _, y in self.yaw_buf) / len(self.yaw_buf))   # one-gait-cycle mean: sway averages out
        self.span_ok = t - self.yaw_buf[0][0] >= GAIT_S * .9     # a full gait cycle of heading before any hold

        if s == 'turn':
            if self._hold_heading(t, est['yaw'], gyro):
                self._go(t, 'walk', 'heading ok')
                self.walk_end = t + (max(est['ex'], 0.) + WALK_MARGIN_M) / VX
                return (VX, 0., 0.)
            return (0., 0., turn_cmd(est['yaw']))

        if s == 'walk':
            if est['ex'] <= BRAKE_LEAD_M:
                self._go(t, 'settle', 'brake at ex %.0f mm' % (1e3 * est['ex']))
                return (0., 0., 0.)
            if abs(est['yaw']) > ABORT_YAW:
                # heading has run away on the walk: stop and settle; settle's check decides (a lateral turn still aims at absolute headings)
                self._go(t, 'settle', 'yaw abort %.1f deg' % math.degrees(est['yaw']))
                return (0., 0., 0.)
            wz = 0.
            if abs(est['yaw']) > STEER_YAW:
                wz = max(-STEER_MAX, min(STEER_MAX, -1.2 * est['yaw']))
            if self.walk_end is not None and t > self.walk_end:
                self._go(t, 'settle', 'walk time cap reached')
                return (0., 0., 0.)
            return (VX, 0., wz)

        if s == 'settle':
            if t - self.t_state < SETTLE_S:
                return (0., 0., 0.)
            if accepted(est):
                self._finish(t, True, 'accepted')
                return (0., 0., 0.)
            if est['ex'] < EX_OK[0]:
                if self.backs >= 1:
                    self._next_attempt(t, 'overshoot again: ex %.0f mm' % (1e3 * est['ex']))
                    return (0., 0., 0.)
                self.backs += 1
                self.back_dist = min(.25, max(BACK_M, EX_TARGET - est['ex']))   # walk back to the aim point, not a fixed 80 mm
                self._go(t, 'back', 'overshoot ex %.0f mm: back %.0f mm' % (1e3 * est['ex'], 1e3 * self.back_dist))
                return (-VX, 0., 0.)
            if EX_OK[1] < est['ex'] <= BRAKE_LEAD_M + .05 and abs(est['ey']) <= LAT_TRIG_M and self.pulses < PULSE_MAX \
                    and YAW_OK[0] <= est['yaw'] <= YAW_OK[1]:
                # short of the band by less than a coast: one timed forward pulse, then settle and check again
                self.pulses += 1
                self.pulse_end = t + max(.05, (est['ex'] - EX_TARGET) / VX)
                self._go(t, 'pulse', 'range %.0f mm: pulse %d' % (1e3 * est['ex'], self.pulses))
                return (VX, 0., 0.)
            if abs(est['ey']) > LAT_TRIG_M:
                if self.cycle >= self.max_cycles:
                    self._finish(t, False, 'cycles exhausted: lateral %.0f mm' % (1e3 * est['ey']))
                    return (0., 0., 0.)
                self.cycle += 1
                self.lat_target = math.copysign(math.pi / 2, est['ey'])   # turn to face the goal line side
                self._go(t, 'lat_turn', 'lateral %.0f mm' % (1e3 * est['ey']))
                return (0., 0., 0.)
            why = ('yaw %.1f deg' % math.degrees(est['yaw'])) if not (YAW_OK[0] <= est['yaw'] <= YAW_OK[1]) \
                else ('range %.0f mm' % (1e3 * est['ex']))
            self._next_attempt(t, why)
            return (0., 0., 0.)

        if s == 'pulse':
            if t < self.pulse_end:
                return (VX, 0., 0.)
            self._go(t, 'settle', 'pulse done')
            return (0., 0., 0.)

        if s == 'back':
            if t - self.t_state < self.back_dist / VX:
                return (-VX, 0., 0.)
            self._go(t, 'settle', 'walked back: check the pose')   # the check decides; only a failed check uses a cycle
            return (0., 0., 0.)

        if s == 'lat_turn':
            if self._hold_heading(t, est['yaw'] - self.lat_target, gyro):
                self._go(t, 'lat_walk', 'turned; walk %.0f mm' % (1e3 * abs(est['ey'])))
                self.walk_end = t + (abs(est['ey']) + WALK_MARGIN_M) / VX
                return (VX, 0., 0.)
            return (0., 0., turn_cmd(est['yaw'] - self.lat_target))

        if s == 'lat_walk':
            overshoot = est['ey'] * math.copysign(1., self.lat_target) < 0.
            if abs(est['ey']) <= LAT_TRIG_M or overshoot or (self.walk_end is not None and t > self.walk_end):
                self._go(t, 'lat_back', 'lateral residual %.0f mm' % (1e3 * est['ey']))
                return (0., 0., 0.)
            return (VX, 0., 0.)

        if s == 'lat_back':
            if self._hold_heading(t, est['yaw'], gyro):
                self.lat_target = None
                self._go(t, 'settle', 'squared up')
                return (0., 0., 0.)
            return (0., 0., turn_cmd(est['yaw']))

        return (0., 0., 0.)
