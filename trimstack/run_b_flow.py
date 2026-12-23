"""Run B sequence (DEVELOPMENT, flag TRIM_RUN_B, default off). Pure decisions on simulated ticks; no wall clock, no truth.

Order: feet gate -> take-over -> rest record (head camera, accepted) -> nominal stage 1 and stage 2 paths during the standstill
(plan_nominal, PLAN_TICKS) -> stage 1 -> image at the waiting point -> fast correction (correct, CORRECT_TICKS) -> entry to the
0.20 m stop -> image at the stop -> correction -> rest.

Injected stage 2 interface: plan_nominal(state, W0) -> dict with 'planning_ticks' (top level or in 'info'), and
correct(path, W_measured, t_image) -> dict with 'planning_ticks'. A missing tick count is a refusal, never a pass.

Drift rule (coordinator): the stage 2 planner returns the time from the image to the front at x = 0 and to the 0.20 m stop,
and the free margin per side (y+, y-, z-) at both points. The rate comes from two own wrist estimates at least 1 s apart with the
arm still. Refuse if rate * time + MEAS_ERR_MM exceeds the margin of the side that moves; a hard cap of RATE_CAP_MM_S refuses
regardless (grip failing).
"""
import math
import os

FLAG = os.environ.get('TRIM_RUN_B') == '1'          # default off: the flow is not used unless set
TICK_HZ = 1000
REST_WAIT_TICKS = 4000                              # rest record must be measured within 4 s of the stop
PLAN_TICKS = 8000                                   # nominal planning budget, 8 s simulated
CORRECT_TICKS = 1000                                # fast correction, goal below 1 s
MEAS_ERR_MM = 2.0                                   # measurement error of the drift estimate (constant, named)
RATE_CAP_MM_S = 3.0                                 # hard cap: above this the grip is treated as failing
RATE_MIN_DT_S = 1.0                                 # the two own estimates for the rate are at least 1 s apart
RETRY_MAX = 1
SIDES = ('y+', 'y-', 'z-')


def ticks_of(d):
    """Tick count of a planner result: top level or in 'info'. None when absent (then the step is refused)."""
    if not isinstance(d, dict):
        return None
    if 'planning_ticks' in d:
        return d['planning_ticks']
    return (d.get('info') or {}).get('planning_ticks')


def drift_rate(x1_mm, t1, x2_mm, t2):
    """Rate (mm/s) from two own estimates at least RATE_MIN_DT_S apart; None when they are too close or not finite."""
    dt = float(t2) - float(t1)
    if not (math.isfinite(dt) and round(dt * TICK_HZ) >= round(RATE_MIN_DT_S * TICK_HZ)):   # compared in ticks
        return None
    r = (float(x2_mm) - float(x1_mm)) / dt
    return r if math.isfinite(r) else None


def drift_ok(rate_mm_s, time_s, margin_mm, side):
    """True when the drift over time_s stays inside the free margin of this side, after the measurement error.
    Only the margin of the side that moves is used (side in SIDES). Any missing or non-finite input refuses."""
    if side not in SIDES:
        return False, 'unknown side %r' % (side,)
    if rate_mm_s is None or time_s is None or margin_mm is None:
        return False, 'drift input missing'
    r, tt, m = abs(float(rate_mm_s)), float(time_s), float(margin_mm)
    if not all(math.isfinite(v) for v in (r, tt, m)) or tt < 0 or m < 0:
        return False, 'drift input not finite or negative'
    if r > RATE_CAP_MM_S:
        return False, 'drift rate %.2f mm/s above the cap %.1f mm/s (grip failing)' % (r, RATE_CAP_MM_S)
    need = r * tt + MEAS_ERR_MM
    if need > m:
        return False, 'drift %.2f mm + %.1f mm error exceeds the %s margin %.2f mm' % (r * tt, MEAS_ERR_MM, side, m)
    return True, ''


# Injection point (flag-gated skeleton). The caller sets these before the insert starts; a missing piece is a named refusal.
NEEDED = ('rest_pose', 'stage2_plan', 'stage2_correct', 'library')
INJECTED = {}


def missing():
    return [k for k in NEEDED if INJECTED.get(k) is None]


def start_refusal():
    """None when the flow may start; otherwise the FAILED text that ends the insert run (flag on, nothing wired yet)."""
    if not FLAG:
        return None
    m = missing()
    if m:
        return 'FAILED: run B refused at start: not injected: %s' % ', '.join(m)
    return 'FAILED: run B sequence not wired to the continuation yet (refused at the first walk tick, after the posture ramp)'


class Refused(Exception):
    pass


class RunBFlow:
    def __init__(self, plan_nominal, correct):
        self.plan_nominal = plan_nominal
        self.correct = correct
        self.state = 'wait_gate'
        self.reason = None
        self.retries = {'image': 0, 'correct': 0, 'image_stop': 0, 'correct_stop': 0}
        self.log = []

    def _refuse(self, reason):
        if self.state != 'refused':                 # refused is terminal: the first reason stays
            self.state = 'refused'
            self.reason = reason
            self.log.append(('refused', reason))
        return False

    def _retry_or_refuse(self, key, reason):
        if self.retries[key] < RETRY_MAX:
            self.retries[key] += 1
            self.log.append(('retry', key, reason))
            return False                             # the state stays: the caller repeats the same step once
        return self._refuse('%s (after the one retry)' % reason)

    def takeover(self, t):
        if self.state != 'wait_gate':
            return self._refuse('take-over asked in state %s' % self.state)
        self.state = 'rest'; self.t_takeover = t; self.log.append(('takeover', t)); return True

    def rest(self, t_stop, t_now, record):
        """record: accepted rest-pose record {x, y, z, yaw, attitude, sigma, t} or None. The record must be measured within
        the window [t_stop, t_stop + REST_WAIT_TICKS] (both in seconds)."""
        if self.state != 'rest':
            return self._refuse('rest asked in state %s' % self.state)
        window_s = REST_WAIT_TICKS / TICK_HZ
        if record is None:
            if round((t_now - t_stop) * TICK_HZ) >= REST_WAIT_TICKS:
                return self._refuse('rest pose missing: no accepted record within %d ticks of the stop' % REST_WAIT_TICKS)
            return False
        rt = record.get('t') if isinstance(record, dict) else None
        if rt is None or not math.isfinite(float(rt)) or not (round(t_stop * TICK_HZ) <= round(float(rt) * TICK_HZ) <= round((t_stop + window_s) * TICK_HZ)):
            return self._refuse('rest record outside its window (measured at %s, stop %.3f s)' % (rt, t_stop))
        self.rest_record = dict(record); self.t_rest = t_now; self.state = 'plan'; self.log.append(('rest', t_now)); return True

    def plan(self, t_now, state, W0):
        if self.state != 'plan':
            return self._refuse('plan asked in state %s' % self.state)
        try:
            paths = self.plan_nominal(state, W0)
        except Exception as e:      # the planner reports its own refusal; the flow only reports that it was not ready
            return self._refuse('planner not ready: %s' % e)
        ticks = ticks_of(paths)
        if ticks is None:
            return self._refuse('planner not ready: no planning_ticks in the result')
        if ticks > PLAN_TICKS:
            return self._refuse('planner not ready: %s ticks of %d' % (ticks, PLAN_TICKS))
        self.paths = paths; self.state = 'stage1'; self.log.append(('plan', t_now)); return True

    def image(self, t_now, W, drift_check):
        """Image at the waiting point. drift_check: the caller's drift_ok result (ok, reason); None is refused, never skipped."""
        if self.state != 'stage1':
            return self._refuse('image asked in state %s' % self.state)
        if drift_check is None:
            return self._refuse('drift check missing at the image')
        if W is None:
            return self._retry_or_refuse('image', 'W refused at the image (no accepted wrist estimate)')
        ok, why = drift_check
        if not ok:
            return self._refuse(why)
        self.W_measured = W; self.t_image = t_now; self.state = 'correct'; self.log.append(('image', t_now)); return True

    def correct_now(self, t_now):
        if self.state != 'correct':
            return self._refuse('correction asked in state %s' % self.state)
        try:
            path = self.correct(self.paths, self.W_measured, self.t_image)
        except Exception as e:
            return self._retry_or_refuse('correct', 'correction not ready: %s' % e)
        ticks = ticks_of(path)
        if ticks is None:
            return self._refuse('correction not ready: no planning_ticks in the result')
        if ticks > CORRECT_TICKS:
            return self._retry_or_refuse('correct', 'correction not ready: %s ticks of %d' % (ticks, CORRECT_TICKS))
        self.corrected = path; self.state = 'entry'; self.log.append(('corrected', t_now)); return True

    def entry_done(self, t_now):
        """Entry to the 0.20 m stop finished (the stop reached). Stop image and second correction follow."""
        if self.state != 'entry':
            return self._refuse('entry done asked in state %s' % self.state)
        self.state = 'stop_image'; self.log.append(('stop', t_now)); return True

    def image_stop(self, t_now, W, drift_check):
        if self.state != 'stop_image':
            return self._refuse('stop image asked in state %s' % self.state)
        if drift_check is None:
            return self._refuse('drift check missing at the stop image')
        if W is None:
            return self._retry_or_refuse('image_stop', 'W refused at the stop image')
        ok, why = drift_check
        if not ok:
            return self._refuse(why)
        self.W_stop = W; self.t_stop_image = t_now; self.state = 'correct_stop'; self.log.append(('stop_image', t_now)); return True

    def correct_stop(self, t_now):
        if self.state != 'correct_stop':
            return self._refuse('stop correction asked in state %s' % self.state)
        try:
            path = self.correct(self.corrected, self.W_stop, self.t_stop_image)
        except Exception as e:
            return self._retry_or_refuse('correct_stop', 'stop correction not ready: %s' % e)
        ticks = ticks_of(path)
        if ticks is None or ticks > CORRECT_TICKS:
            return self._retry_or_refuse('correct_stop', 'stop correction not ready')
        self.corrected_stop = path; self.state = 'done'; self.log.append(('stop_corrected', t_now)); return True

    def guard(self, t_now, alarm):
        """Guard alarm: active from the plan on, before and after the 0.20 m stop. Entry alarm: back out to the waiting
        point (one new image and one retry); a second alarm refuses (stop outside the slot, part held, run failed)."""
        if self.state == 'refused' or self.state == 'back_out':
            return self.state == 'back_out'     # a held alarm during the back-out is not a second alarm
        if not alarm:
            return False
        if self.state == 'entry' and not self.entry_alarm_used:
            self.entry_alarm_used = True
            self.state = 'back_out'
            self.log.append(('back_out', t_now))
            return True
        self._refuse('guard alarm at %.3f s in state %s' % (t_now, self.state))
        return True

    def arrived_waiting_point(self, t_now):
        """The back-out reached the waiting point: the next image is the one retry."""
        if self.state != 'back_out':
            return self._refuse('arrival asked in state %s' % self.state)
        self.state = 'stage1'; self.log.append(('arrived', t_now)); return True

    entry_alarm_used = False
