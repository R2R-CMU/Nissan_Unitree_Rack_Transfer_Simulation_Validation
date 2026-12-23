"""Second attempt after a contact (behind TRIM_RETRY=1, default off). Sequencing only: the caller passes times, samples and
measurements, and gets back the command. Steps (coordinator's order):
 1 alarm -> back off 30 mm; 2 slow move on the travelled path to the 40 mm point (guard on, contact = FAILED);
 3 stop 2.5 s: guard zero from stop second 1.0 to 2.0 (at least 10 samples), measurement at the end of the stop;
 4 limits (20 mm / 8 deg from the pick, relative rotation, finite values), planner call with a fixed 10 s budget;
 5 new path, guard re-activated with the new zero; the measurement age is logged at the path start (fails above the budget);
 6 contact again or any refusal: FAILED with the part in the hand, arm holds. One retry only.
Frames: W_meas is a 4x4 pose built from pos (m) and rpy (rad, 'xyz'); the planner's own frames are to be confirmed with its author."""
import numpy as np
from scipy.spatial.transform import Rotation as Rot

RETRY_ENV = 'TRIM_RETRY'
BACK_MM = 30.0
STOP_S = 2.5
ZERO_WIN = (1.0, 2.0)        # stop seconds: guard zero
ZERO_MIN_SAMPLES = 10
BUDGET_S = 10.0              # planner budget, simulated seconds, fixed
PICK_MM, PICK_DEG = 20.0, 8.0


def enabled(env):
    return env.get(RETRY_ENV, '0') == '1'


def pose4(pos, rpy):
    T = np.eye(4); T[:3, :3] = Rot.from_euler('xyz', np.asarray(rpy, float)).as_matrix(); T[:3, 3] = np.asarray(pos, float)
    return T


class Attempt:
    def __init__(self, pick_pose, planner, posture, guard, log=None):
        """pick_pose: dict(pos, rpy) of the part in the hand at the pick. planner: plan_entry(joints_now, body_now_b6, W_meas,
        prepared, posture, mouth_dy_mm=, end_dz_mm=, rest_ramp_m=) returning a dict (ok, reason, t, q). posture: the measured
        non-moving joints at the stop (dict). guard: ContactGuard (zero_collect, zero_finish, activate, zero_ok)."""
        self.pick = pick_pose; self.planner = planner; self.posture = posture; self.guard = guard
        self.state = 'idle'; self.log = log if log is not None else []; self.reason = None
        self.t0 = None; self.meas = None; self.plan = None; self.zero_n = 0; self.alarm_high = False

    def _say(self, msg):
        self.log.append(msg)

    def fail(self, why):
        self.state = 'failed'; self.reason = why
        self._say('FAILED: %s (part in the hand, arm holds)' % why)
        return dict(cmd='hold', state=self.state, reason=why)

    def on_alarm(self, t):
        """A guard alarm is high at time t. Only the first contact starts the attempt; any other contact is FAILED."""
        self.alarm_high = True
        if self.state == 'idle':
            self.state = 'backoff'; self.t0 = t
            self._say('alarm at %.3f s: back off %.0f mm' % (t, BACK_MM))
            return dict(cmd='backoff', state=self.state)
        if self.state in ('backoff', 'failed', 'done'):
            return dict(cmd='backoff' if self.state == 'backoff' else 'hold', state=self.state)
        return self.fail('contact again in step %s' % self.state)

    def on_alarm_clear(self, t):
        self.alarm_high = False
        return dict(cmd='hold', state=self.state)

    def on_backoff_done(self, t):
        if self.state != 'backoff':
            return dict(cmd='hold', state=self.state)
        if self.alarm_high:
            return self.fail('contact not cleared at the end of the back-off')
        self.state = 'slow'
        self._say('back-off done at %.3f s: slow move to the 40 mm point on the travelled path' % t)
        return dict(cmd='slow_to_waiting', state=self.state)

    def on_waiting_point(self, t):
        if self.state != 'slow':
            return dict(cmd='hold', state=self.state)
        self.state = 'stop'; self.t0 = t; self.zero_n = 0
        self.guard.zero_buf = []
        self._say('at the 40 mm point at %.3f s: stop %.1f s' % (t, STOP_S))
        return dict(cmd='hold', state=self.state)

    def on_stop_sample(self, t, qpos, qvel, qacc, tau_cmd, joints_now, body_now, meas_pose=None, meas_source=None):
        """Every sample during the stop. Zero from stop second 1.0 to 2.0; the measurement is taken at the end of the stop."""
        if self.state != 'stop':
            return dict(cmd='hold', state=self.state)
        s = t - self.t0
        if ZERO_WIN[0] <= s < ZERO_WIN[1]:
            self.guard.zero_collect(qpos, qvel, qacc, tau_cmd)
            self.zero_n += 1
            if not self.guard.zero_ok:
                return self.fail('zero refused: a raw sample at or above the limit (contact or large force)')
        if s >= STOP_S - 1e-9:
            return self._after_stop(t, joints_now, body_now, meas_pose, meas_source)
        return dict(cmd='hold', state=self.state)

    def _after_stop(self, t, joints_now, body_now, meas_pose, meas_source):
        if self.zero_n < ZERO_MIN_SAMPLES:
            return self.fail('zero refused: %d samples, need %d' % (self.zero_n, ZERO_MIN_SAMPLES))
        try:
            self.guard.zero_finish()
        except ValueError as e:
            return self.fail('zero refused: %s' % e)
        if meas_pose is None:
            return self.fail('measurement refused (absent)')
        try:
            pos = np.asarray(meas_pose['pos'], float); rpy = np.asarray(meas_pose['rpy'], float)
            pick_pos = np.asarray(self.pick['pos'], float); pick_rpy = np.asarray(self.pick['rpy'], float)
        except (KeyError, TypeError, ValueError):
            return self.fail('measurement refused (malformed)')
        if not (np.all(np.isfinite(pos)) and np.all(np.isfinite(rpy)) and np.all(np.isfinite(pick_pos)) and np.all(np.isfinite(pick_rpy))):
            return self.fail('measurement refused (not finite)')
        dpos = float(np.linalg.norm(pos - pick_pos)) * 1e3
        Rrel = Rot.from_euler('xyz', pick_rpy).inv() * Rot.from_euler('xyz', rpy)
        drot = float(np.degrees(Rrel.magnitude()))                 # relative rotation: no wrap problem, pitch-safe
        if dpos > PICK_MM or drot > PICK_DEG:
            return self.fail('part beyond the limit from the pick pose: %.1f mm, %.2f deg' % (dpos, drot))
        self.meas = dict(pos=pos, rpy=rpy, source=meas_source, t=t)
        self._say('measurement at %.3f s (source %s): %.1f mm, %.2f deg from the pick' % (t, meas_source, dpos, drot))
        try:
            res = self.planner(joints_now, body_now, pose4(pos, rpy), posture=self.posture, mouth_dy_mm=12.0, end_dz_mm=4.0, rest_ramp_m=0.10)
        except Exception as e:                                      # any planner exception is a refusal
            return self.fail('planner exception: %s' % e)
        if not isinstance(res, dict) or not res.get('ok', False):
            return self.fail('planner refused: %s' % (res.get('reason') if isinstance(res, dict) else res))
        self.guard.activate(t)
        self.plan = dict(t=res['t'], q=res['q'], budget_end=t + BUDGET_S)
        self.state = 'enter'; self.t0 = t
        self._say('new path planned at %.3f s (budget %.1f s, fixed in simulated time); guard re-activated with the new zero' % (t, BUDGET_S))
        return dict(cmd='enter', state=self.state, plan=self.plan)

    def on_path_start(self, t):
        if self.state != 'enter':
            return dict(cmd='hold', state=self.state)
        age = t - self.meas['t']
        if age > BUDGET_S + 1e-9:
            return self.fail('path start %.2f s after the measurement: budget %.1f s exceeded' % (age, BUDGET_S))
        self.state = 'path'
        self._say('path start at %.3f s: measurement age %.2f s' % (t, age))
        return dict(cmd='path', state=self.state, age_s=age)

    def on_insertion_end(self, t):
        if self.state == 'path':
            self.state = 'done'; self._say('new insertion path ended at %.3f s' % t)
        return dict(cmd='hold', state=self.state)
