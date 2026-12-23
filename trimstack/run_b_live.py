"""Run B live driver (DEVELOPMENT, simulation only, default off): drives run_b_connection from the insert continuation, one call per
control tick, after the take-over. The continuation calls it only when insert['run_b'] is set; without that key nothing here runs.

  rest record -> wrist estimate of the dock picture -> plan and leg law table of stage 1 (fixed slots, side by side) -> stage 1, meanwhile
  the leg law table of the legs -> picture at the waiting point -> correction (fixed slot)
  -> leg 1 -> picture at the 0.20 m stop -> correction (fixed slot) -> leg 2 -> standstill, part held. No release.

RULES
  * run_b_flow decides every step; this module only gives it times, measurements and finished results.
  * Fixed slots in simulated time. A job starts at its tick and its result is taken at the slot end. A result that is not finished then, or
    whose REAL computing time (wall clock) was longer than the slot, is late and refused by name; nothing waits. late='mark' is for a run that
    is registered beforehand as a test of the mechanism: a finished but late result is used, the run carries the mark COMPUTING TIME EXCEEDED
    and never counts as a successful insertion. An unfinished result is refused in both cases.
  * Every refusal or alarm ends in a hold: the target comes to rest in STOP_RAMP_S (or goes back to the waiting point if the flow says so), the
    active leg law stays on with its path clock at rest, and the run ends HOLD_AFTER_S later with the reason. Before the arm start the
    arm stays with the carry's own hold. Two older rules of the continuation come first and end the run at once, without this hold: sensor
    values that are not finite, and the tilt alarm (the robot falls).
  * A law whose output is not usable (error, not finite, all zero) is a refusal by name; the last usable torque or the take-over law goes on.
  * NO simulator truth. INPUTS is the complete list of what reaches this module; a sensor feed with any other field is refused by name.
"""
import time

import numpy as np

from . import run_b_connection as RC
from . import run_b_flow as RBF

INPUTS = (                                    # name, source
    ('t', 'control clock'),
    ('joints', 'encoders, 43 joint angles'),
    ('rates', 'encoders, 43 joint rates'),
    ('gyro', 'pelvis IMU'),
    ('accel', 'pelvis IMU'),
    ('imu', 'policy attitude, integrated from the gyro since the start of the carry (wxyz)'),
    ('odometry_xy', 'own estimate of the walk, start value of the rest fit'),
    ('depth', 'head camera'), ('depth_t', 'head camera, time stamp'), ('depth_joints', 'encoders at the head picture'),
    ('wrist_depth', 'wrist camera'), ('wrist_t', 'wrist camera, time stamp'), ('wrist_joints', 'encoders at the wrist picture'),
)
FEED = tuple(n for n, _ in INPUTS)
OWN_INPUTS = ('applied leg and arm torque of the previous tick (own commands)', 'rest record (own fit of the head camera, encoders, IMU)',
              'wrist estimates (own fit of the wrist camera)', 'stage 1 path file, robot model, rack and part design data')

LAW_SLOT_S = 8.0               # slot of each leg law table: that of stage 1 beside the plan, that of the legs while stage 1 moves
DOCK_SLOT_S = 3.5              # slot of the wrist estimate of the dock picture (the budget of the walk-end job)
FRAME_WAIT_S = 0.1             # a requested wrist picture arrives within this time, or it counts as missing
PICTURE_AFTER_S = 1.0          # picture this long after the arm has stopped (bench path: images at 10.56 s and 15.91 s, stops at 9.56 s and 14.92 s)
START_GAP_RAD = 1e-3           # measured joints against row 0 of stage 1 (bench: 1 mrad)
START_CMD_RAD = 5e-4           # command minus state at the arm start (bench: 0.5 mrad)
JOIN_RAD = 5e-4                # row 0 of a corrected path against the held target
GAP_BLEND_S = 1.5              # the start gap leaves the target over this time (smoothstep), as the leg law blends in
STOP_RAMP_S = 0.05             # target speed to zero after a refusal or alarm (bench)
STOP_TIME_TOL_S = 0.02         # stop_row against t_to_stop_s of the planner (its start time is rounded up to 10 ms)
BACK_SPEED = 0.5               # way back to the waiting point: mean path speed (bench)
HOLD_AFTER_S = 3.0             # hold after a refusal (bench)
END_HOLD_S = RBF.STOP_HOLD_S   # standstill at the end of leg 2
CAP_S = 90.0                   # longest time from the take-over to the end
TIME_MARK = 'COMPUTING TIME EXCEEDED'
AFTER_STOP = ('stop_image', 'correct_stop', 'done')


def start_rules(env):
    """Settings that TRIM_RUN_B=1 needs, from the environment only; raises ValueError by name. Used by the carry at the start and by the dry
    launch check. Returns dict(cap_s, late, run_s): run_s is the longest time from the take-over to the end of the run."""
    def need(key, want, why):
        if env.get(key, '') not in want:
            raise ValueError('TRIM_RUN_B=1 needs %s=%s (%s; got %r)' % (key, ' or '.join(w or 'unset' for w in want), why, env.get(key)))
    need('TRIM_INSERT_CONT', ('insert',), 'the flow runs in the insert continuation')
    need('TRIM_INSERT_STATE', ('own',), 'control inputs come from own sensors only')
    need('TRIM_INSERT_ARM_PATH', ('constant',), 'no stored insert path; the arm waits for the flow')
    need('TRIM_INSERT_NO_RETARGET', ('1',), 'constant path')
    need('TRIM_INSERT_TAKEOVER_H', ('1',), 'the H law drives the legs from the take-over to stage 1')
    need('TRIM_INSERT_KI_ATT', ('', '0', '0.0'), 'no attitude integral in the H law of run B')
    need('TRIM_DEST_FIT_IMU_YAW', ('1',), 'the rest fit takes the yaw from the policy attitude')
    need('TRIM_RUN_B_DEPTH', ('', 'full'), 'rest fit on the full picture')
    need('TRIM_WRIST_FIT', ('1',), 'the part pose comes from the wrist camera')
    need('TRIM_RUN_B_LATE', ('', 'refuse', 'mark'), "late results: refused; 'mark' only for a run registered as a test of the mechanism")
    try:
        cap = float(env.get('TRIM_RUN_B_CAP_S', CAP_S))
    except ValueError:
        cap = float('nan')
    if not 40.0 <= cap <= 180.0:
        raise ValueError('TRIM_RUN_B_CAP_S must be 40 to 180 s (got %r)' % env.get('TRIM_RUN_B_CAP_S'))
    return dict(cap_s=cap, late=env.get('TRIM_RUN_B_LATE') or 'refuse', run_s=cap + HOLD_AFTER_S + 1.0)


def smoothstep(u):
    u = min(max(float(u), 0.0), 1.0)
    return u * u * (3.0 - 2.0 * u)


def tick(t):
    """Control tick (1 ms) of a time; all comparisons of times are made on ticks."""
    return int(round(float(t) * RBF.TICK_HZ))


def pose_4x4(T, name):
    """T as a finite 4x4 pose; anything else is an error by name (np.array(None, float) would be a silent nan)."""
    A = None if T is None else np.array(T, float)
    if A is None or A.shape != (4, 4) or not np.all(np.isfinite(A)) or np.abs(A[3] - [0, 0, 0, 1]).max() > 1e-9:
        raise ValueError('%s: no finite 4x4 pose' % name)
    return A


def path_rows(t_rows, q_rows, n):
    """(t, q) of a path with n joints, or None: at least two rows, finite, time increasing."""
    t, q = np.asarray(t_rows, float), np.asarray(q_rows, float)
    ok = t.ndim == 1 and len(t) >= 2 and q.shape == (len(t), n) and np.all(np.isfinite(t)) and np.all(np.isfinite(q)) and np.all(np.diff(t) > 0)
    return (t, q) if ok else None


def torque_12(tau, name):
    tau = np.asarray(tau, float)
    if tau.shape != (12,) or not np.all(np.isfinite(tau)) or not np.any(tau):
        raise ValueError('%s: not 12 finite values, or all zero' % name)
    return tau


class Late(Exception):
    """A result that was not there in its slot."""


class SlotJob:
    """One calculation with a fixed slot in simulated time: started at t, its result is taken at t + slot_s. pool None: calculated at the
    start (the simulated clock stands still); otherwise in the given executor. The real computing time counts from the start call."""

    def __init__(self, name, t, slot_s, fn, args=(), kw=None, pool=None):
        self.name, self.t, self.slot_s, self.args, self.kw = name, float(t), float(slot_s), tuple(args), dict(kw or {})
        self.due = tick(t) + tick(slot_s)
        self.value = self.error = None
        self.finished = False
        self.rec = dict(name=name, t_start=self.t, slot_s=self.slot_s, wall_s=None, cpu_s=None, late=False, outcome='running')
        self._w0 = time.perf_counter()
        if pool is None:
            self._run(fn)
        else:
            pool.submit(self._run, fn)

    def _run(self, fn):
        c0 = time.thread_time()
        try:
            self.value = fn(*self.args, **self.kw)
        except Exception as e:                       # given to the caller at the slot end, with its type
            self.error = e
        self.rec['cpu_s'] = time.thread_time() - c0
        self.rec['wall_s'] = time.perf_counter() - self._w0
        self.finished = True                         # last: everything above is complete when this is seen

    def ready(self, t):
        return tick(t) >= self.due

    def take(self, late='refuse'):
        """The result at the slot end. Raises Late, or the exception of the calculation."""
        if not self.finished:
            self.rec['late'] = True
            self.rec['outcome'] = 'late: not finished at the slot end'
            raise Late('%s late: not finished %.3f s after its start' % (self.name, self.slot_s))
        if self.rec['wall_s'] > self.slot_s:
            self.rec['late'] = True                  # stays, also when the result is a refusal
            self.rec['outcome'] = 'late: computing time %.3f s, slot %.3f s' % (self.rec['wall_s'], self.slot_s)
            if late != 'mark':
                raise Late('%s late: computing time %.3f s, slot %.3f s' % (self.name, self.rec['wall_s'], self.slot_s))
            self.rec['outcome'] += '; ' + TIME_MARK
        elif self.error is None:
            self.rec['outcome'] = 'ok'
        if self.error is not None:
            self.rec['outcome'] = (self.rec['outcome'] + '; ' if self.rec['late'] else '') + 'refused: %s: %s' % (type(self.error).__name__, self.error)
            raise self.error
        return self.value


class Track:
    """Target of the 8 path joints: rows on a time grid (linear between them, as on the bench), standstill, stop ramp, way back.
    seg and clock: which path and the time on it (the leg law reads them); both rest while the target rests."""

    def __init__(self, q0):
        self.q = np.array(q0, float)
        self.mode, self.seg, self.clock = 'hold', None, 0.0
        self.t_rows = self.q_rows = None
        self.v = np.zeros(len(self.q))
        self._last = None

    @property
    def length(self):
        """Duration of the path that is played (s)."""
        return float(self.t_rows[-1])

    def _row(self, c):
        return np.array([np.interp(c, self.t_rows, self.q_rows[:, j]) for j in range(self.q_rows.shape[1])])

    def play(self, t, t_rows, q_rows, seg):
        """Rows from t on. A difference between the held target and row 0 (the caller limits it) leaves over GAP_BLEND_S."""
        self.t_rows, self.q_rows = np.asarray(t_rows, float) - float(t_rows[0]), np.asarray(q_rows, float)
        self.d_p = self.q - self.q_rows[0]
        self.mode, self.seg, self.t0, self.clock = 'play', seg, float(t), 0.0

    def stop(self, t):
        """Stop ramp from the last target and speed (its time: also before the update of this tick); does nothing at rest or when the ramp runs."""
        if self.mode in ('play', 'back'):
            self.mode, self.t0, self.q_a, self.v_a = 'ramp', float(t) if self._last is None else self._last, self.q.copy(), self.v.copy()

    def back(self, t):
        """Stop ramp, then back along the played path to its row 0 (mean speed BACK_SPEED, smoothstep)."""
        self.c_a = self.clock
        self.back_s = max(self.c_a / BACK_SPEED, STOP_RAMP_S)
        self.stop(t)
        if self.mode == 'ramp':
            self.want_back, self.t_back = True, self.t0 + STOP_RAMP_S
        else:                                                              # at rest already: no ramp
            self.mode, self.t_back, self.d_a = 'back', float(t), self.q - self._row(self.c_a)

    want_back = False

    @property
    def at_rest(self):
        return self.mode == 'hold'

    def update(self, t):
        """Target and target speed (difference to the previous tick, as on the bench) at t."""
        t = float(t); q = self.q
        if self.mode == 'play':
            self.clock = min(t - self.t0, float(self.t_rows[-1]))
            q = self._row(self.clock) + (1.0 - smoothstep((t - self.t0) / GAP_BLEND_S)) * self.d_p
            if t - self.t0 >= self.t_rows[-1] - 1e-9:
                self.mode = 'hold'
        elif self.mode == 'ramp':
            s = min(t - self.t0, STOP_RAMP_S)
            q = self.q_a + self.v_a * (s - s * s / (2.0 * STOP_RAMP_S))
            if t - self.t0 >= STOP_RAMP_S - 1e-9:
                self.mode = 'hold'
                if self.want_back:
                    self.want_back = False
                    self.mode, self.d_a = 'back', q - self._row(self.c_a)
        elif self.mode == 'back':
            u = smoothstep((t - self.t_back) / self.back_s)
            self.clock = self.c_a * (1.0 - u)
            q = self._row(self.clock) + (1.0 - u) * self.d_a
            if t - self.t_back >= self.back_s - 1e-9:
                self.mode = 'hold'
        dt = 0.0 if self._last is None else t - self._last
        self.v = (q - self.q) / dt if 1e-9 < dt < 2.5e-3 else np.zeros(len(q))
        self.q, self._last = q, t
        return self.q, self.v


class ArmLaw:
    """Arm torque as on the bench: feedforward + kp (target + offset - q) + kd (target speed - rate). The offset is the command minus the state
    at the start, so the first torque equals the applied one; the gap between the measured joints and row 0 leaves over GAP_BLEND_S."""

    def __init__(self, kp, kd, lim, feedforward):
        self.kp, self.kd, self.lim, self.ff = np.asarray(kp, float), np.asarray(kd, float), np.asarray(lim, float), feedforward
        self.off = self.gap = self.ff_last = None
        self.error = ''                               # set when the feedforward failed: its last good value goes on

    def _ff(self, s):
        try:
            ff = np.asarray(self.ff(*s), float)
            if ff.shape != self.kp.shape or not np.all(np.isfinite(ff)):
                raise ValueError('not %d finite values' % len(self.kp))
            self.ff_last = ff.copy()                  # a copy: the part may reuse its array
        except Exception as e:
            self.error = self.error or 'arm feedforward: %s: %s' % (type(e).__name__, e)
            if self.ff_last is None:
                return np.full(self.kp.shape, np.nan)
        return self.ff_last

    def start(self, t, row0, q, qd, s, applied):
        gap = np.asarray(q, float) - np.asarray(row0, float)
        off = (np.asarray(applied, float) - self._ff(s) + self.kd * np.asarray(qd, float)) / self.kp
        if not (np.all(np.isfinite(gap)) and np.all(np.isfinite(off))):
            return 'arm start: joints, applied arm torque or feedforward not finite' + (' (%s)' % self.error if self.error else '')
        if np.abs(gap).max() > START_GAP_RAD:
            return 'arm start: measured joints %.2f mrad from row 0 of stage 1 (limit %.1f mrad)' % (1e3 * np.abs(gap).max(), 1e3 * START_GAP_RAD)
        if np.abs(off).max() > START_CMD_RAD:
            return 'arm start: command minus state %.2f mrad (limit %.1f mrad)' % (1e3 * np.abs(off).max(), 1e3 * START_CMD_RAD)
        self.t0, self.gap, self.off = float(t), gap, off
        return ''

    def torque(self, t, q_cmd, v_cmd, q, qd, s):
        g = self.gap * (1.0 - smoothstep((float(t) - self.t0) / GAP_BLEND_S))
        tau = self._ff(s) + self.kp * (q_cmd + self.off + g - q) + self.kd * (v_cmd - qd)
        return np.clip(tau, -self.lim, self.lim)


class RunBLive:
    """parts (all injected, none has a default):
      plan(state, W0), correct(paths, base_shift, W, t_image, leg=1, q_now=None, t_start=None)   planner (run_b_planner.make_planner)
      rest        rest hook: call (t, joints, leg_done, state, feed); state(), record(), gate_t()
      dock_fit(depth, joints, t_picture), picture_fit(depth, joints, last, t_picture)   -> 4x4 W, or raise (run_b_wrist.WristRefusal)
      stage1      dict(t, q, label): rows of the 8 path joints, the last row is the waiting point
      plan_state(stage1, record, joints) -> state of the planner
      base_shift(paths, joints, imu) -> 6 values, called at the picture tick; base_anchor(record, joints, imu) once at the rest record
      feedforward(joints, rates, gyro, imu, W) -> 8 torques
      legs        None (the take-over law stays on) or the path law (run_b_parts.PathLaw): jobs build(stage1, joints, imu, W) and
                  build_legs(built, path); start(t, s, u_prev, built) once with stage 1, extend(table of the legs), torque(t, s, seg, clock, length)
      guard       None or callable(t, s, tau_arm, q_cmd) -> bool
      arm_q, arm_v   indices of the 8 path joints in joints and rates;  arm_gain (kp, kd), arm_lim
    """
    PARTS = ('plan', 'correct', 'rest', 'dock_fit', 'picture_fit', 'stage1', 'plan_state', 'base_shift', 'base_anchor', 'feedforward', 'legs', 'guard',
             'arm_q', 'arm_v', 'arm_gain', 'arm_lim')

    def __init__(self, parts, flag=None, slots=None, late='refuse', cap_s=CAP_S, pool=None, log=print, label=''):
        missing = [k for k in self.PARTS if k not in parts] + [k for k in self.PARTS if k not in ('legs', 'guard') and k in parts and parts[k] is None]
        if missing:
            raise ValueError('run B live driver: parts missing: %s' % ', '.join(missing))
        if late not in ('refuse', 'mark'):
            raise ValueError('run B live driver: late must be refuse or mark (got %r)' % (late,))
        self.p = dict(parts)
        self.late, self.cap_s, self.pool, self.log, self.label = late, float(cap_s), pool, log, label
        self.conn = RC.make_connection(self._plan_result, self._correct_result, flag, slots)
        self.w_slot_s = self.conn.flow.w_ticks / RBF.TICK_HZ
        self.c_slot_s = self.conn.flow.c_ticks / RBF.TICK_HZ
        self.events, self.jobs = [], []
        self.wrist_request = False                    # read and cleared by the caller: one wrist picture, please
        self.frame = None                             # the newest wrist picture not yet used: (t, depth, joints)
        self.t0 = self.t_end = self.track = self.arm = self.path = None
        self.W = None                                 # last accepted wrist estimate of this carry
        self.W_error = ''                             # why the last wrist estimate was refused
        self.rest_seen = None                         # (joints, attitude) of the tick at which the rest record was accepted
        self.fault = False                            # the refusal is an error or an alarm, not a decision of planner or estimate
        self.W_ff = None                              # estimate used for the part weight: fixed at the arm start, no torque step at a new picture
        self.law_job = self.legs_job = None           # tables of the leg law
        self.job = self.dock_job = self.pic = None    # pic: dict(t_req) while a picture is awaited, then dict(t, shift)
        self.t_rest_arm = None                        # tick time at which the target came to rest
        self.arm_run = False
        self.state_seen = None
        self.hold_from = None
        self.takeover_good = self.q_good = None       # last usable torque of the take-over law, last usable target
        self.fallback = None                          # (t, difference) after an error of the leg law: the take-over law drives the legs
        self.refused_in = None                        # flow state in which the refusal came

    # ---- the connection fetches finished results ----------------------------------------------------------------------------------
    def _plan_result(self, state, W0):
        return self.job.take(self.late)

    def _correct_result(self, paths, base_shift, W, t_image, leg=1, q_now=None, t_start=None):
        j = self.job; a, k = j.args, j.kw
        same = (a[0] is paths and np.array_equal(a[1], base_shift) and np.array_equal(a[2], W) and a[3] == t_image and k['leg'] == leg
                and k['t_start'] == t_start and (k['q_now'] is None) == (q_now is None) and (q_now is None or np.array_equal(k['q_now'], q_now)))
        if not same:
            raise RuntimeError('the finished correction was calculated for other inputs')
        return j.take(self.late)

    def _submit(self, name, t, slot_s, fn, *args, **kw):
        j = SlotJob(name, t, slot_s, fn, args, kw, self.pool)
        self.jobs.append(j)
        return j

    # ---- observation (every tick, also before the take-over) ------------------------------------------------------------------------
    def observe(self, t, joints, leg_done, state, feed):
        """tick_hook of the continuation: the rest step and the wrist pictures. An unknown field in the feed is an error (refused at the next
        step): no other value, in particular no simulator value, reaches the run."""
        if feed is not None:
            extra = sorted(set(feed) - set(FEED))
            if extra:
                raise ValueError('sensor feed has fields that are not in the input list: %s' % ', '.join(extra))
        r = self.p['rest']
        r(t, joints, leg_done, state, feed)
        if feed is None:
            return
        if self.rest_seen is None and r.state() == 'accepted':
            self.rest_seen = (np.array(joints, float), np.array(feed['imu'], float))
        if feed.get('wrist_depth') is not None:
            self.frame = (float(feed['wrist_t']), feed['wrist_depth'], np.array(feed['wrist_joints'], float))
            if self.dock_job is None:                 # the picture at the feet gate: only one taken from the gate on and in time
                (tp, depth, j), self.frame = self.frame, None
                gate = r.gate_t()
                if gate is None or not 0 <= tick(tp) - tick(gate) <= tick(FRAME_WAIT_S):
                    self.events.append((round(float(t), 3), 'wrist picture of %.3f s not used: not in the time of the feet gate' % tp))
                    return
                self.dock_job = self._submit('dock wrist estimate', tp, DOCK_SLOT_S, self.p['dock_fit'], depth, j, tp)

    # ---- one control tick after the take-over -----------------------------------------------------------------------------------------
    def step(self, t, joints, rates, gyro, imu, tau_takeover, legs_before, arm_before, hook_error=None):
        """tau_takeover: torque of the take-over law at this tick; legs_before, arm_before: applied at the previous tick.
        Returns (12 leg torques, 8 arm torques or None, reason of the end or '')."""
        t = float(t); s = (joints, rates, gyro, imu)
        q, qd = np.asarray(joints, float)[self.p['arm_q']], np.asarray(rates, float)[self.p['arm_v']]
        if self.t0 is None:
            self.t0 = t
            self.conn.takeover(t)
        if hook_error:
            self._fault('observation error: %s' % hook_error)
        elif t - self.t0 > self.cap_s:
            self._fault('time limit: %.0f s after the take-over' % self.cap_s)
        try:
            self._advance(t, s, q, qd, legs_before, arm_before)
        except Exception as e:                        # never into the control tick
            self._fault('driver error in state %s: %s: %s' % (self.conn.state, type(e).__name__, e))
        self._note_state(t)
        arm = q_cmd = None
        if self.arm_run:
            try:
                q_cmd, v_cmd = self.track.update(t)
                if not (np.all(np.isfinite(q_cmd)) and np.all(np.isfinite(v_cmd))):
                    raise ValueError('not finite')
                self.q_good = q_cmd.copy()
            except Exception as e:                    # the target stays where it was
                self._fault('arm target: %s: %s' % (type(e).__name__, e))
                self.track.q, self.track.v, self.track.mode, self.track.want_back = self.q_good.copy(), np.zeros(len(self.q_good)), 'hold', False
                q_cmd, v_cmd = self.track.q, self.track.v
            if self.track.at_rest:
                self.t_rest_arm = t if self.t_rest_arm is None else self.t_rest_arm
            else:
                self.t_rest_arm = None
        legs = self._legs(t, s, tau_takeover, legs_before)
        if self.arm_run:
            arm = self.arm.torque(t, q_cmd, v_cmd, q, qd, s + (self.W_ff,))
            if self.arm.error:
                self._fault(self.arm.error)
            if self.p['guard'] is not None:
                self._guard(t, s, arm, q_cmd)
        self._note_state(t)                           # again: the leg law and the guard can refuse after the first look
        return legs, arm, self._end(t)

    def _fault(self, reason):
        """Refusal because of an error, an alarm or a limit of the driver."""
        if self.conn.state != 'refused':
            self.fault = True
            self.conn.refuse(reason)

    def _note_state(self, t):
        """Logs a new state; a refusal starts the hold here, wherever it came from."""
        st = self.conn.state
        if st == 'refused' and self.hold_from is None:
            self.hold_from = t
            if self.track is not None:
                self.track.want_back = False
                self.track.stop(t)
        if st != self.state_seen:
            if st == 'refused':
                self.refused_in = self.state_seen
            self.events.append((round(t, 3), st) if st != 'refused' else (round(t, 3), st, self.conn.reason))
            self.log('run B at %.3f s: %s%s' % (t, st, '' if st != 'refused' else ': ' + str(self.conn.reason)))
            self.state_seen = st

    def _guard(self, t, s, tau_arm, q_cmd):
        try:
            alarm = bool(self.p['guard'](t, s, tau_arm, q_cmd))
        except Exception as e:
            self._fault('guard error: %s: %s' % (type(e).__name__, e))
            return
        before = self.conn.state
        if alarm and before not in ('refused', 'back_out'):
            self.conn.guard(t, True)
            self.fault = self.conn.state == 'refused'
            if self.conn.state == 'back_out':
                self.track.back(t)
                self.job = self.pic = None

    def _legs(self, t, s, tau_takeover, legs_before):
        """The leg law that is on: the take-over law until stage 1, then the path law. An error of the path law gives the legs back to the
        take-over law without a step in the torque; the run is refused by name."""
        law = self.p['legs']
        try:
            self.takeover_good = torque_12(tau_takeover, 'take-over law')
        except Exception as e:                        # its last good torque goes on; the run is refused
            self._fault(str(e))
            if self.takeover_good is None:
                self.takeover_good = np.array(legs_before, float)
        tau_takeover = self.takeover_good
        if law is None or not self.arm_run:
            return tau_takeover.copy()
        if self.fallback is None:
            try:
                return torque_12(law.torque(t, s, self.track.seg, self.track.clock, self.track.length), 'torque')
            except Exception as e:
                self.fallback = (t, np.asarray(legs_before, float) - tau_takeover)
                self._fault('path law: %s: %s' % (type(e).__name__, e))
        t_f, d = self.fallback
        return tau_takeover + (1.0 - smoothstep((t - t_f) / GAP_BLEND_S)) * d

    def _end(self, t):
        """Reason of the end, or ''. The marks of late results and the label of the inputs are always part of it."""
        tail = ''
        if self.conn.state == 'refused' and not self.fault and self.W_error and self.refused_in in ('stage1', 'stop_image'):
            tail += '; last wrist estimate: ' + self.W_error
        if self.late == 'mark' and any(j.rec['late'] and j.finished for j in self.jobs):      # a late result was used or read
            tail += '; %s: does not count as a successful insertion' % TIME_MARK
        if self.label:
            tail += '; ' + self.label
        if self.conn.state == 'refused':
            if tick(t) - tick(self.hold_from) < tick(HOLD_AFTER_S):
                return ''
            if self.refused_in in AFTER_STOP and not self.fault:
                return 'run B stopped by name at the 0.20 m stop or behind it (part held, NOT placed): %s%s' % (self.conn.reason, tail)
            return 'FAILED: run B refused by name: %s%s' % (self.conn.reason, tail)
        if self.conn.state == 'done' and self.t_rest_arm is not None and tick(t) - tick(self.t_rest_arm) >= tick(END_HOLD_S):
            return 'run B: end of leg 2 reached, %.1f s standstill complete; part held, NOT released, NOT placed%s' % (END_HOLD_S, tail)
        return ''

    # ---- the steps --------------------------------------------------------------------------------------------------------------------
    def _advance(self, t, s, q, qd, legs_before, arm_before):
        st = self.conn.state
        if self.legs_job is not None and st != 'refused' and self.legs_job.ready(t):
            job, self.legs_job = self.legs_job, None
            try:
                self.p['legs'].extend(job.take(self.late))
            except Exception as e:
                self._fault('leg law table of the legs: %s' % e)
                return
        if st == 'rest':
            self._rest(t, s)
        elif st == 'plan':
            self._plan(t, s, q, qd, legs_before, arm_before)
        elif st in ('stage1', 'stop_image'):
            self._picture(t, s, 1 if st == 'stage1' else 2)
        elif st in ('correct', 'correct_stop'):
            self._corrected(t, 1 if st == 'correct' else 2)
        elif st == 'entry':
            if self.track.at_rest and self.track.clock >= self.t_stop - 1e-9:
                self.conn.entry_done(t, self.track.q.copy())
        elif st == 'back_out':
            if self.track.at_rest:
                self.conn.arrived_waiting_point(t)

    def _rest(self, t, s):
        r = self.p['rest']; st = r.state(); gate = r.gate_t()
        if st in ('not_measured', 'start_failed', 'feeder_error'):
            self.conn.refuse('rest pose: %s' % st)
            return
        rec = r.record() if st == 'accepted' else None
        if self.conn.rest(self.t0 if gate is None else gate, t, rec) and rec is not None:
            self.record = dict(rec)
            if self.rest_seen is None:
                self._fault('rest pose: encoders and attitude of its tick missing')
                return
            self.p['base_anchor'](self.record, *self.rest_seen)      # the tick of the record, not of the take-over

    def _plan(self, t, s, q, qd, legs_before, arm_before):
        if self.W is None:
            if self.dock_job is None:
                gate = self.p['rest'].gate_t()
                if tick(t) - tick(self.t0 if gate is None else gate) > tick(FRAME_WAIT_S):
                    self.conn.refuse('no wrist picture at the feet gate')
                return
            if not self.dock_job.ready(t):
                return
            try:
                self.W = pose_4x4(self.dock_job.take(self.late), 'result')
            except Exception as e:
                self.conn.refuse('wrist estimate of the dock picture: %s' % e)
                return
        if self.job is None:
            state = self.p['plan_state'](self.p['stage1'], self.record, np.array(s[0], float))
            self.job = self._submit('nominal plan', t, RBF.PLAN_TICKS / RBF.TICK_HZ, self.p['plan'], state, self.W.copy())
            if self.p['legs'] is not None:
                self.law_job = self._submit('leg law table of stage 1', t, LAW_SLOT_S, self.p['legs'].build, self.p['stage1'], np.array(s[0], float),
                                            np.array(s[3], float), self.W.copy())
            return
        if not self.job.ready(t) or not (self.law_job is None or self.law_job.ready(t)):
            return
        if not self.conn.plan(t, *self.job.args):
            return
        self.job = None
        s1 = self.p['stage1']; self.W_ff = self.W.copy()
        if path_rows(s1['t'], s1['q'], len(q)) is None:
            self._fault('stage 1: rows invalid')
            return
        self.arm = ArmLaw(*self.p['arm_gain'], self.p['arm_lim'], self.p['feedforward'])
        why = self.arm.start(t, s1['q'][0], q, qd, s + (self.W_ff,), arm_before) if arm_before is not None else 'arm start: no applied arm torque'
        if why:
            self.conn.refuse(why)
            return
        track = Track(s1['q'][0])
        if self.p['legs'] is not None:                # both hand-overs at this tick, each from the last applied torque
            try:
                built = self.law_job.take(self.late)
                self.p['legs'].start(t, s, np.array(legs_before, float), built)
            except Exception as e:
                self._fault('leg law of stage 1: %s' % e)
                return
            moved = getattr(self.p['legs'], 'grip_moved', None)
            if moved is not None:
                self.events.append((round(t, 3), 'fingers of the grip moved %.1f mrad since the leg table was made' % (1e3 * moved)))
            self.legs_job = self._submit('leg law table of the legs', t, LAW_SLOT_S, self.p['legs'].build_legs, built, self.conn.flow.paths['path'])
        track.play(t, s1['t'], s1['q'], 'stage1')
        self.track, self.arm_run, self.q_good = track, True, track.q.copy()

    def _picture(self, t, s, leg):
        """Picture, wrist estimate and base shift, then the correction job. leg 1: at the waiting point; leg 2: at the 0.20 m stop."""
        call = self.conn.picture if leg == 1 else self.conn.picture_stop
        if self.pic is None:
            if self.track.at_rest and self.t_rest_arm is not None and tick(t) - tick(self.t_rest_arm) >= tick(PICTURE_AFTER_S):
                self.frame = None                     # an older picture is never used
                self.wrist_request, self.pic = True, dict(t_req=t)
            return
        if 't' not in self.pic:
            if self.frame is not None and tick(self.frame[0]) >= tick(self.pic['t_req']):
                tp, depth, j = self.frame
                self.frame = None
                self.pic.update(t=tp, shift=np.array(self.p['base_shift'](self.conn.flow.paths, s[0], s[3]), float))
                self.job = self._submit('wrist estimate, picture %d' % leg, tp, self.w_slot_s, self.p['picture_fit'], depth, j, self.W.copy(), tp)
            elif tick(t) - tick(self.pic['t_req']) > tick(FRAME_WAIT_S):
                self.events.append((round(t, 3), 'no wrist picture within %.1f s' % FRAME_WAIT_S))
                t_req, self.pic = self.pic['t_req'], None
                call(t, None, None, t_req)            # the flow allows one more picture, then it refuses
            return
        if not self.job.ready(t):
            return
        try:
            W = pose_4x4(self.job.take(self.late), 'result')
        except Late as e:                             # late is a refusal of the run, not a reason for one more picture
            self.conn.refuse(str(e))
            return
        except Exception as e:
            W, self.W_error = None, str(e)
            self.events.append((round(t, 3), 'wrist estimate refused: %s' % e))
            self.log('run B at %.3f s: wrist estimate refused: %s' % (t, e))
            if leg == 2 and tick(t) + 2 + tick(self.w_slot_s) > tick(self.conn.flow.stop_image_due):
                self.conn.refuse('wrist estimate at the 0.20 m stop refused; no time for one more picture (the standstill is planned until %.3f s)' % self.conn.flow.stop_image_due)
                return
        pic, self.pic, self.job = self.pic, None, None
        if not call(t, W, pic['shift'], pic['t']):
            return
        self.W, self.W_error = W, ''
        self.t_image = t
        self.job = self._submit('correction, leg %d' % leg, t, self.c_slot_s, self.p['correct'], self.conn.flow.paths, list(self.conn.flow.base_shift), W, t,
                                leg=leg, q_now=None if leg == 1 else [float(v) for v in self.conn.flow.q_stop],
                                t_start=RBF.row0_time(t, self.conn.flow.c_ticks))

    def _corrected(self, t, leg):
        """At the slot end: the finished correction goes to the flow with the time of its call, and row 0 is commanded at this tick."""
        if not self.job.ready(t):
            return
        if not (self.conn.correct if leg == 1 else self.conn.correct_stop)(self.t_image):
            return
        self.job = None
        path = self.conn.flow.correct_result['path']
        rows = path_rows(path['t'], path['q'], len(self.track.q))
        if rows is None:
            self._fault('corrected path of leg %d: rows invalid' % leg)
            return
        t_rows, q_rows = rows
        jump = float(np.abs(q_rows[0] - self.track.q).max())
        if jump > JOIN_RAD:
            self.conn.refuse('corrected path of leg %d starts %.2f mrad from the held target (limit %.1f mrad)' % (leg, 1e3 * jump, 1e3 * JOIN_RAD))
            return
        if self.legs_job is not None:
            self._fault('leg law table of the legs: its slot has not ended at the start of leg %d' % leg)
            return
        if leg == 1:                                  # the rows end at the stop: leg 2 is played only from its own correction
            n, given = int(path['stop_row']) + 1, self.conn.flow.correct_result.get('t_to_stop_s')
            if not 2 <= n <= len(t_rows):
                self._fault('corrected path of leg 1: stop_row %d of %d rows' % (n - 1, len(t_rows)))
                return
            real = (tick(t) - tick(self.t_image)) / RBF.TICK_HZ + float(t_rows[n - 1] - t_rows[0])
            if given is None or not abs(real - float(given)) <= STOP_TIME_TOL_S:
                self._fault('corrected path of leg 1: stop_row is reached %.3f s after the estimate, the planner says %s' % (real, given))
                return
            t_rows, q_rows = t_rows[:n], q_rows[:n]
            self.t_stop = float(t_rows[-1] - t_rows[0])
        self.path = path
        self.track.play(t, t_rows, q_rows, 'leg%d' % leg)
        self.t_rest_arm = None

    def summary(self):
        return dict(state=self.conn.state, reason=self.conn.reason, refused_in=self.refused_in, events=list(self.events), jobs=[dict(j.rec) for j in self.jobs],
                    slots=dict(self.conn.flow.slots), late=self.late, label=self.label, inputs=[list(x) for x in INPUTS], own_inputs=list(OWN_INPUTS),
                    flow_log=[[str(v) if not isinstance(v, (int, float, str, type(None))) else v for v in e] for e in self.conn.flow.log])
