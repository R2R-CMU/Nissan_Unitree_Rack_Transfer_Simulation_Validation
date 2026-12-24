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
    arm stays with the carry's own hold. Older rules come first and end the run at once, without this hold: in the
    continuation sensor values that are not finite and the tilt alarm (the robot falls), in the carry a failure of the navigation, and a sign of its
    placing path (placing_started).
  * A law whose output is not usable (error, not finite, all zero) is a refusal by name; the last usable torque or the take-over law goes on.
  * NO simulator truth. INPUTS is the complete list of what reaches this module; a sensor feed with any other field is refused by name.
"""
import os
import re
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

PLAN_SLOT_S = CHECK_SLOT_S = LAW_SLOT_S = 6.0      # nominal plan, row check and leg table of stage 1 start in the same tick and one processor does them one after the other: the slot is that of their sum
                               # (24 sums at normal load: largest 4.36 s, 95 % below 4.30 s, times 1.3 = 5.58 s). The table of the legs has it too: it starts with stage 1 and ends before picture 1
DOCK_SLOT_S = 3.5              # slot of the wrist estimate of the walk-end picture (the budget of the walk-end job), with the H law of the take-over and the head pictures of the rest pose at the same time: largest of 24 sums 2.66 s, 95 % below 2.52 s, times 1.3 = 3.27 s
FRAME_WAIT_S = 0.1             # a requested wrist picture arrives within this time, or it counts as missing
REST_SLOT_S = 0.10            # rest pose: usable this long after the head picture that completes it (one picture interval)
STOP_PICTURE_LATEST_S = 1.49   # picture at the 0.20 m stop: asked for at the latest then (hangs together with the drift rule and with STOP_STAND_S); later it is a refusal by name. The one new picture: until the latest picture time that leg 1 is planned for
PICTURE_TICKS = 2              # a picture is taken this many ticks after its request (dry run A: gate 30.560 s, picture 30.562 s)
START_GAP_RAD = 1e-3           # measured joints against row 0 of stage 1 (bench: 1 mrad)
START_CMD_RAD = 5e-4           # command minus state at the arm start (bench: 0.5 mrad)
JOIN_RAD = 5e-4                # row 0 of a corrected path against the held target
GAP_BLEND_S = 1.5              # the start gap leaves the target over this time (smoothstep), as the leg law blends in
STOP_RAMP_S = 0.05             # target speed to zero after a refusal or alarm (bench)
STOP_TIME_TOL_S = 0.02         # stop_row against t_to_stop_s of the planner (its start time is rounded up to 10 ms)
BACK_SPEED = 0.5               # way back to the waiting point: mean path speed (bench)
HOLD_AFTER_S = 3.0             # hold after a refusal (bench)
STOP_STAND_S = 5.0             # refused at the 0.20 m stop: the run ends this long after the STOP, or where the plan of leg 1 ends if that is earlier,
HOLD_MIN_S = 0.5               # but not before this time after the last refusal (coordinator, 23 Dec)
ROW0_LATE_S = 0.01             # row 0 of a corrected leg: its planned time is rounded up to 10 ms, so it may come up to one grid step after the slot
END_HOLD_S = RBF.END_STILL_S   # standstill at full depth, the one that leg 2 is planned for; then the run ends
CAP_S = 90.0                   # longest time from the take-over to the end
TIME_MARK = 'COMPUTING TIME EXCEEDED'
AFTER_STOP = ('stop_image', 'correct_stop', 'done')


WALK_S = 45.0                  # latest take-over that the run length of the engine allows for (dry run A: 31.1 s, four legs: about 35 s)


# Waiting times before a picture: how long the part goes on turning in the resting hand is not seen by the robot. No default: the values come from contact
# runs with the finger gains of the live control. (setting, name, largest allowed value, meaning)
WAITS = (('TRIM_RUN_B_PICTURE_AFTER_S', 'picture_after_s', 15.0, 'from the stop of the arm at the waiting point to its picture'),
         ('TRIM_RUN_B_STOP_PICTURE_AFTER_S', 'stop_picture_after_s', STOP_PICTURE_LATEST_S, 'from the 0.20 m stop to its picture, at the earliest'))
WAIT_MIN_S = 0.3               # window of the rest rule


def wait_rules(env):
    out = {}
    for key, name, largest, what in WAITS:
        if not env.get(key):
            raise ValueError('TRIM_RUN_B=1 needs %s (time %s; no default)' % (key, what))
        try:
            v = float(env[key])
        except ValueError:
            v = float('nan')
        if not WAIT_MIN_S <= v <= largest:
            raise ValueError('%s must be %.2f to %.2f s (got %r)' % (key, WAIT_MIN_S, largest, env[key]))
        out[name] = v
    return out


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
    for k in ('TRIM_WAIST_AFTER_WALK', 'TRIM_HOLD_GAINS'):
        need(k, ('',), 'the arm law of run B uses the gains of the table; this switch is not wired')
    need('TRIM_CARRY_GRIP_EFFORT', ('', '0'), 'the fingers stay on the hold of the carry; this switch changes their targets')
    for name in ('LQR_ROUTE', 'PUSH_N', 'PUSH_T', 'TRIM_INSERT_RETARGET_FN'):
        need(name, ('', '0') if name == 'PUSH_N' else ('',), 'a development switch of other programs; it is not in the record of the run')
    need('TRIM_SENSOR_NOISE', ('',), 'exact sensors only: the gyro bias of the rest rule is zero and its measurement at an earlier standstill is not wired')
    need('TRIM_RUN_B_LATE', ('', 'refuse', 'mark'), "late results: refused; 'mark' only for a run registered as a test of the mechanism")
    try:
        cap = float(env.get('TRIM_RUN_B_CAP_S', CAP_S))
    except ValueError:
        cap = float('nan')
    if not 40.0 <= cap <= 180.0:
        raise ValueError('TRIM_RUN_B_CAP_S must be 40 to 180 s (got %r)' % env.get('TRIM_RUN_B_CAP_S'))
    return dict(wait_rules(env), cap_s=cap, late=env.get('TRIM_RUN_B_LATE') or 'refuse', run_s=cap + max(HOLD_AFTER_S, STOP_STAND_S) + 1.0)


def memory_rule(env):
    """The slots were measured with numpy's huge memory pages switched off (NUMPY_MADVISE_HUGEPAGE=0): with them a calculation can wait for seconds while the system makes room for
    a page. numpy reads the setting once at its start, therefore numpy itself is asked, too. Raises ValueError by name."""
    if env.get('NUMPY_MADVISE_HUGEPAGE') != '0':
        raise ValueError('TRIM_RUN_B=1 needs NUMPY_MADVISE_HUGEPAGE=0, as in the timing measurement (got %r)' % env.get('NUMPY_MADVISE_HUGEPAGE'))
    if np._core.multiarray._get_madvise_hugepage():
        raise ValueError('numpy uses huge memory pages in this process, although NUMPY_MADVISE_HUGEPAGE=0 is set (set after the start of numpy?)')


def cpu_rule(env):
    """The slots were measured on certain processors. TRIM_RUN_B_CPUS names them ('0-15'), and this process must be pinned to exactly these: asked from the system, not
    taken from the setting. Raises ValueError by name. Returns the text."""
    text = env.get('TRIM_RUN_B_CPUS') or ''
    if not re.fullmatch(r'\d+(-\d+)?(,\d+(-\d+)?)*', text):
        raise ValueError('TRIM_RUN_B_CPUS must name the processors of the timing measurement, as 0-15 (got %r)' % text)
    want = {k for part in text.split(',') for k in range(int(part.split('-')[0]), int(part.split('-')[-1]) + 1)}
    have = os.sched_getaffinity(0)
    if want != have:
        raise ValueError('process not pinned to the processors of the timing measurement: TRIM_RUN_B_CPUS=%s, this process may use %s' % (text, sorted(have)))
    return text


def length_rule(env, run_s):
    """The engine must simulate until the end of run B; raises ValueError by name."""
    ticks, need = int(env.get('TRIM_TRANSFER_TICKS', '90000')), int(round(1000 * (WALK_S + run_s)))      # engine default: 90 s
    if ticks < need:
        raise ValueError('TRIM_TRANSFER_TICKS (%d) ends the simulation inside run B; at least %d needed' % (ticks, need))


def wrist_feed(obs):
    """Fields of the sensor feed for a wrist picture: picture, its time stamp, and the encoders of the same tick. Empty without a picture."""
    if getattr(obs, 'wrist_depth', None) is None:
        return {}
    return dict(wrist_depth=np.array(obs.wrist_depth, copy=True), wrist_t=float(obs.wrist_frame_s), wrist_joints=np.array(obs.joints, float, copy=True))


def placing_started(carry):
    """Name of the first sign that the older placing path of the carry has started ('' for none). It closes the fingers further and moves the arm by its own
    plan, so it must not run beside run B."""
    for k in ('place', 'place_status', 'level_gate', '_left', '_base_gate'):
        if getattr(carry, k, None) is not None:
            return 'self.%s is set' % k
    if getattr(carry, '_hook_stand', False):
        return 'its stand has started'
    return "navigation is in the stage 'docked'" if carry.nav.stage == 'docked' else ''


def finger_hold(carry):
    """(joint names, targets in rad, feed-forward in Nm) with which the carry holds the right-hand fingers at this tick."""
    h = carry.hand_idx
    return [carry.m.joint(int(carry.m.actuator_trnid[i, 0])).name for i in h], np.array(carry.target[h], float), np.array(carry.ff[h], float)


def further_picture(carry, t):
    """Pictures after the first one (the usual one at the gate, asked for by the carry itself) go to the engine with their number, from 2 on."""
    if not getattr(carry, '_wrist_asked', False) or not getattr(carry._cont, 'wrist_request', False):
        return
    carry._wrist_n = getattr(carry, '_wrist_n', 1) + 1
    carry.wrist_out, carry._cont.wrist_request = carry._wrist_n, False
    carry.events.append([round(t - carry.t_hold, 3), 'run B: wrist picture %d requested' % carry._wrist_n])


def smoothstep(u):
    u = min(max(float(u), 0.0), 1.0)
    return u * u * (3.0 - 2.0 * u)


EVENT_STATES = ('rest', 'plan', 'stage1', 'correct', 'entry', 'stop_image', 'correct_stop', 'back_out', 'done', 'refused')   # 'rest' is the take-over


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


class Late(RBF.RuleRefusal):
    """A result that was not there in its slot."""


def free_gb():
    """Memory that the system can still give (MemAvailable)."""
    with open('/proc/meminfo') as f:
        return next(int(x.split()[1]) for x in f if x.startswith('MemAvailable:')) / 1048576.


REST_JOB = 'rest pose (all head pictures so far)'


def on_one_processor(work):
    """End of every calculation when one processor does all of them. work: (start, end of its slot, seconds) in simulated time. The nearest end of a slot goes
    first (the first of the list when equal), also when a longer calculation has to be interrupted for it."""
    left, end = [float(w[2]) for w in work], [None] * len(work)
    now = min((w[0] for w in work), default=0.)
    while None in end:
        ready = [i for i, w in enumerate(work) if end[i] is None and w[0] <= now + 1e-9]
        later = min((w[0] for i, w in enumerate(work) if end[i] is None and w[0] > now + 1e-9), default=float('inf'))
        if not ready:
            now = later
            continue
        i = min(ready, key=lambda k: (work[k][1], k))
        run = min(left[i], later - now); left[i] -= run; now += run
        if left[i] <= 1e-9:
            end[i] = now
    return end


def timetable(recs, fits, law):
    """Seconds from the start to the end of each calculation when one processor does all of them. recs: records of the slot jobs; fits: (time, seconds) of the
    head pictures, all of them have to be done in the slot of the rest pose; law: (start, slot, seconds) of the take-over law or None. Returns (list as recs, None
    where the time is not known yet; that of the law or None). Not in it: what the control tick calculates itself."""
    rest = next((r for r in recs if r['name'] == REST_JOB), None)
    due = float('inf') if rest is None else rest['t_start'] + rest['slot_s']
    known = [k for k, r in enumerate(recs) if r is not rest and r['wall_s'] is not None]
    work = [(recs[k]['t_start'], recs[k]['t_start'] + recs[k]['slot_s'], recs[k]['wall_s']) for k in known] + [(t, due, s) for t, s in fits]
    end = on_one_processor(work + ([] if law is None else [(law[0], law[0] + law[1], law[2])]))
    out = [None] * len(recs)
    for k, e in zip(known, end):
        out[k] = e - recs[k]['t_start']
    if rest is not None:
        out[next(k for k, r in enumerate(recs) if r is rest)] = max([0.] + [e - rest['t_start'] for e in end[len(known):len(known) + len(fits)]])
    return out, None if law is None else end[-1] - law[0]


class SlotJob:
    """One calculation with a fixed slot in simulated time: started at t, its result is taken at t + slot_s. pool None: calculated at the
    start (the simulated clock stands still); otherwise in the given executor. The real computing time counts from the start call."""

    def __init__(self, name, t, slot_s, fn, args=(), kw=None, pool=None):
        self.name, self.t, self.slot_s, self.args, self.kw = name, float(t), float(slot_s), tuple(args), dict(kw or {})
        self.due = tick(t) + tick(slot_s)
        self.value = self.error = None
        self.finished = False
        self.rec = dict(name=name, t_start=self.t, slot_s=self.slot_s, wall_s=None, done_s=None, cpu_s=None, late=False, outcome='running',
                        load=os.getloadavg()[0], free_gb=free_gb())         # state of the computer at the start: the slots hold only in the measured range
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

    def take(self, late='refuse', done_s=None):
        """The result at the slot end. Raises Late, or the exception of the calculation. done_s: seconds from the start to the end when one processor
        also does what runs at the same simulated time (timetable); None: nothing else runs."""
        if not self.finished:
            self.rec['late'] = True
            self.rec['outcome'] = 'late: not finished at the slot end'
            raise Late('%s late: not finished %.3f s after its start' % (self.name, self.slot_s))
        done = self.rec['done_s'] = self.rec['wall_s'] if done_s is None else max(done_s, self.rec['wall_s'])
        if done > self.slot_s:
            text = 'late: computing time %.3f s%s, slot %.3f s' % (self.rec['wall_s'], '' if done < self.rec['wall_s'] + 5e-4 else ', done %.3f s after its start because of others at the same time' % done, self.slot_s)
            self.rec['late'] = True                  # stays, also when the result is a refusal
            self.rec['outcome'] = text
            if late != 'mark':
                raise Late('%s %s' % (self.name, text))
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
      plan_state(stage1, record, joints, imu) -> state of the planner
      stage1_check(stage1, state, W) -> distances per rule; raises PathRefusal when stage 1 breaks a rule at the measured stand
      base_shift(paths, joints, imu) -> 6 values, called at the picture tick; base_anchor(record, joints, imu) once at the rest record
      feedforward(joints, rates, gyro, imu, W) -> 8 torques
      still       add(t, joints, gyro) at every tick, measure() -> dict(ok, wrist_mm_s, gyro_deg_s) or None, clear()   (run_b_parts.StandStill)
      legs        None (the take-over law stays on) or the path law (run_b_parts.PathLaw): jobs build(stage1, joints, imu, W) and
                  build_legs(built, path); start(t, s, u_prev, built) once with stage 1, extend(table of the legs), torque(t, s, seg, clock, length)
      guard       None or callable(t, s, tau_arm, q_cmd) -> bool
      arm_q, arm_v   indices of the 8 path joints in joints and rates;  arm_gain (kp, kd), arm_lim
      held_q      indices (in joints) of joints that the hold law of the carry holds and the planner wants measured: for leg 2 they follow the
                  8 commanded joints in q_now, read at the tick of the second picture (planner v18: waist roll)
    """
    PARTS = ('plan', 'correct', 'rest', 'dock_fit', 'picture_fit', 'stage1', 'stage1_check', 'plan_state', 'base_shift', 'base_anchor', 'feedforward', 'still', 'legs', 'guard', 'takeover_late', 'takeover_law',
             'arm_q', 'arm_v', 'arm_gain', 'arm_lim', 'held_q')

    def __init__(self, parts, flag=None, slots=None, late='refuse', cap_s=CAP_S, pool=None, log=print, label='', picture_after_s=None, stop_picture_after_s=None):
        missing = [k for k in self.PARTS if k not in parts] + [k for k in self.PARTS if k not in ('legs', 'guard') and k in parts and parts[k] is None]
        if missing:
            raise ValueError('run B live driver: parts missing: %s' % ', '.join(missing))
        if late not in ('refuse', 'mark'):
            raise ValueError('run B live driver: late must be refuse or mark (got %r)' % (late,))
        self.waits = dict(picture_after_s=picture_after_s, stop_picture_after_s=stop_picture_after_s)
        for k, v in self.waits.items():
            if v is None or not 0. < float(v) < 60.:
                raise ValueError('run B live driver: %s missing or not a time (got %r)' % (k, v))
        self.p = dict(parts)
        self.late, self.cap_s, self.pool, self.log, self.label = late, float(cap_s), pool, log, label
        self.conn = RC.make_connection(self._plan_result, self._correct_result, flag, slots)
        self.w_slot_s = self.conn.flow.w_ticks / RBF.TICK_HZ
        self.c_slot_s = {leg: v / RBF.TICK_HZ for leg, v in self.conn.flow.c_ticks.items()}      # leg -> correction slot
        self.events, self.jobs = [], []
        self.told = 0
        self.wrist_request = False                    # read and cleared by the caller: one wrist picture, please
        self.frame = None                             # the newest wrist picture not yet used: (t, depth, joints)
        self.t0 = self.t_end = self.track = self.arm = self.path = None
        self.W = None                                 # last accepted wrist estimate of this carry
        self.W_error = ''                             # why the last wrist estimate was refused
        self.rest_seen = None                         # (joints, attitude) of the tick at which the rest record was accepted
        self.errors = []                              # failed wrist fits and missing pictures, also when the second picture was good: [time, text]
        self.end_kind = None                          # of a refusal: 'rule' (a named limit, also of the driver), 'error' (of the program) or 'alarm' (contact guard); for the evaluation
        self.fault = False                            # the refusal comes from the driver itself (error, alarm, or one of its own limits), not from planner or estimate: only for the words of the end
        self.W_ff = None                              # estimate used for the part weight: fixed at the arm start, no torque step at a new picture
        self.check_job = self.check = None            # row check of stage 1 at the measured stand
        self.law_job = self.legs_job = None           # tables of the leg law
        self.job = self.dock_job = self.pic = None    # pic: dict(t_req) while a picture is awaited, then dict(t, shift)
        self.stage1_start = None                      # what was measured at the start of stage 1
        self.rest_at_stop = None                      # what the rest rule measured when the second picture was asked for
        self.t_rest_arm = None                        # tick time at which the target came to rest
        self.arm_run = False
        self.state_seen = None
        self.hold_from = None
        self.record = None
        self.played, self.estimates = [], []          # for the record: rows given to the arm, accepted part poses
        self.stop_max = None                          # longest time from the stop to the second picture that the plan of leg 1 covers
        self.shots = []                              # wrist pictures as the fits got them (filled by the assembly, saved at the end)
        self.rest_job, self.rest_fits = None, []      # rest pose with its slot; (time, computing time) of the head pictures
        self.takeover_law = None                      # (start, slot, computing time) of the H law of the take-over
        self.W_before = None                          # estimate before the last one
        self.fingers = None                           # hold of the right-hand fingers by the carry (record only)
        self.takeover_late = ''                       # the H law of the take-over was not ready in its slot
        self.first_refusal = {}                       # leg: why its first correction was refused, if a new picture was taken after it
        self.takeover_good = self.q_good = None       # last usable torque of the take-over law, last usable target
        self.fallback = None                          # (t, difference) after an error of the leg law: the take-over law drives the legs
        self.refused_in = None                        # flow state in which the refusal came

    def _take(self, job):
        """Result of a calculation at the end of its slot: in time only if one processor would also have done everything else of the same simulated time."""
        done = timetable([j.rec for j in self.jobs], self.rest_fits, self.takeover_law)[0]
        return job.take(self.late, next(d for j, d in zip(self.jobs, done) if j is job))

    # ---- the connection fetches finished results ----------------------------------------------------------------------------------
    def _plan_result(self, state, W0):
        return self._take(self.job)

    def _correct_result(self, paths, base_shift, W, t_image, leg=1, q_now=None, t_start=None):
        j = self.job; a, k = j.args, j.kw
        same = (a[0] is paths and np.array_equal(a[1], base_shift) and np.array_equal(a[2], W) and a[3] == t_image and k['leg'] == leg
                and k['t_start'] == t_start and (k['q_now'] is None) == (q_now is None) and (q_now is None or np.array_equal(k['q_now'], q_now)))
        if not same:
            raise RuntimeError('the finished correction was calculated for other inputs')
        return self._take(j)

    def new_events(self):
        """Names of the states entered since the last call (for the engine's evaluation rows; nothing comes back)."""
        n, self.told = self.told, len(self.events)
        return [str(e[1]) for e in self.events[n:] if e[1] in EVENT_STATES]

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
        was, w0 = r.state(), time.perf_counter()
        r(t, joints, leg_done, state, feed)
        spent = time.perf_counter() - w0
        if 'feeding' in (was, r.state()) and feed is not None and feed.get('depth') is not None and spent > 5e-4:      # a picture that was fitted: from the feet gate to the acceptance. Later the hook does nothing; a pause that the system makes there is no fit
            self.rest_fits.append((float(t), spent))
        if feed is None:
            return
        if self.rest_job is None and r.state() == 'accepted':
            self.rest_seen = (np.array(joints, float), np.array(feed['imu'], float))
            self.rest_job = SlotJob(REST_JOB, t, REST_SLOT_S, r.record)
            self.rest_job.rec['wall_s'] += self.rest_fits[-1][1] if self.rest_fits else 0.; self.jobs.append(self.rest_job)      # with the fit of the last picture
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
            self._fault('time limit: %.0f s after the take-over' % self.cap_s, rule=True)
        try:
            if tick(t) == tick(self.t0):              # the H law is built by the continuation, with a slot of its own
                self.takeover_late, self.takeover_law = str(self.p['takeover_late']() or ''), self.p['takeover_law']()
                done = timetable([j.rec for j in self.jobs], self.rest_fits, self.takeover_law)[1]
                if not self.takeover_late and done is not None and done > self.takeover_law[1]:
                    self.takeover_late = 'computing time %.3f s, done %.3f s after its start because of others at the same time, slot %.3f s' % (self.takeover_law[2], done, self.takeover_law[1])
                if self.takeover_late and self.late != 'mark':
                    self._fault('leg law of the take-over late: %s' % self.takeover_late, rule=True)
            self._advance(t, s, q, qd, legs_before, arm_before)
        except Exception as e:                        # never into the control tick
            self._fault('driver error in state %s: %s: %s' % (self.conn.state, type(e).__name__, e))
        self._note_state(t)
        arm = q_cmd = None
        if self.conn.state == 'plan' or self.arm_run and self.conn.state in ('entry', 'stop_image', 'correct_stop'):      # before stage 1 and before the second picture; without a gap: a refused correction at the stop asks at once for a new picture
            try:
                self.p['still'].add(t, joints, gyro)
            except Exception as e:
                self._fault('rest rule %s: %s: %s' % ('before stage 1' if self.conn.state == 'plan' else 'at the 0.20 m stop', type(e).__name__, e))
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

    def _fault(self, reason, rule=False):
        """Refusal because of an error or a limit of the driver (rule: a named limit, no error of the program)."""
        if self.conn.state != 'refused':
            self.fault = True
            self.conn.refuse(reason, rule)

    def _refuse_for(self, text, e):
        """Refusal because of the exception e: a rule keeps its own words, anything else is an error and says its type."""
        rule = RBF.is_rule(e)
        self.conn.refuse('%s%s%s' % (text, '' if rule else type(e).__name__ + ': ', e), rule)

    def _note_state(self, t):
        """Logs a new state; a refusal starts the hold here, wherever it came from."""
        st = self.conn.state
        if st == 'refused' and self.hold_from is None:
            self.hold_from = t
            self.end_kind = self.end_kind or ('rule' if self.conn.flow.refused_by_rule and not self.errors else 'error')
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
            self.end_kind = 'alarm' if self.fault else None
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

    def note_fingers(self, carry):
        """Record only: finger targets and feed-forward at the take-over and their largest change until the end (0 expected)."""
        if self.t0 is None or 'error' in (self.fingers or {}):
            return
        try:
            self._note_fingers(*finger_hold(carry))
        except Exception as e:                        # only a record: never in the way of the control tick
            self.fingers = dict(error='%s: %s' % (type(e).__name__, e))

    def _note_fingers(self, names, target, ff):
        if self.fingers is None:
            self.fingers = dict(names=list(names), target_rad=target.tolist(), feed_forward_nm=ff.tolist(), largest_target_change_rad=0., largest_feed_forward_change_nm=0., ticks=0)
        f = self.fingers; f['ticks'] += 1
        for k, now, first in (('largest_target_change_rad', target, f['target_rad']), ('largest_feed_forward_change_nm', ff, f['feed_forward_nm'])):
            f[k] = max(f[k], float(np.abs(now - np.array(first)).max()))

    def _stop_latest(self):
        """Ticks after the stop at which the wait for rest ends. After a refused estimate or correction the first limit has passed already: then until the
        latest picture time that leg 1 is planned for."""
        if not self.conn.flow.retries['image_stop']:
            return tick(STOP_PICTURE_LATEST_S)
        if self.stop_max is not None:
            return tick(self.stop_max) - PICTURE_TICKS
        return tick(self.conn.flow.stop_image_due) - tick(self.w_slot_s) - tick(self.t_rest_arm)

    def _hold_end(self):
        """Tick at which the hold after a refusal ends. At the 0.20 m stop the part stands in the slot and goes on drifting in the hand; the plan of leg 1
        covers stop_max plus the two slots, counted from the stop. A way back out of the slot is not checked and not made."""
        if self.refused_in in ('stop_image', 'correct_stop') and self.t_rest_arm is not None:
            stood = STOP_STAND_S if self.stop_max is None else min(STOP_STAND_S, self.stop_max + self.w_slot_s + self.c_slot_s[2])
            return max(tick(self.t_rest_arm) + tick(stood), tick(self.hold_from) + tick(HOLD_MIN_S))
        return tick(self.hold_from) + tick(HOLD_AFTER_S)

    def _end(self, t):
        """Reason of the end, or ''. The marks of late results and the label of the inputs are always part of it."""
        tail = ''
        if self.conn.state == 'refused' and not self.fault and self.W_error and self.refused_in in ('stage1', 'stop_image'):
            tail += '; last wrist estimate: ' + self.W_error
        leg = {'stage1': 1, 'correct': 1, 'stop_image': 2, 'correct_stop': 2}.get(self.refused_in)
        if self.conn.state == 'refused' and leg in self.first_refusal:
            tail += '; first refusal of leg %d: %s' % (leg, self.first_refusal[leg])
        if self.late == 'mark' and (self.takeover_late or any(j.rec['late'] and j.finished for j in self.jobs)):      # a late result was used or read
            tail += '; %s: does not count as a successful insertion' % TIME_MARK
        if self.label:
            tail += '; ' + self.label
        if self.conn.state == 'refused':
            if tick(t) < self._hold_end():
                return ''
            if self.refused_in in AFTER_STOP and not self.fault:
                return 'run B stopped by name in the slot, part held, NOT placed (%s): %s%s' % (
                    'on the way to full depth' if self.refused_in == 'done' else 'at the 0.20 m stop', self.conn.reason, tail)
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
                self.p['legs'].extend(self._take(job))
            except Exception as e:
                self._fault('leg law table of the legs: %s%s' % ('' if RBF.is_rule(e) else type(e).__name__ + ': ', e), rule=RBF.is_rule(e))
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
            self.conn.refuse('rest pose: %s' % st, st == 'not_measured')
            return
        rec = None
        if self.rest_job is not None and self.rest_job.ready(t):
            try:
                rec = self._take(self.rest_job)
            except Late as e:
                self.conn.refuse('rest pose: %s' % e, True)
                return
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
                self.W = pose_4x4(self._take(self.dock_job), 'result')
            except Exception as e:
                self._refuse_for('wrist estimate of the dock picture: ', e)
                return
        if self.job is None:
            state = self.p['plan_state'](self.p['stage1'], self.record, np.array(s[0], float), np.array(s[3], float))
            self.check_job = self._submit('stage 1 row check', t, CHECK_SLOT_S, self.p['stage1_check'], self.p['stage1'], state, self.W.copy())
            self.job = self._submit('nominal plan', t, PLAN_SLOT_S, self.p['plan'], state, self.W.copy())
            if self.p['legs'] is not None:
                self.law_job = self._submit('leg law table of stage 1', t, LAW_SLOT_S, self.p['legs'].build, self.p['stage1'], np.array(s[0], float),
                                            np.array(s[3], float), self.W.copy())
            return
        if not all(j is None or j.ready(t) for j in (self.job, self.law_job, self.check_job)):
            return
        rest = self.p['still'].measure()               # the 0.3 s up to now; stand, row check and leg table are as old as the plan slot
        if rest is None or not rest['ok']:
            self.conn.refuse('start of stage 1: ' + ('no rest measurement of the last 0.3 s' if rest is None else 'the robot is not at rest: wrist against the feet %.2f / %.2f mm/s, mean gyro %.3f deg/s'
                                                     % (*rest['wrist_mm_s'], rest['gyro_deg_s'])), rest is not None)
            return
        try:
            self.check = self._take(self.check_job)
        except Exception as e:
            self._refuse_for('row check of stage 1: ', e)
            return
        if not self.conn.plan(t, *self.job.args):
            return
        self.job = None
        self.p['still'].clear()                        # measured anew before the second picture
        self.stage1_start = dict(t=float(t), rest=dict(rest), wrist_estimate_age_s=float(t) - self.dock_job.rec['t_start'],
                                 base_shift=np.asarray(self.p['base_shift'](self.conn.flow.paths, s[0], s[3]), float).tolist())      # movement of the stand since the plan (m, rad); its limits are those of the leg law start
        s1 = self.p['stage1']; self.W_ff = self.W.copy()
        if path_rows(s1['t'], s1['q'], len(q)) is None:
            self._fault('stage 1: rows invalid')
            return
        self.arm = ArmLaw(*self.p['arm_gain'], self.p['arm_lim'], self.p['feedforward'])
        why = self.arm.start(t, s1['q'][0], q, qd, s + (self.W_ff,), arm_before) if arm_before is not None else 'arm start: no applied arm torque'
        if why:
            self.conn.refuse(why, '(limit ' in why)
            return
        track = Track(s1['q'][0])
        if self.p['legs'] is not None:                # both hand-overs at this tick, each from the last applied torque
            try:
                built = self._take(self.law_job)
                self.p['legs'].start(t, s, np.array(legs_before, float), built)
            except Exception as e:
                self._fault('leg law of stage 1: %s%s' % ('' if RBF.is_rule(e) else type(e).__name__ + ': ', e), rule=RBF.is_rule(e))
                return
            moved = getattr(self.p['legs'], 'grip_moved', None)
            if moved is not None:
                self.events.append((round(t, 3), 'fingers of the grip moved %.1f mrad since the leg table was made' % (1e3 * moved)))
            self.legs_job = self._submit('leg law table of the legs', t, LAW_SLOT_S, self.p['legs'].build_legs, built, self.conn.flow.paths['path'])
        track.play(t, s1['t'], s1['q'], 'stage1')
        self._note_rows(t, 'stage1', s1['t'], s1['q'])
        self.track, self.arm_run, self.q_good = track, True, track.q.copy()

    def _picture(self, t, s, leg):
        """Picture, wrist estimate and base shift, then the correction job. leg 1: at the waiting point; leg 2: at the 0.20 m stop."""
        call = self.conn.picture if leg == 1 else self.conn.picture_stop
        if self.pic is None:
            if not self.track.at_rest or self.t_rest_arm is None:
                return
            waited = tick(t) - tick(self.t_rest_arm)
            if leg == 2:
                rest = self.p['still'].measure()
                if waited < tick(self.waits['stop_picture_after_s']) or not (rest is not None and rest['ok']):
                    if waited >= self._stop_latest():
                        self.conn.refuse('not at rest for the second picture %.2f s after the stop: %s' % (waited / RBF.TICK_HZ, 'no measurement' if rest is None else
                                         'wrist against the feet %.2f / %.2f mm/s, mean gyro %.3f deg/s' % (*rest['wrist_mm_s'], rest['gyro_deg_s'])), rest is not None)
                    return
                if self.stop_max is not None and (waited + PICTURE_TICKS) / RBF.TICK_HZ > self.stop_max + 1e-9:
                    self.conn.refuse('second picture %.3f s after the stop, leg 1 is planned for %.3f s at the most' % (waited / RBF.TICK_HZ, self.stop_max), True)
                    return
                self.rest_at_stop = dict(rest, waited_s=waited / RBF.TICK_HZ)
            elif waited < tick(self.waits['picture_after_s']):
                return
            self.frame = None                         # an older picture is never used
            self.wrist_request, self.pic = True, dict(t_req=t)
            return
        if 't' not in self.pic:
            if self.frame is not None and tick(self.frame[0]) >= tick(self.pic['t_req']):
                tp, depth, j = self.frame
                self.frame = None
                self.pic.update(t=tp, held=[float(j[k]) for k in self.p['held_q']], shift=np.array(self.p['base_shift'](self.conn.flow.paths, s[0], s[3]), float))
                self.job = self._submit('wrist estimate, picture %d' % leg, tp, self.w_slot_s, self.p['picture_fit'], depth, j, self.W.copy(), tp)
            elif tick(t) - tick(self.pic['t_req']) > tick(FRAME_WAIT_S):
                self.events.append((round(t, 3), 'no wrist picture within %.1f s' % FRAME_WAIT_S)); self.errors.append(self.events[-1])
                t_req, self.pic = self.pic['t_req'], None
                call(t, None, None, t_req)            # the flow allows one more picture, then it refuses
            return
        if not self.job.ready(t):
            return
        try:
            W = pose_4x4(self._take(self.job), 'result')
        except Late as e:                             # late is a refusal of the run, not a reason for one more picture
            self.conn.refuse(str(e), True)
            return
        except Exception as e:
            W, self.W_error = None, str(e) if RBF.is_rule(e) else '%s: %s' % (type(e).__name__, e)
            if not RBF.is_rule(e):
                self.errors.append((round(t, 3), self.W_error))
            self.events.append((round(t, 3), 'wrist estimate refused: %s' % self.W_error))
            self.log('run B at %.3f s: wrist estimate refused: %s' % (t, self.W_error))
            if leg == 2 and tick(t) + 1 + PICTURE_TICKS + tick(self.w_slot_s) > tick(self.conn.flow.stop_image_due):      # request at the next tick
                self.conn.refuse('wrist estimate at the 0.20 m stop refused; no time for one more picture (the standstill is planned until %.3f s)' % self.conn.flow.stop_image_due, True)
                return
        pic, self.pic, self.job = self.pic, None, None
        if not call(t, W, pic['shift'], pic['t']):
            return
        self.W_before, self.W, self.W_error = self.W, W, ''
        self.estimates.append(dict(leg=leg, t_picture=float(pic['t']), t=float(t), W=W.tolist(), base_shift=[float(v) for v in pic['shift']]))
        self.t_image = t
        if leg == 2:                                  # the 8 commanded joints of the stop, then the measured ones of the planner
            self.conn.flow.set_stop_joints(list(self.conn.flow.q_stop)[:len(self.track.q)] + pic['held'])
        self.job = self._submit('correction, leg %d' % leg, t, self.c_slot_s[leg], self.p['correct'], self.conn.flow.paths, list(self.conn.flow.base_shift), W, t,
                                leg=leg, q_now=None if leg == 1 else [float(v) for v in self.conn.flow.q_stop],
                                t_start=RBF.row0_time(t, self.conn.flow.c_ticks[leg]))

    def _corrected(self, t, leg):
        """At the slot end: the finished correction goes to the flow with the time of its call, and row 0 is commanded at this tick."""
        if not self.job.ready(t):
            return
        if not (self.conn.correct if leg == 1 else self.conn.correct_stop)(self.t_image):
            if self.conn.state in ('stage1', 'stop_image'):      # a rule that depends on the part pose: one new picture and one new correction
                self.job, self.first_refusal[leg] = None, str(self.conn.flow.log[-1][2])
                self.W = self.W_before                # the refused pose is not the start of the next estimate
                text = 'leg %d refused, one new picture: %s' % (leg, self.first_refusal[leg])
                self.events.append((round(t, 3), text))
                self.log('run B at %.3f s: %s' % (t, text))
            return
        after = tick(t) - tick(self.t_image) - tick(self.c_slot_s[leg])
        if after > tick(ROW0_LATE_S):
            self.conn.refuse('row 0 of leg %d comes %.3f s after the end of its slot' % (leg, after / RBF.TICK_HZ), True)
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
            longest = self.conn.flow.correct_result.get('picture_max_s')
            self.stop_max = None if longest is None else float(longest)
            self.t_stop = float(t_rows[-1] - t_rows[0])
        self.path = path
        self.track.play(t, t_rows, q_rows, 'leg%d' % leg)
        self._note_rows(t, 'leg%d' % leg, t_rows, q_rows, self.conn.flow.correct_result)
        self.t_rest_arm = None

    def _note_rows(self, t, seg, t_rows, q_rows, result=None):
        """Rows as they are played from t on, and the planner's own values of a corrected leg."""
        r = dict(seg=seg, t0=float(t), t=[round(float(v) - float(t_rows[0]), 6) for v in t_rows], q=np.round(np.asarray(q_rows, float), 7).tolist())
        if result is not None:
            r.update({k: None if result.get(k) is None else float(result[k]) for k in ('t_to_x0_s', 't_to_stop_s', 't_to_stop_end_s', 'picture_max_s')})
            r['margins_mm'] = {str(k): None if v is None else float(v) for k, v in result['margins_mm'].items()}
        self.played.append(r)

    def save_pictures(self, folder):
        """run_b_pictures.npz: depth and joint angles of every wrist picture as the fit got them. The checksums taken at the fit are in the summary."""
        kept = [x for x in self.shots if 'depth' in x]
        np.savez(os.path.join(folder, 'run_b_pictures.npz'), **{'%s_%d' % (k, i): x[k] for i, x in enumerate(self.shots) if 'depth' in x for k in ('depth', 'joints')})
        return len(kept)

    def summary(self):
        return dict(end_kind=self.end_kind, errors=self.errors, rest_fits=self.rest_fits, takeover_law=self.takeover_law, processors=sorted(os.sched_getaffinity(0)), numpy_huge_pages=bool(np._core.multiarray._get_madvise_hugepage()), nice=os.nice(0), wrist_pictures=[{k: v for k, v in x.items() if k not in ('depth', 'joints')} for x in self.shots], state=self.conn.state, reason=self.conn.reason, waits=dict(self.waits), fingers=self.fingers, takeover_late=self.takeover_late, refused_in=self.refused_in, rest_at_stop=self.rest_at_stop, events=list(self.events), jobs=[dict(j.rec) for j in self.jobs],
                    played=list(self.played), estimates=list(self.estimates), first_estimate=None if self.W_ff is None else np.asarray(self.W_ff, float).tolist(),
                    row_check=self.check, stage1_start=self.stage1_start, rest_record=None if self.record is None else {k: np.asarray(v, float).tolist() for k, v in self.record.items() if k in ('x', 'y', 'z', 'yaw', 'attitude', 't')},
                    slots=dict(self.conn.flow.slots), late=self.late, label=self.label, inputs=[list(x) for x in INPUTS], own_inputs=list(OWN_INPUTS),
                    flow_log=[[str(v) if not isinstance(v, (int, float, str, type(None))) else v for v in e] for e in self.conn.flow.log])
