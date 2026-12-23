"""Post-leg stage (TRIM_TRANSIT_NOBACK with TRIM_SIDEWAYS_HANDOVER): a separate stage after the sideways leg.

Order: stop command, rest check (closeout.windowed_quiet), at least MIN_FITS accepted fits at rest (one per camera
frame), then hand over at once (the pelvis keeps twisting while SONIC stands; the handover time is in the result):
  - docked: the measured (range, lateral) is inside the REACH TABLE (trimstack/post_leg_reach.json, PRELIMINARY) and the
    yaw is within the tolerance: 5 deg, or 16 deg (PRELIMINARY) when the standing-controller hook is attached (then the target yaw is 0). Production has no hook yet (post_hook is never set), so the stage never docks in production; without a hook it fails after the measurement;
  - refused 'too far from the rack': range ABOVE the table (no destination approach and no forward correction yet);
  - failed (overshoot): range BELOW the table;
  - otherwise one sideways correction (at most CORR_MAX_M) toward the inner point of the nearest table edge (3 cm inside), then the same check;
  - after the second failure: failed with a reason. A rest that never comes fails after REST_TIMEOUT_S.
The correction speed and duration come from CORRECTION_TABLE, which is EMPTY on purpose: the walking controller moves in
whole steps, so the table must be filled from measured runs (a2a98b4317d02acab). With an empty table a correction is
refused with a reason. Pure logic: no simulator, no odometry truth; closeout's rest check and tolerance are called.
"""
import json
import math
import os
import statistics
from collections import deque

from . import closeout as _c
from . import standing_hook as _hook

MIN_FITS = 5                       # accepted fits at rest before the decision
CORR_MAX_M = 0.20                  # largest lateral error one correction leg may cover
# One source for the range numbers (coordinator 2026-12-23): the regain target of the continuation and the reach limits.
RANGE_TARGET_M = 0.45          # target range of the continuation's back-walk (inside the limits)
RANGE_LIMIT_MIN_M = 0.36       # lower reach limit (PRELIMINARY)
RANGE_LIMIT_MAX_M = 0.52       # upper reach limit (PRELIMINARY; 9332 0.485, 9314 0.52 pass; 9340 0.55 to 0.57 none)
assert RANGE_LIMIT_MIN_M < RANGE_TARGET_M < RANGE_LIMIT_MAX_M
YAW_TOL_RAD = math.radians(5.0)    # closeout yaw tolerance without the standing-controller hook
YAW_TOL_HOOK_RAD = math.radians(16.0)   # PRELIMINARY (coordinator 2026-12-23): 6 to 16 deg seen; run 2 (10 deg planned) decides
CORR_MARGIN_M = 0.03                    # a correction aims this far inside the table edge (not at the edge)
REST_TIMEOUT_S = _c.REST_TIMEOUT_S
REACH_PATH = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'post_leg_reach.json')
BOX_PATH = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'post_leg_box.json')
# (lateral error lo m, lateral error hi m, speed m/s magnitude, seconds): correction_for applies the sign from the error.
# EMPTY: to be measured (a2a98b4317d02acab fills it from the runs, the step cadence matters). No invented values here.
CORRECTION_TABLE = ()


def load_reach(path=REACH_PATH):
    """The table, validated: finite limits, min below max, the box marked as a path inside, and every row a path."""
    with open(path) as f:
        t = json.load(f)
    for k in ('lateral_min_m', 'lateral_max_m', 'range_min_m', 'range_max_m'):
        t[k] = float(t[k])
        if not math.isfinite(t[k]):
            raise ValueError('reach table %s not finite (%s)' % (k, path))
    if not (t['lateral_min_m'] < t['lateral_max_m'] and t['range_min_m'] < t['range_max_m']):
        raise ValueError('reach table limits must satisfy min < max (%s)' % path)
    if t.get('path_exists_inside') is not True:
        raise ValueError('reach table: the box must be marked path_exists_inside (%s)' % path)
    for row in t.get('rows', []):
        if row.get('path_exists') is not True:
            raise ValueError('reach table row without a path at lateral %s (%s)' % (row.get('lateral_m'), path))
    st = t.get('standing_target')
    if not isinstance(st, dict) or not all(math.isfinite(float(st[k])) for k in ('x_m', 'y_m', 'height_m', 'roll_deg', 'yaw_deg')):
        raise ValueError('reach table: standing_target with finite x_m, y_m, height_m, roll_deg, yaw_deg is required (%s)' % path)
    if abs(t['range_min_m'] - RANGE_LIMIT_MIN_M) > 1e-9 or abs(t['range_max_m'] - RANGE_LIMIT_MAX_M) > 1e-9:
        raise ValueError('reach table range limits must equal RANGE_LIMIT_MIN_M/RANGE_LIMIT_MAX_M (%s)' % path)
    return t


REACH = load_reach()


def reach_side(rng, lat, reach=REACH):
    """('in'|'above'|'below', lat_in). 'above' = range larger than the table (approach), 'below' = overshoot."""
    lat_in = reach['lateral_min_m'] - 1e-9 <= float(lat) <= reach['lateral_max_m'] + 1e-9
    if float(rng) > reach['range_max_m'] + 1e-9:
        return 'above', lat_in
    if float(rng) < reach['range_min_m'] - 1e-9:
        return 'below', lat_in
    return 'in', lat_in


def yaw_tol(hook_active):
    return YAW_TOL_HOOK_RAD if hook_active else YAW_TOL_RAD


def correction_target(lat, reach=REACH):
    """The inner point of the nearest lateral edge: the edge moved CORR_MARGIN_M into the table."""
    lo, hi = reach['lateral_min_m'] + CORR_MARGIN_M, reach['lateral_max_m'] - CORR_MARGIN_M
    if float(lat) > reach['lateral_max_m']:
        return hi
    if float(lat) < reach['lateral_min_m']:
        return lo
    return float(lat)


def feasible(rng, lat, feet=None, reach=REACH):
    """Interface for the standing target: the pelvis target from which the arm path exists, or None.
    Preliminary: the table's standing_target (seed 7 values) when the arrival (range, lateral) is inside the reach table.
    feet (foot placement from the encoders) is not used yet; a290f6167abf3d08a and a19d8f0a863303554 supply the real function."""
    side, lat_in = reach_side(rng, lat, reach)
    if side != 'in' or not lat_in:
        return None
    return dict(reach.get('standing_target', {}))


class RestWindow:
    """The windowed rest inputs of the close-out (same windows, closeout constants): 0.3 s means of the leg rate and the
    gyro norm, and the change of the accepted range over 0.5 s. Returns None for a value not yet known."""

    def __init__(self):
        self.rates = deque()          # (t, leg rate norm, gyro norm)
        self.cams = deque()           # (t, accepted range)

    def push(self, t, leg_rate, gyro_norm, rng=None):
        t = float(t)
        self.rates.append((t, float(leg_rate), float(gyro_norm)))
        while self.rates and t - self.rates[0][0] > _c.REST_WIN_S + 1e-9:
            self.rates.popleft()
        if rng is not None:
            self.cams.append((t, float(rng)))
        while self.cams and t - self.cams[0][0] > 2.0 * _c.REST_CAM_WIN_S:
            self.cams.popleft()
        full = bool(self.rates) and t - self.rates[0][0] >= _c.REST_WIN_S * 0.95
        leg = statistics.fmean(e[1] for e in self.rates) if full else None
        gyro = statistics.fmean(e[2] for e in self.rates) if full else None
        win = [e[1] for e in self.cams if t - e[0] <= _c.REST_CAM_WIN_S]
        anchor = [e for e in self.cams if e[0] <= t - _c.REST_CAM_WIN_S]
        if anchor:
            win = [anchor[-1][1]] + win
        covered = bool(anchor) and t - anchor[-1][0] <= _c.REST_CAM_WIN_S + 0.15
        cam = (max(win) - min(win)) if (covered and win and self.cams and t - self.cams[-1][0] <= 0.15) else None
        return leg, gyro, cam


def correction_for(err, table=CORRECTION_TABLE, max_m=CORR_MAX_M):
    """((speed, seconds), None) for a lateral error err (m; positive = measured lateral above the target), or (None, reason).
    An error of exactly max_m is inside the limit."""
    a = abs(float(err))
    if a > max_m + 1e-12:
        return None, 'lateral error %.3f m above the %.2f m correction limit' % (a, max_m)
    for lo, hi, speed, secs in table:
        if lo <= a < hi or (a == hi and hi >= max_m - 1e-12):
            return ((-float(speed) if err > 0 else float(speed)), float(secs)), None
    return None, 'correction table has no entry for %.3f m (table not measured yet)' % a


def _finite(*xs):
    return all(x is not None and math.isfinite(float(x)) for x in xs)


def load_box(path=BOX_PATH):
    """The docking box (x, y and yaw together, rack frame) from one table file. Returns a dict with the file's sha256 (logged
    with every decision). A box that is not measured (status not 'measured' or a null limit) refuses every dock."""
    import hashlib
    with open(path, 'rb') as f:
        raw = f.read()
    b = json.loads(raw.decode('utf-8'))
    b['sha256'] = hashlib.sha256(raw).hexdigest()
    b['path'] = os.path.basename(path)
    return b


def box_refusal(box, x, y, yaw_deg):
    """None if (x, y, yaw) is inside the box; otherwise the refusal reason for the log."""
    if box is None:
        return None
    if box.get('status') != 'measured':
        return 'docking box not measured (%s, sha256 %s)' % (box.get('status'), box.get('sha256', '?')[:12])
    keys = ('x_min_m', 'x_max_m', 'y_min_m', 'y_max_m', 'yaw_min_deg', 'yaw_max_deg')
    if any(box.get(k) is None for k in keys):
        return 'docking box has a null limit (sha256 %s)' % box.get('sha256', '?')[:12]
    checks = [('x', x, 'x_min_m', 'x_max_m'), ('y', y, 'y_min_m', 'y_max_m'), ('yaw', yaw_deg, 'yaw_min_deg', 'yaw_max_deg')]
    for name, v, lo, hi in checks:
        if not (float(box[lo]) <= float(v) <= float(box[hi])):
            return 'outside the docking box: %s %.3f not in [%.3f, %.3f] (sha256 %s)' % (
                name, float(v), float(box[lo]), float(box[hi]), box.get('sha256', '?')[:12])
    return None


def measured_from_sensors(rack_range_m, rack_lateral_m, rack_yaw_rad, ankle_z_m, imu_quat_wxyz):
    """The measured pelvis pose in the rack frame, from sensors only (the leakage test pins the inputs):
    x = -range and y = lateral and yaw from the rack tags (camera); height from the mean planted ankle z (encoders);
    roll and pitch from the IMU quaternion. Returns a dict with x, y, height (m), roll, pitch, yaw (deg).
    The rack-tag yaw is an argument: the current depth fit does not produce it yet."""
    from scipy.spatial.transform import Rotation as _R
    w, x_, y_, z_ = [float(v) for v in imu_quat_wxyz]
    roll, pitch, _yaw_imu = _R.from_quat([x_, y_, z_, w]).as_euler('zyx', degrees=True)[::-1]
    vals = dict(x=-float(rack_range_m), y=float(rack_lateral_m), height=float(ankle_z_m), roll=float(roll), pitch=float(pitch),
                yaw=math.degrees(float(rack_yaw_rad)))
    for k, v in vals.items():
        if not math.isfinite(v):
            raise ValueError('measured_from_sensors: %s not finite' % k)
    return vals


class PostLegStage:
    """Tick-driven. tick() returns (action, payload): 'hold', 'correct' (payload (speed, seconds)), 'approach',
    'docked' (payload: result dict with the handover time, the measured pose and the target yaw) or 'failed' (reason).
    'approach' is no longer returned: a range above the table is refused with 'too far from the rack'.
    Repeated calls after a decision return the same stage with payload None."""

    def __init__(self, table=CORRECTION_TABLE, max_m=CORR_MAX_M, min_fits=MIN_FITS, hook=None, reach=REACH, box=None):
        self.box = box                       # the docking box dict (load_box) or None (no box check; chain runs pass one)
        self.table = table
        self.max_m = float(max_m)
        self.min_fits = int(min_fits)
        # the hook is active only when a real standing controller is attached (the NotWired placeholder is not one)
        # a real controller: an instance with a callable take_over (the NotWired placeholder, a class or None is not one)
        self.hook_active = (hook is not None and not isinstance(hook, type) and not isinstance(hook, _hook.NotWired)
                            and callable(getattr(hook, 'take_over', None)))
        self.hook = hook
        self.reach = reach
        self.stage = 'settle'
        self.corrections = 0
        self.fits = []
        self.log = []
        self.t_stage0 = None
        self.last_frame = None
        self.quiet_seen = False
        self.last_refusal = 'none'

    def correction_done(self):
        """The caller reports the correction leg has finished: the check starts again at a rest."""
        if self.stage != 'correct':
            raise RuntimeError('correction_done outside a correction')
        self.stage = 'settle'
        self.fits = []
        self.t_stage0 = None

    def tick(self, t, leg_mean, gyro_mean, cam_change, fit_ok, rng, lat, yaw, frame_id=None):
        if self.stage in ('docked', 'failed'):
            return (self.stage, None)
        if self.stage == 'correct':
            return ('correct', None)
        at_rest = _c.windowed_quiet(leg_mean, gyro_mean, cam_change)
        if leg_mean is not None and gyro_mean is not None and leg_mean < _c.REST_LEG_MEAN and gyro_mean < _c.REST_GYRO_MEAN:
            self.quiet_seen = True                      # the base is still by leg and gyro (the fit may still be missing)
        if not fit_ok:
            self.last_refusal = 'no fit' if rng is None else 'refused'
        if self.t_stage0 is None:
            self.t_stage0 = float(t)
        if float(t) - self.t_stage0 > REST_TIMEOUT_S:
            self.stage = 'failed'
            if self.quiet_seen and not self.fits:
                return ('failed', 'at rest, no accepted fit within %.1f s (last refusal: %s)' % (REST_TIMEOUT_S, self.last_refusal))
            if self.quiet_seen:
                return ('failed', 'at rest, only %d of %d accepted fits within %.1f s' % (len(self.fits), self.min_fits, REST_TIMEOUT_S))
            return ('failed', 'rest not reached within %.1f s' % REST_TIMEOUT_S)
        if self.stage == 'settle':
            if not at_rest:
                return ('hold', None)
            self.stage = 'fit'                          # the rest tick is the first tick of the fit window
        if not at_rest:
            if leg_mean is not None and gyro_mean is not None and cam_change is not None:
                self.fits = []                          # measured motion restarts the count: the fits must be at rest
            return ('hold', None)                       # a missed fit (unknown change) holds; the rest timeout bounds it
        new_frame = frame_id is not None and frame_id != self.last_frame   # a fit counts only with its camera frame id
        if fit_ok and new_frame and _finite(rng, lat, yaw):
            self.fits.append((float(rng), float(lat), float(yaw)))
            self.last_frame = frame_id
        if len(self.fits) < self.min_fits:
            return ('hold', None)
        r = statistics.median(f[0] for f in self.fits)
        y = statistics.median(f[1] for f in self.fits)
        w = statistics.median(f[2] for f in self.fits)
        side, lat_in = reach_side(r, y, self.reach)
        yaw_ok = abs(w) <= yaw_tol(self.hook_active)
        target = feasible(r, y, reach=self.reach)
        rec = dict(t_handover=round(float(t), 3), n=len(self.fits), rng=round(r, 4), lat=round(y, 4), yaw=round(w, 4),
                   side=side, lat_in=lat_in, yaw_ok=yaw_ok, hook=self.hook_active, corrections=self.corrections,
                   target=target, target_yaw=0.0 if self.hook_active else None)
        self.log.append(rec)
        if side == 'in' and lat_in and target is not None:
            # No dock without a real standing controller: the measurement is in reach, but nothing takes over.
            if not self.hook_active:
                self.stage = 'failed'
                return ('failed', 'measured in reach (yaw %.1f deg) but not docked: the standing controller hook is not attached'
                        % math.degrees(w))
            if not yaw_ok:
                self.stage = 'failed'
                return ('failed', 'yaw %.1f deg over the %.0f deg hook limit' % (math.degrees(w), math.degrees(YAW_TOL_HOOK_RAD)))
            if self.box is not None:
                why = box_refusal(self.box, -r, y, math.degrees(w))     # x, y and yaw together (rack frame)
                rec['box'] = self.box.get('sha256')
                if why is not None:
                    self.stage = 'failed'
                    self.log[-1]['box_refusal'] = why
                    return ('failed', 'not docked: ' + why)
            self.stage = 'docked'
            return ('docked', rec)
        if side == 'below':
            self.stage = 'failed'
            return ('failed', 'overshoot: range %.3f m below the table at lateral %.3f m' % (r, y))
        if side == 'above':
            self.stage = 'failed'                       # range above the table: refused (no approach, no forward correction yet)
            return ('failed', 'too far from the rack: range %.3f m above the %.2f m limit' % (r, self.reach['range_max_m']))
        if self.corrections >= 1:
            self.stage = 'failed'
            return ('failed', 'out of reach after the correction: ' + repr(rec))
        if lat_in:
            # lateral inside the table, but the yaw is off (the range is inside or outside the table): no sideways move fixes yaw
            self.stage = 'failed'
            return ('failed', 'yaw %.1f deg outside the tolerance with the lateral inside the table' % math.degrees(w))
        err = y - correction_target(y, self.reach)
        cmd, why = correction_for(err, self.table, self.max_m)
        if cmd is None:
            self.stage = 'failed'
            return ('failed', why)
        if not self.hook_active:
            # a correction only ends in a dock; without a controller that can take over it would walk for nothing
            self.stage = 'failed'
            return ('failed', 'correction refused: the standing controller hook is not attached')
        self.corrections += 1
        self.stage = 'correct'
        return ('correct', cmd)


def target_rel(insertion, measured, heading_rad):
    """Pelvis target relative to the pose measured at rest, in the form live_move takes it (dev/body-hold, tablelaw.py):
    (dx, dy, dz, droll, dpitch, dyaw). dx, dy are the planar difference rotated into the present heading frame (heading_rad,
    the yaw of the IMU attitude); dz is the world height difference (up positive); the attitude increments are the body-frame
    differences in radians (zyx convention). insertion and measured are dicts with x, y, height (m) and roll, pitch, yaw (deg).
    Nothing is fixed here and no simulator pose is used. Sources (owner's answer, a19d8f0a863303554): height from the mean
    ankle z (encoders), roll, pitch and yaw from the IMU quaternion; NOT from a rack tag (a tag error enters dz 1:1). The
    frame of the insertion x, y must be the same world frame as the measured pose: UNSETTLED (coordinator / rack side)."""
    need = ('x', 'y', 'height', 'roll', 'pitch', 'yaw')
    for name, d in (('insertion', insertion), ('measured', measured)):
        for k in need:
            v = d.get(k)
            if v is None or not math.isfinite(float(v)):
                raise ValueError('target_rel: %s[%s] missing or not finite (%r)' % (name, k, v))
    ex = float(insertion['x']) - float(measured['x'])
    ey = float(insertion['y']) - float(measured['y'])
    c, s_ = math.cos(-float(heading_rad)), math.sin(-float(heading_rad))
    dx, dy = c * ex - s_ * ey, s_ * ex + c * ey
    dz = float(insertion['height']) - float(measured['height'])
    # attitude: the relative body-frame rotation measured^-1 * insertion, zyx angles (what live_move's R_now * dR applies)
    from scipy.spatial.transform import Rotation as _R
    r_ins = _R.from_euler('zyx', [float(insertion['yaw']), float(insertion['pitch']), float(insertion['roll'])], degrees=True)
    r_mea = _R.from_euler('zyx', [float(measured['yaw']), float(measured['pitch']), float(measured['roll'])], degrees=True)
    d_yaw, d_pitch, d_roll = (r_mea.inv() * r_ins).as_euler('zyx')
    return (dx, dy, dz, float(d_roll), float(d_pitch), float(d_yaw))
