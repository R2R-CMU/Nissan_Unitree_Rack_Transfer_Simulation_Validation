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


BOX_STATUS_NORMAL = 'measured'
BOX_STATUS_MAP = 'map, not verified in simulation'
# drift between the dock decision and the take-over (0.3 to 3 s): the decision uses the cells shrunk by these margins
DRIFT_MARGIN_XY_M = 0.005
DRIFT_MARGIN_YAW_DEG = 1.5


def load_box(path=BOX_PATH):
    """The docking box: a list of allowed cells (x, y, yaw together, rack frame) from one table file, with the file's
    sha256 (logged with every decision). A single box is the one-cell case. Status 'measured' is the normal status;
    'map, not verified in simulation' is accepted only with TRIM_POST_LEG_BOX_DEV=1 (development runs). Any other status,
    or no cells, refuses every dock."""
    import hashlib
    with open(path, 'rb') as f:
        raw = f.read()
    b = json.loads(raw.decode('utf-8'))
    b['sha256'] = hashlib.sha256(raw).hexdigest()
    b['path'] = os.path.basename(path)
    for c in b.get('cells') or []:
        for k in _CELL_KEYS:
            if c.get(k) is None or not math.isfinite(float(c[k])):
                raise ValueError('docking box %s: cell limit %s missing or not finite' % (path, k))
        if not (c['x_min_m'] < c['x_max_m'] and c['y_min_m'] < c['y_max_m'] and c['yaw_min_deg'] < c['yaw_max_deg']):
            raise ValueError('docking box %s: a cell has min >= max' % path)
        if max(abs(float(c['yaw_min_deg'])), abs(float(c['yaw_max_deg']))) > 45.0:
            raise ValueError('docking box %s: implausible yaw units (degrees)' % path)
        if not (-1.0 <= float(c['x_min_m']) and float(c['x_max_m']) <= 0.0):
            raise ValueError('docking box %s: x outside [-1.0, 0.0] m (rack frame, front plane at x = 0)' % path)
        if not (-0.5 <= float(c['y_min_m']) and float(c['y_max_m']) <= 0.5):
            raise ValueError('docking box %s: y outside [-0.5, 0.5] m' % path)
        _cell_width_check(c, path)
    return b


def _cell_width_check(c, where):
    """A cell narrower than twice the drift margin can never pass the shrunk check: refuse it at load."""
    if not (float(c['x_max_m']) - float(c['x_min_m']) > 2 * DRIFT_MARGIN_XY_M
            and float(c['y_max_m']) - float(c['y_min_m']) > 2 * DRIFT_MARGIN_XY_M
            and float(c['yaw_max_deg']) - float(c['yaw_min_deg']) > 2 * DRIFT_MARGIN_YAW_DEG):
        raise ValueError('docking box %s: a cell is narrower than the drift margin (%s)' % (where, c))


def box_launch_refusal(box):
    """Launch rule for the docking box (called from the command line before the pick, and from Carry): None when the
    box may be used in this run, otherwise the refusal text. Used with TRIM_INSERT_CONT and TRIM_TRANSIT_POST_LEG=1."""
    sha = str(box.get('sha256', '?'))[:12]
    if box.get('status') not in (BOX_STATUS_NORMAL, BOX_STATUS_MAP):
        return 'launch refused: docking box status %r is not allowed (sha256 %s)' % (box.get('status'), sha)
    if box.get('status') == BOX_STATUS_MAP and os.environ.get('TRIM_POST_LEG_BOX_DEV') != '1':
        return ('launch refused: the docking box is a map, not verified in simulation (normal run); '
                'set TRIM_POST_LEG_BOX_DEV=1 for a development run (sha256 %s)' % sha)
    if not box.get('cells'):
        return 'launch refused: the docking box has no allowed cell (sha256 %s)' % sha
    return None


def launch_box_check():
    """The command-line check: loads the box file (validated) and returns the refusal text or None."""
    try:
        box = load_box()
    except (OSError, ValueError) as exc:
        return 'launch refused: docking box file: %s' % exc
    return box_launch_refusal(box)


def shrink_box(box):
    """The same box with every cell shrunk by the drift margins (used at the dock decision). Each cell is shrunk on its own,
    so a point on a shared edge of two cells fails both (conservative; no cell can add to another's pass)."""
    out = dict(box)
    for c in box.get('cells') or []:
        _cell_width_check(c, box.get('path', '?'))
    out['cells'] = [dict(c, x_min_m=c['x_min_m'] + DRIFT_MARGIN_XY_M, x_max_m=c['x_max_m'] - DRIFT_MARGIN_XY_M,
                         y_min_m=c['y_min_m'] + DRIFT_MARGIN_XY_M, y_max_m=c['y_max_m'] - DRIFT_MARGIN_XY_M,
                         yaw_min_deg=c['yaw_min_deg'] + DRIFT_MARGIN_YAW_DEG, yaw_max_deg=c['yaw_max_deg'] - DRIFT_MARGIN_YAW_DEG)
                for c in box.get('cells') or []]
    return out


_CELL_KEYS = ('x_min_m', 'x_max_m', 'y_min_m', 'y_max_m', 'yaw_min_deg', 'yaw_max_deg')


def box_refusal(box, x, y, yaw_deg):
    """None if (x, y, yaw) is inside an allowed cell; otherwise the refusal reason for the log."""
    if box is None:
        return None
    sha = str(box.get('sha256', '?'))[:12]
    status = box.get('status')
    if status == BOX_STATUS_NORMAL:
        pass
    elif status == BOX_STATUS_MAP:
        if os.environ.get('TRIM_POST_LEG_BOX_DEV') != '1':
            return 'docking box is a map, not verified in simulation: refused in a normal run (sha256 %s)' % sha
    else:
        return 'docking box not measured (status %r, sha256 %s)' % (status, sha)
    cells = box.get('cells') or []
    if not cells:
        return 'no allowed docking cell in the box file (sha256 %s)' % sha
    last = None
    for c in cells:
        if any(c.get(k) is None or not math.isfinite(float(c[k])) for k in _CELL_KEYS):
            return 'docking cell has a null or non-finite limit (sha256 %s)' % sha
        bad = []
        if not (float(c['x_min_m']) <= float(x) <= float(c['x_max_m'])):
            bad.append('x %.3f not in [%.3f, %.3f]' % (float(x), float(c['x_min_m']), float(c['x_max_m'])))
        if not (float(c['y_min_m']) <= float(y) <= float(c['y_max_m'])):
            bad.append('y %.3f not in [%.3f, %.3f]' % (float(y), float(c['y_min_m']), float(c['y_max_m'])))
        if not (float(c['yaw_min_deg']) <= float(yaw_deg) <= float(c['yaw_max_deg'])):
            bad.append('yaw %.2f not in [%.2f, %.2f]' % (float(yaw_deg), float(c['yaw_min_deg']), float(c['yaw_max_deg'])))
        if not bad:
            return None
        if last is None or len(bad) < len(last):
            last = bad                                   # the nearest cell's misses
    return 'outside the docking cells (%d cells; nearest misses: %s; sha256 %s)' % (len(cells), '; '.join(last or []), sha)


def measured_from_sensors(rack_range_m, rack_lateral_m, rack_yaw_rad, pelvis_height_m, imu_quat_wxyz):
    """The measured pelvis pose in the rack frame, from sensors only (the leakage test pins the inputs):
    x = -range and y from the depth rack-front fit; yaw from the same fit (heading plus its correction); height = pelvis height above the floor (positive up;
    the caller computes it from the planted ankles and the leg kinematics); roll, pitch and yaw from the IMU attitude with
    only the yaw replaced by the rack yaw, as a rotation about the vertical world axis. Returns x, y, height (m) and roll,
    pitch, yaw (deg)."""
    from scipy.spatial.transform import Rotation as _R
    w, x_, y_, z_ = [float(v) for v in imu_quat_wxyz]
    r_imu = _R.from_quat([x_, y_, z_, w])
    yaw_imu = r_imu.as_euler('ZYX')[0]                       # intrinsic ZYX: the repo's IMU convention (imu_roll_pitch)
    r_new = _R.from_euler('z', float(rack_yaw_rad) - yaw_imu) * r_imu     # world-vertical rotation: yaw adds exactly
    yaw, pitch, roll = r_new.as_euler('ZYX')
    vals = dict(x=-float(rack_range_m), y=float(rack_lateral_m), height=float(pelvis_height_m), roll=math.degrees(roll),
                pitch=math.degrees(pitch), yaw=math.degrees(yaw))
    for k, v in vals.items():
        if not math.isfinite(v):
            raise ValueError('measured_from_sensors: %s not finite' % k)
    if vals['height'] <= 0.0:
        raise ValueError('measured_from_sensors: pelvis height must be positive (above the floor, up), got %.3f' % vals['height'])
    qx, qy, qz, qw = r_new.as_quat()
    vals['q'] = (float(qw), float(qx), float(qy), float(qz))         # the attitude crosses module borders as w, x, y, z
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
        self.fits = []; self.rack_fits = []
        self.log = []
        self.t_stage0 = None
        self.last_frame = None
        self.quiet_seen = False
        self.last_refusal = 'none'

    def recheck_takeover(self, rng, lat, yaw_rad):
        """At the take-over (the chain): the newest estimate against the UNSHRUNK box. Returns None (inside) or the refusal
        reason with the box hash. No box means no check (the chain always passes one)."""
        if self.box is None:
            return None
        why = box_refusal(self.box, -float(rng), float(lat), math.degrees(float(yaw_rad)))
        return None if why is None else 'at take-over: ' + why

    def correction_done(self):
        """The caller reports the correction leg has finished: the check starts again at a rest."""
        if self.stage != 'correct':
            raise RuntimeError('correction_done outside a correction')
        self.stage = 'settle'
        self.fits = []; self.rack_fits = []
        self.t_stage0 = None

    def tick(self, t, leg_mean, gyro_mean, cam_change, fit_ok, rng, lat, yaw, frame_id=None, rack_yaw=None):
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
                self.fits = []; self.rack_fits = []     # measured motion restarts the count: the fits must be at rest
            return ('hold', None)                       # a missed fit (unknown change) holds; the rest timeout bounds it
        new_frame = frame_id is not None and frame_id != self.last_frame   # a fit counts only with its camera frame id
        if fit_ok and new_frame and _finite(rng, lat, yaw):
            self.fits.append((float(rng), float(lat), float(yaw)))
            self.rack_fits.append(float(rack_yaw) if rack_yaw is not None and math.isfinite(float(rack_yaw)) else None)
            self.last_frame = frame_id
        if len(self.fits) < self.min_fits:
            return ('hold', None)
        r = statistics.median(f[0] for f in self.fits)
        y = statistics.median(f[1] for f in self.fits)
        w = statistics.median(f[2] for f in self.fits)                  # gyro heading (logged; not the box yaw)
        racks = [v for v in self.rack_fits if v is not None]
        rack_med = statistics.median(racks) if racks and len(racks) == len(self.rack_fits) else None   # rack-front yaw, same fits
        side, lat_in = reach_side(r, y, self.reach)
        yaw_ok = abs(w) <= yaw_tol(self.hook_active)
        target = feasible(r, y, reach=self.reach)
        rec = dict(t_handover=round(float(t), 3), n=len(self.fits), rng=round(r, 4), lat=round(y, 4), yaw=round(w, 4),
                   yaw_rack=None if rack_med is None else round(rack_med, 4),
                   box=None if self.box is None else self.box.get('sha256'),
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
                # the box yaw is the rack-front yaw (median over the same fits), not the gyro heading
                rec['box'] = self.box.get('sha256')
                if rack_med is None:
                    self.stage = 'failed'
                    self.log[-1]['box_refusal'] = 'no rack-front yaw in the fits'
                    return ('failed', 'not docked: the docking box needs the rack-front yaw and the fits have none')
                why = box_refusal(shrink_box(self.box), -r, y, math.degrees(rack_med))   # x, y and yaw together, drift margin inside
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
    """Pelvis target relative to the pose measured at rest. Attitudes cross module borders only as quaternions (w, x, y, z):
    each dict has x, y, height (m) and q (the body attitude in the world, w, x, y, z). Returns (dx, dy, dz, qw, qx, qy, qz):
    dx, dy the planar difference rotated into the present heading frame (heading_rad); dz the world height difference (up
    positive); (qw, qx, qy, qz) the relative body-frame rotation measured^-1 * insertion. tablelaw keeps its own 'zyx'
    convention inside (live_move converts there). Nothing is fixed here and no simulator pose is used. Sources (owner's answer,
    a19d8f0a863303554): height from the mean ankle z (encoders), attitude from the IMU; NOT from the rack fit (a range error
    enters dz 1:1). The frame of the insertion x, y must be the same world frame as the measured pose: UNSETTLED (coordinator)."""
    from scipy.spatial.transform import Rotation as _R
    for name, d in (('insertion', insertion), ('measured', measured)):
        for k in ('x', 'y', 'height'):
            v = d.get(k)
            if v is None or not math.isfinite(float(v)):
                raise ValueError('target_rel: %s[%s] missing or not finite (%r)' % (name, k, v))
        q = d.get('q')
        if q is None or len(q) != 4 or not all(math.isfinite(float(v)) for v in q):
            raise ValueError('target_rel: %s[q] must be four finite values (w, x, y, z)' % name)
        if abs(math.sqrt(sum(float(v) ** 2 for v in q)) - 1.0) > 1e-6:
            raise ValueError('target_rel: %s[q] is not a unit quaternion' % name)
    ex = float(insertion['x']) - float(measured['x'])
    ey = float(insertion['y']) - float(measured['y'])
    c, s_ = math.cos(-float(heading_rad)), math.sin(-float(heading_rad))
    dx, dy = c * ex - s_ * ey, s_ * ex + c * ey
    dz = float(insertion['height']) - float(measured['height'])
    r_ins = _R.from_quat(_wxyz_to_xyzw(insertion['q']))
    r_mea = _R.from_quat(_wxyz_to_xyzw(measured['q']))
    qx, qy, qz, qw = (r_mea.inv() * r_ins).as_quat()          # scipy order is (x, y, z, w)
    return (dx, dy, dz, float(qw), float(qx), float(qy), float(qz))


def _wxyz_to_xyzw(q):
    w, x, y, z = (float(v) for v in q)
    return [x, y, z, w]
