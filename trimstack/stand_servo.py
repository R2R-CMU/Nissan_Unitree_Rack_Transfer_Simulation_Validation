"""DEVELOPMENT (NOTES 39bo, --stand-servo, default off): closed-loop base correction after the stand-off step.

Pieces (no simulator access in this module; the bench supplies the samples):
- PoseSource: pose(t) -> Pose(x, y, yaw, age, ok). Three sources share the interface:
  OracleNoisePose (LABELLED PRIVILEGED DIAGNOSTIC: the true base, delayed, with uniform noise; never a policy result),
  LegOdometryPose (the navigation skill's odometry referenced to the stand start; policy side), HeadCamStub (not ready).
- ServoPolicy: the decision for the next move (turn, then sideways, then forward last), the clearance bound and the
  heading-hold rule. It reads only Pose values and the pre-registered constants below.
"""
import math
import numpy as np

YAW_TOL_RAD = .05          # the engine's own turn tolerance (locomotion.YAW_TOL); not loosened
LAT_TOL_M = .015           # sideways tolerance (39bo amendment 4; was 25 mm in the first registration)
FWD_TOL_M = .020           # forward tolerance; the walk_hold stop lead (FORWARD_LEAD)
MAX_AGE_S = .30            # a pose older than this is refused
TURN_CLIP_RAD = math.radians(12.)
LAT_CLIP_M = .060
BUDGET = 6                 # corrections in total (every primitive after the first measurement)
CLEAR_SLOPE = 1.0          # planner clearance slope: mm of part-rack clearance per mm of base motion toward the rack (39bj, 39bl)
CLEAR_AT_TARGET_MM = 22.2  # planned part-rack minimum at the present insert stand (39bj)
CLEAR_MARGIN_MM = 15.      # a move is refused below this predicted minimum (pre-registered 39bo)
LEVER_M = .3               # hand lever used in the worst-case yaw term of the clearance bound
HOLD_S = 6.0               # heading hold after the last move
HOLD_CHECK_S = 1.0         # heading check period in the hold


def wrap(a):
    return float((a + math.pi) % (2 * math.pi) - math.pi)


class Pose:
    __slots__ = ('x', 'y', 'yaw', 'age', 'ok', 'why')

    def __init__(self, x=0., y=0., yaw=0., age=math.inf, ok=False, why='no sample'):
        self.x, self.y, self.yaw, self.age, self.ok, self.why = float(x), float(y), float(yaw), float(age), bool(ok), why


class PoseSource:
    """Interface: pose(t) -> Pose. Refuses (ok False) when the sample is stale or missing."""
    name = 'none'
    privileged = False

    def pose(self, t, average=1):
        raise NotImplementedError


class OracleNoisePose(PoseSource):
    """LABELLED PRIVILEGED DIAGNOSTIC (NOTES 39bo, source a). Reads the true base from the simulator, delays it by latency,
    holds samples at the given rate, and adds uniform noise drawn once per sample. Never counted as a policy result.
    The noise half-widths are (lateral m, forward m, yaw rad)."""
    name = 'oracle-noise'
    privileged = True

    def __init__(self, half_widths, seed, latency_s=.1, rate_hz=10., bias=False):
        self.half = (float(half_widths[0]), float(half_widths[1]), float(half_widths[2]))
        self.rng = np.random.default_rng(int(seed) + 1000)     # separate from the simulator's generators
        self.latency = float(latency_s)
        self.dt = 1. / float(rate_hz)
        self.hist = []                                           # [(t_sample, x, y, yaw)] with noise
        self.n_draws = 0
        # constant calibration bias, drawn once per run with the same half-widths (39bo amendment 4)
        b = self.rng.uniform(-1., 1., 3) if bias else np.zeros(3)
        self.bias = (float(b[1] * self.half[0]), float(b[0] * self.half[1]), float(b[2] * self.half[2]))   # (x, y, yaw)

    def tick(self, t, base7):
        """Called by the bench once per run chunk with the true base (x, y, z, quat wxyz). Kept at the sample rate.
        Noise is applied in the stand frame (x forward, y lateral, yaw), drawn once per sample."""
        if self.hist and t - self.hist[-1][0] < self.dt - 1e-9:
            return
        base7 = np.asarray(base7, float)
        q = base7[3:7]
        yaw = math.atan2(2 * (q[0] * q[3] + q[1] * q[2]), 1 - 2 * (q[2] ** 2 + q[3] ** 2))
        u = self.rng.uniform(-1., 1., 3)
        nx, ny, nyaw = u[0] * self.half[1], u[1] * self.half[0], u[2] * self.half[2]   # half = (lateral, forward, yaw)
        self.n_draws += 1
        self.hist.append((float(t), float(base7[0] + nx + self.bias[0]), float(base7[1] + ny + self.bias[1]),
                          float(yaw + nyaw + self.bias[2])))

    def pose(self, t, average=1):
        """Mean of the `average` latest samples taken at or before t - latency (average=1: the single latest sample).
        Refused when none exists or the latest one is older than MAX_AGE_S."""
        t_req = float(t) - self.latency
        cand = [h for h in self.hist if h[0] <= t_req + 1e-9]
        if not cand:
            return Pose(why='no sample yet')
        use = cand[-int(average):]
        h = use[-1]
        age = float(t) - h[0]
        if age > MAX_AGE_S:
            return Pose(age=age, why='stale')
        xs = np.mean([u[1] for u in use]); ys = np.mean([u[2] for u in use]); yaws = np.mean([u[3] for u in use])
        return Pose(x=float(xs), y=float(ys), yaw=float(yaws), age=age, ok=True,
                    why='ok' if average == 1 else 'mean of %d samples' % len(use))


class LegOdometryPose(PoseSource):
    """Policy side (NOTES 39bo, source b). The navigation skill's odometry (leg kinematics) referenced to the stand start,
    with the IMU heading. Implemented and unit-tested; NOT run in the registered set (its error exceeds the tolerance)."""
    name = 'leg-odometry'
    privileged = False

    def __init__(self, skill, ref_xy, yaw_fn):
        self.skill = skill
        self.ref_xy = np.asarray(ref_xy, float)
        self.odo0 = np.asarray(skill.p, float).copy()
        self.yaw_fn = yaw_fn

    def pose(self, t, average=1):
        sk = self.skill
        if sk.mode == 'failed':
            return Pose(why='navigation failed')
        d = np.asarray(sk.p, float) - self.odo0
        return Pose(x=self.ref_xy[0] + d[0], y=self.ref_xy[1] + d[1], yaw=float(self.yaw_fn()), age=0., ok=True, why='ok')


class HeadCamStub(PoseSource):
    """Seam for the head-camera rack estimator (dev/dest-stance, trimstack/rack_register.py). Not in this branch: always
    refuses. Replace the body when that estimator is available; the servo reads only pose()."""
    name = 'headcam-stub'
    privileged = False

    def pose(self, t, average=1):
        return Pose(why='head-camera estimator not ready (stub)')


class ServoPolicy:
    """Decision for the next correction. Target is the stand pose (x, y, yaw); corrections are body-frame errors."""

    def __init__(self, target_x, target_y, target_yaw):
        self.tx, self.ty, self.tyaw = float(target_x), float(target_y), float(target_yaw)

    def errors(self, p):
        dx, dy = self.tx - p.x, self.ty - p.y
        c, s = math.cos(p.yaw), math.sin(p.yaw)
        fwd = c * dx + s * dy            # body forward error (toward the rack is +x)
        lat = -s * dx + c * dy           # body lateral error (left is +y)
        return dict(fwd=fwd, lat=lat, yaw=wrap(self.tyaw - p.yaw))

    def decide(self, p):
        """Returns ('refuse', why), ('done', None) or (kind, amount) with kind in turn, lateral, forward, back."""
        if not p.ok:
            return ('refuse', p.why)
        if p.age > MAX_AGE_S:
            return ('refuse', 'stale pose')
        e = self.errors(p)
        if abs(e['yaw']) > YAW_TOL_RAD:
            return ('turn', float(np.clip(e['yaw'], -TURN_CLIP_RAD, TURN_CLIP_RAD)))
        if abs(e['lat']) > LAT_TOL_M:
            return ('lateral', float(np.clip(e['lat'], -LAT_CLIP_M, LAT_CLIP_M)))
        if e['fwd'] > FWD_TOL_M:
            return ('forward', float(e['fwd']))
        if e['fwd'] < -FWD_TOL_M:
            return ('back', float(-e['fwd']))
        return ('done', None)


def clearance_guard(p, kind, amount, target_x):
    """Refuse a move whose worst-case part-rack minimum falls below the margin (NOTES 39bo). Uses the pose estimate only.
    predicted = CLEAR_AT_TARGET + CLEAR_SLOPE*(target_x - x_est) [mm]; the move's worst-case reduction R = max(0, dx) +
    |dy| + LEVER*|dyaw| [mm], dx/dy/dyaw the base motion in the stand frame. Returns (ok, predicted_minus_R_mm)."""
    pred = CLEAR_AT_TARGET_MM + 1e3 * CLEAR_SLOPE * (float(target_x) - p.x)
    dx = dy = dyaw = 0.
    c, s = math.cos(p.yaw), math.sin(p.yaw)
    if kind == 'turn':
        dyaw = amount
    elif kind == 'lateral':
        dy = amount * c                   # body lateral (sideways) motion in the stand frame
        dx = -amount * s
    elif kind == 'forward':
        dx = amount * c
        dy = amount * s
    elif kind == 'back':
        dx = -amount * c
        dy = -amount * s
    R = 1e3 * (max(0., dx) + abs(dy) + LEVER_M * abs(dyaw))
    left = pred - R
    return left >= CLEAR_MARGIN_MM, left


def correction_budget_ok(used):
    return used < BUDGET
