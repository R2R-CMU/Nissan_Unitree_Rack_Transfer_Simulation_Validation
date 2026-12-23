"""Policy-side base stability and drift gate for the placement stage. Development, default off (TRIM_PLACE_REESTIMATE=1).

Inputs are the policy's own rack-front fits (range b, heading a) from head depth frames. No truth is used here.
stable(): the base estimate has been steady for at least STABLE_S within the stated tolerances (the placement plan
waits for this). drift(): the live estimate has moved from the planned estimate beyond the drift tolerance (the insert
stops on this and does not continue on a stale plan)."""
import math
import os

REESTIMATE = os.environ.get('TRIM_PLACE_REESTIMATE', '0') == '1'   # DEVELOPMENT, default off
STABLE_S = 0.5                       # the estimate must be steady for this long before the plan
STABLE_RANGE_M = 0.005               # steady: range spread within this (m)
STABLE_YAW_RAD = math.radians(1.0)   # steady: heading spread within this (rad)
STABLE_LAT_M = 0.005                 # steady: lateral spread within this (m)
WAIT_MAX_S = 4.0                     # waiting for stability longer than this rejects the placement
DRIFT_RANGE_M = 0.010                # the insert stops when the live estimate leaves the plan by more than this
DRIFT_YAW_RAD = math.radians(2.0)
DRIFT_LAT_M = 0.010                  # the insert stops when the live lateral leaves the plan by more than this


class BaseGate:
    """Holds the recent (t, range, heading) fits. Samples older than the stability window are dropped."""

    def __init__(self, stable_s=STABLE_S):
        self.stable_s = float(stable_s)
        self.hist = []
        self.wait_t0 = None

    def update(self, t, b, a, y):
        self.hist.append((float(t), float(b), float(a), float(y)))
        keep = float(t) - 2.0 * self.stable_s
        self.hist = [h for h in self.hist if h[0] >= keep]

    def stable(self, t):
        """True when the samples in the last stable_s span at least stable_s and stay within tolerance."""
        win = [h for h in self.hist if h[0] >= float(t) - self.stable_s - 1e-9]
        if len(win) < 3 or win[-1][0] - win[0][0] < self.stable_s - 1e-9:
            return False
        bs = [h[1] for h in win]
        as_ = [h[2] for h in win]
        ys = [h[3] for h in win]
        return ((max(bs) - min(bs) <= STABLE_RANGE_M) and (max(as_) - min(as_) <= STABLE_YAW_RAD)
                and (max(ys) - min(ys) <= STABLE_LAT_M))

    def miss(self, t):
        """A depth frame gave no fit: the base is not yet steady (the stability window is unchanged). True when the wait
        has run past WAIT_MAX_S, which rejects the placement."""
        self.n_miss = getattr(self, 'n_miss', 0) + 1
        return self.waiting_too_long(t)

    def waiting_too_long(self, t):
        if self.wait_t0 is None:
            self.wait_t0 = float(t)
        return float(t) - self.wait_t0 > WAIT_MAX_S


def drift(plan, live, range_m=DRIFT_RANGE_M, yaw_rad=DRIFT_YAW_RAD, lat_m=DRIFT_LAT_M):
    """(exceeded, dev) of the live (range, heading, lateral) fit against the fit the plan was made from.
    dev = (range_mm, yaw_deg, lateral_mm)."""
    db = float(live[0]) - float(plan[0])
    da = float(live[1]) - float(plan[1])
    da = (da + math.pi) % (2 * math.pi) - math.pi
    dy = float(live[2]) - float(plan[2])
    exceeded = abs(db) > range_m or abs(da) > yaw_rad or abs(dy) > lat_m
    return exceeded, (round(1000 * db, 2), round(math.degrees(da), 2), round(1000 * dy, 2))


# TRIM_ONE_NEW item 3: the placement plan uses a fresh base fit, taken after rest. Fresh means: age at most FRESH_AGE_S,
# and the odometry since the fit (encoders and IMU, never the sim pose) moved at most FRESH_ODO_MM and FRESH_ODO_DEG.
FRESH_AGE_S = 0.5
FRESH_ODO_MM = 3.0
FRESH_ODO_DEG = 0.3


def fresh_fit(age_s, odo_mm, odo_deg):
    """(ok, why). ok False means refit before planning (never plan on a stale fit)."""
    # written so that NaN fails: every comparison is "within" (not "over")
    if not (0. <= float(age_s) <= FRESH_AGE_S):
        return False, 'fit age %s s outside [0, %.2f] s' % (age_s, FRESH_AGE_S)
    if not (abs(float(odo_mm)) <= FRESH_ODO_MM):
        return False, 'odometry %s mm not within %.1f mm since fit' % (odo_mm, FRESH_ODO_MM)
    if not (abs(float(odo_deg)) <= FRESH_ODO_DEG):
        return False, 'odometry %s deg not within %.2f deg since fit' % (odo_deg, FRESH_ODO_DEG)
    return True, 'fresh'


# TRIM_ONE_NEW item 3: rest is judged IN the placement stand. After dock-ready the base holds for at least HOLD_MIN_S; the
# window is scored at the END of the hold; the base motion over the hold is reported (the kick after dock-ready was never
# measured with the continuous controller).
HOLD_MIN_S = 10.0


def hold_judge(samples, tol_range_m, tol_lat_m, tol_yaw_rad, band=None):
    """samples: [(t, ex_m, ey_m, yaw_rad)] over the stand hold (policy estimates only). Returns a dict: ok (window at the END
    of a hold of at least HOLD_MIN_S), dur_s, end (the end sample's values), motion (max-min of each over the hold, mm and deg).
    Fewer than two samples or a short hold gives ok False with a reason."""
    if len(samples) < 2:
        return dict(ok=False, reason='fewer than two samples')
    t0, t1 = float(samples[0][0]), float(samples[-1][0])
    dur = t1 - t0
    ex = [float(s[1]) for s in samples]
    ey = [float(s[2]) for s in samples]
    yw = [float(s[3]) for s in samples]
    motion = dict(range_mm=round(1000 * (max(ex) - min(ex)), 2), lat_mm=round(1000 * (max(ey) - min(ey)), 2),
                  yaw_deg=round(math.degrees(max(yw) - min(yw)), 3))
    end = dict(ex_m=ex[-1], ey_m=ey[-1], yaw_rad=yw[-1])
    if dur < HOLD_MIN_S - 1e-9:
        return dict(ok=False, reason='hold %.2f s < %.1f s' % (dur, HOLD_MIN_S), dur_s=round(dur, 3), end=end, motion=motion)
    if band is None:
        range_ok = abs(ex[-1]) <= tol_range_m
    else:                                  # flag on: the close-out window at the end lateral (ex coordinates)
        lo, hi = band(ey[-1])
        range_ok = lo - 1e-9 <= ex[-1] <= hi + 1e-9
    end_ok = range_ok and abs(ey[-1]) <= tol_lat_m and abs(yw[-1]) <= tol_yaw_rad
    return dict(ok=bool(end_ok), reason='window at end' if end_ok else 'window failed at end', dur_s=round(dur, 3),
                end=end, motion=motion)
