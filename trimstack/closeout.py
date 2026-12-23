"""TRIM_ONE_CLOSEOUT (default off): range close-out at the destination rack, policy inputs only.

Pure logic, no simulator access. The caller calls decide() on every tick with the policy-side observation:
visual range, lateral edge, yaw (from the consistency gate or a tag source), speed, at_rest, fit_ok (a finite,
gated measurement), and an optional frame_id (counts a fit once). It gets one of:
  ('walk', vx)        walk forward at vx (0.28 m/s on the first approach, the measured pulse speed on step-ins)
  ('brake', None)     brake (held until at rest)
  ('stand', None)     hold still and average the fit at rest
  ('step', metres)    informational: a step-in of this error follows; the walk brakes at the trigger
  ('done', None)      inside the window at rest
  ('hold', reason)    stop and hold with a reason. Sticky. Never walks backwards.

Goal, window and run-out are arguments. Run-out: 84 mm mean, 31 mm sd at 0.28 m/s (7 recorded stops, not
verified at 0.20 m/s). The brake trigger uses max(prior, observed) run-out so the estimate never drops below
the recorded mean; observed run-out is learned only from stops that started at walking speed.
"""
import math
import os
from collections import namedtuple
from dataclasses import dataclass, field

RUNOUT_MEAN_M = 0.084                 # true stop displacement, 7 recorded stops at 0.28 m/s (simulation basis)
# Run-out (coast) basis, documentation only (2026-12-23): the logged-range coast after the brake, measured as the brake range
# minus the median logged range 2 to 4 s after the brake, on the twelve named runs closeout-s9001-r1 (AhwShRj5),
# dock4-s7-stand12-r1, hold15-s7-first-r1, hold15-s9001-first-r1, dbg-s9001-new-r1, dock4-s7-stand12-gripfloor-r1,
# dbg-s7-base-r1, dock3-s7-new-r1, dock2-s9001-new-r1, dbg-s9001-new-r2, dbg-s7-new-r2, dock2-s7-new-r1:
# n = 12, mean 0.0905, SD about 0.035, range 0.032 to 0.143. The earlier 'seven stops' list (mean 0.084, SD 0.031,
# worst 0.132) could not be traced on disk and is not used. Excluded: ctl-s9205-off and ctl-s9001-fold-off (the base was
# commanded to walk again after the brake, 0.135 m/s), not stops.
RUNOUT_LOGGED_COMP_M = 0.091          # logged-range run-out used by the trigger (the mean of the twelve, 0.0905)
RUNOUT_SD_M = 0.031
RUNOUT_WORST_M = 0.132
AIM_FIRST_M = 0.42            # fallback constant only (the first-stop aim is first_aim(lateral), 2026-12-23); the trigger is aim + logged run-out (0.091)
GOAL_RANGE_M = 0.38           # goal range (m), spec range_m
WINDOW_LO_M = 0.38            # accepted range window (m), preliminary 2026-12-22
WINDOW_HI_M = 0.44
LAT_TOL_M = 0.04              # accepted lateral (+/- m) about the goal lateral 0.02, preliminary 2026-12-22
STEP_MAX_M = 0.15             # largest single step-in error handled
MAX_STEP_INS = 2              # at most two step-ins, then hold (coordinator: 2)
FIT_MIN_FRAMES = 5            # distinct fit frames averaged at rest before deciding
MIN_REST_S = 1.0              # at least this long at rest before deciding
# Windowed rest test (2026-12-23, replayed on the recorded stands dock4-s7-stand12-r1, hold15-s7-first-r1, hold15-s9001-first-r1):
# the old instantaneous quiet (every leg rate and the gyro under 0.05 for the tick) was true for 6 to 18 % of a stand and
# never for 0.3 s after a brake. The windowed test: mean leg rate L2 over 0.3 s under REST_LEG_MEAN, mean gyro norm over
# 0.3 s under REST_GYRO_MEAN, and the accepted range changed less than REST_CAM_M over 0.5 s. It first fired 0.88 to 1.15 s
# after the brake (the camera had settled at 0.78 to 0.88 s) and not during the coast. Thresholds chosen on those runs.
REST_WIN_S = 0.3
REST_LEG_MEAN = 0.25
REST_GYRO_MEAN = 0.15
REST_CAM_WIN_S = 0.5
REST_CAM_M = 0.005
# First-stop aim (2026-12-23, coordinator): the centre of the close-out band at the lateral measured at the trigger
# (median of the accepted fits of the last 0.3 s), limited to 0.40 to 0.48. Missing lateral: the goal lateral's centre.
AIM_LO_M = 0.40
AIM_HI_M = 0.48
AIM_LAT_WIN_S = 0.3
# Rest timer hysteresis: the timer started at the first rest entry survives flickers; it restarts only when the base walks
# or is pushed: the 0.3 s mean leg rate or gyro over twice the rest threshold, or the range over 10 mm from the rest entry.
RESTART_RATE_X = 2.0
RESTART_RANGE_M = 0.010


def windowed_quiet(leg_mean, gyro_mean, cam_change):
    """True when the base is at rest by the windowed test (None means not known yet: not quiet)."""
    return (leg_mean is not None and gyro_mean is not None and cam_change is not None
            and leg_mean < REST_LEG_MEAN and gyro_mean < REST_GYRO_MEAN and cam_change < REST_CAM_M)


REST_TIMEOUT_S = 6.0          # rest entry to decision, flickers included: a sway that keeps resetting the rest timer holds (2026-12-23)
LAT_JUMP_M = 0.030            # a lateral change between consecutive frames at rest larger than this is not believed
NO_FIT_HOLD_S = 2.0           # blind walk allowed this long without a fit (approach); dead reckoning brakes within it
REST_GAP_S = 0.3              # a fit gap longer than this restarts the rest average (depth arrives at 10 Hz)
STEP_BLIND_S = 0.5            # a step-in may walk this long without an accepted fit only after a measured drop
STEP_TRAVEL_M = 0.02          # a step-in may brake only after this much range travel since its rest (no brake before motion)
# Step-in pulse table (coordinator 2026-12-22): starts EMPTY. A step-in is commanded only when a measured row covers
# the needed distance. Row: (speed m/s, duration s, travel m, spread m). Until measured, a short stop holds
# 'step_too_small'. The 0.20 m/s creep is not a usable step (gait dead zone, measured 2026-12-22).
PULSE_TABLE = []
# Lateral-dependent acceptance band (preliminary, complete arm chains at each lateral, coordinator 2026-12-22):
# lateral -0.03: 0.46 to 0.50; 0.02: 0.38 to 0.48; 0.07: 0.38 to 0.42. Linear between points, clamped outside.
BAND_LAT_M = (-0.03, 0.02, 0.07)
BAND_LO_M = (0.46, 0.38, 0.38)
BAND_HI_M = (0.50, 0.48, 0.42)


def pulse_row(distance, table=None):
    """The smallest measured pulse that covers distance with its spread, or None (then the step-in is not commanded)."""
    rows = PULSE_TABLE if table is None else table
    ok = [r for r in rows if r[2] >= distance + r[3]]
    return min(ok, key=lambda r: r[2]) if ok else None


def window_band(lat):
    """(range_lo, range_hi) at a lateral (m), piecewise linear over BAND_LAT_M, clamped outside."""
    xs = BAND_LAT_M
    if lat <= xs[0]:
        return BAND_LO_M[0], BAND_HI_M[0]
    if lat >= xs[-1]:
        return BAND_LO_M[-1], BAND_HI_M[-1]
    for k in range(len(xs) - 1):
        if xs[k] <= lat <= xs[k + 1]:
            f = (lat - xs[k]) / (xs[k + 1] - xs[k])
            lo = BAND_LO_M[k] + f * (BAND_LO_M[k + 1] - BAND_LO_M[k])
            hi = BAND_HI_M[k] + f * (BAND_HI_M[k + 1] - BAND_HI_M[k])
            return lo, hi
    return BAND_LO_M[1], BAND_HI_M[1]
NEAR_RACK_M = 0.60            # 'near the rack' for the stale-measurement rule (coordinator, 2026-12-22)
NO_FIT_NEAR_S = 0.6           # gap (s) allowed near the trigger before the no-fit hold; shorter gaps are dead-reckoned
BRAKE_TIMEOUT_S = 3.0         # braking longer than this without rest holds
# Upper bound for walking without an accepted fit (coordinator decision 2026-12-23, option a): after BLIND_UPPER_S the
# walk brakes and the rest measurement takes over, instead of the 'no_fit' hold. Set to NO_FIT_HOLD_S (2.0 s): the
# dead-reckoning brake (within NO_FIT_HOLD_S) keeps every stop it made before, so only the old hold is replaced.
# Recorded gaps (closeout-s7-r1, hold15-s7-first-r1, hold15-s9001-first-r1, dock4-s7-stand12-r1): accepted fits at
# 0.1 s cadence; the only gap above 0.25 s is the 1.8 s failure of closeout-s7-r1 (45.5 to 47.3 s), below 2.0 s, so
# the recorded walks show 0 interruptions by this bound.
BLIND_UPPER_S = NO_FIT_HOLD_S
COAST_MEAN_M = 0.091          # recorded coast after the brake (mean 0.0905 of 12 runs, SD 0.035)
COAST_SD_M = 0.035
COAST_MAX_M = COAST_MEAN_M + 2 * COAST_SD_M      # 0.161 m: the coast used to keep the stop at or beyond GOAL_RANGE_M
WALK_MIN_MPS = 0.05           # speed above which the base counts as walking (a step-in brakes only after this)
RUNOUT_MIN_BRAKE_MPS = 0.20   # run-out learned only from brakes at or above this speed
RUNOUT_MAX_M = 0.30           # learned run-out above this is discarded (not a stop)

GATE_FRAMES = 5               # consecutive valid fits that must agree (consistency gate)
GATE_LAT_SPREAD_M = 0.005
GATE_RANGE_SPREAD_M = 0.020
GATE_POST_Y_M = -0.150        # destination post, world y (edge of the last post)
# Waist guard. Nominal = the carry posture's waist, which the carry holds at its start encoder angles (carry.py
# posture: base = encoder pose, waist not ramped unless WAIST_TO_ZERO or the planner is on). Recorded carry runs
# (dock4-s9001-first-r1, dock4-s7-stand12-r1, dock2-s9001-new-r1, trajectory qpos): yaw -0.001..0.002,
# roll -0.005..0.001, pitch 0.004..0.011 rad. Tolerance 0.05 rad (about 3 deg) per axis.
WAIST_NOMINAL_RAD = (0.0, 0.0, 0.0)
WAIST_TOL_RAD = 0.05

ENV = 'TRIM_ONE_CLOSEOUT'


def enabled():
    """TRIM_ONE_CLOSEOUT=1 turns the close-out on. Default off: the destination path is unchanged."""
    return os.environ.get(ENV, '0') == '1'


def _finite(*xs):
    return all(x is not None and math.isfinite(x) for x in xs)


def _cautious_runout():
    return RUNOUT_MEAN_M + RUNOUT_SD_M


@dataclass
class CloseoutState:
    goal_range: float = GOAL_RANGE_M      # goal range (m), from the reach map
    range_lo: float = WINDOW_LO_M         # accepted range band (m)
    range_hi: float = WINDOW_HI_M
    goal_lat: float = 0.02        # goal lateral (m)
    lat_tol: float = LAT_TOL_M    # accepted lateral (+/- m)
    goal_yaw: float = 0.0
    yaw_tol: float = math.radians(5.0)   # accepted yaw (+/- rad)
    runout_first: float = RUNOUT_LOGGED_COMP_M  # run-out for the first brake, on the navigation (compensated logged) basis
    runout_est: float = field(default_factory=_cautious_runout)
    stage: str = 'approach'
    hold_reason: str = None
    aim: float = AIM_FIRST_M
    first_done: bool = False
    step_ins: int = 0
    brake_range: float = None
    brake_t: float = None
    brake_speed: float = None
    rest_frames: list = field(default_factory=list)
    rest_t0: float = None
    rest_entry_t: float = None
    rest_range0: float = None
    lat_hist: list = field(default_factory=list)
    last_frame_id: object = None
    last_lat: float = None
    last_fit_t: float = None
    last_valid_range: float = None
    no_fit_since: float = None
    step_r0: float = None
    step_speed: float = 0.0       # set by a measured pulse row only
    done_range: float = None      # the rest mean that ended in 'done' (the corridor uses the same value)
    done_lat: float = None        # the rest lateral mean that ended in 'done' (the corridor band uses the same value)
    slanted: bool = True          # window from window_band(lateral); False uses range_lo / range_hi
    log: list = field(default_factory=list)

    def note(self, t, kind, **kw):
        row = dict(t=round(t, 3), kind=kind)
        row.update({k: (round(v, 4) if isinstance(v, float) else v) for k, v in kw.items()})
        self.log.append(row)


def first_aim(lat=None):
    """Centre of the close-out band at a lateral (m), limited to AIM_LO_M..AIM_HI_M. lat None: the goal lateral 0.02."""
    lo, hi = window_band(0.02 if lat is None else float(lat))
    return min(max((lo + hi) / 2.0, AIM_LO_M), AIM_HI_M)


def brake_trigger_range(aim=AIM_FIRST_M, runout=None):
    """Brake when the visual range reaches aim + run-out. With the first-stop aim of 0.42 m (preliminary) and the
    mean run-out (0.084 m) the trigger is 0.504 m; the worst recorded run-out (0.132 m) ends at 0.42 - 0.048 = 0.372 m."""
    ro = _cautious_runout() if runout is None else runout
    return aim + ro


def waist_nominal(waist, nominal=WAIST_NOMINAL_RAD, tol=WAIST_TOL_RAD):
    """Waist guard: waist = (yaw, roll, pitch) rad, the encoder angles. True when every axis is within tol of the
    nominal carry posture. None (no waist reading) counts as not nominal."""
    if waist is None or not _finite(*waist):
        return False
    return all(abs(float(w) - float(n)) <= tol for w, n in zip(waist, nominal))


def decide(st, t, rng, lat, yaw, speed, at_rest, fit_ok, walking_speed=0.28, frame_id=None, waist=None, confirmed=True, motion_reset=False):
    """One decision. rng, lat, yaw are the measurement (ignored unless fit_ok). Non-finite values count as no fit.
    waist (optional, rad yaw/roll/pitch): a valid fit taken with the waist off its nominal posture holds with
    reason 'waist_not_nominal' (the head camera moves with the waist, so the fit is not in the nominal frame)."""
    if st.stage == 'done':
        return ('done', None)
    if st.stage == 'hold':
        return ('hold', st.hold_reason)
    if waist is not None and fit_ok and not waist_nominal(waist):
        st.stage = 'hold'
        st.hold_reason = 'waist_not_nominal'
        st.note(t, 'hold', reason='waist_not_nominal', waist=[round(float(w), 4) for w in waist])
        return ('hold', 'waist_not_nominal')
    act = _decide(st, t, rng, lat, yaw, speed, at_rest, fit_ok, walking_speed, frame_id, confirmed, motion_reset)
    if act[0] == 'hold':
        st.stage = 'hold'
        st.hold_reason = act[1]
        st.note(t, 'hold', reason=act[1])
    return act


def _decide(st, t, rng, lat, yaw, speed, at_rest, fit_ok, walking_speed, frame_id, confirmed=True, motion_reset=False):
    fit_ok = bool(fit_ok) and _finite(rng, lat, yaw)
    if st.stage == 'rest' and st.rest_entry_t is not None and t - st.rest_entry_t > REST_TIMEOUT_S:
        return ('hold', 'rest_timeout')        # checked before the fit split: refused fits or flickers cannot delay it
    if fit_ok and st.stage in ('rest',) and st.last_lat is not None and abs(lat - st.last_lat) > LAT_JUMP_M:
        st.note(t, 'lateral_jump', lat=lat, prev=st.last_lat)
        fit_ok = False                       # wrong edge at rest: not believed
    if fit_ok:
        st.last_lat = lat
        st.lat_hist.append((t, float(lat)))
        st.no_fit_since = None
        st.last_valid_range = rng
        st.last_fit_t = t
    else:
        if st.no_fit_since is None:
            st.no_fit_since = t
        if st.stage in ('approach', 'stepwalk') and st.last_valid_range is not None and st.last_fit_t is not None:
            # dead reckoning over a short gap: the walk is at the commanded speed, so the range is the last fit minus the travel
            vx = st.step_speed if st.step_ins > 0 else (speed if speed is not None else 0.0)
            r_dr = st.last_valid_range - vx * (t - st.last_fit_t)
            trig_dr = brake_trigger_range(aim=st.aim, runout=st.runout_est if st.first_done else st.runout_first)
            # a step brakes on dead reckoning only after an accepted fit has measured the travel (the commanded speed alone does not count)
            travelled = st.stage == 'approach' or (st.step_r0 is not None and st.last_valid_range <= st.step_r0 - STEP_TRAVEL_M)
            if t - st.last_fit_t <= NO_FIT_HOLD_S and r_dr <= trig_dr and travelled and (st.stage == 'approach' or speed > WALK_MIN_MPS):
                st.stage = 'braking'
                st.brake_range = r_dr
                st.brake_t = t
                st.brake_speed = speed
                st.note(t, 'brake_dead_reckoned', range=r_dr, last_fit_age=t - st.last_fit_t, trigger=trig_dr)
                return ('brake', None)
        if st.stage in ('approach', 'stepwalk') and st.last_valid_range is not None \
                and st.last_valid_range <= NEAR_RACK_M \
                and st.last_fit_t is not None and t - st.last_fit_t > NO_FIT_NEAR_S:
            return ('hold', 'no_fit_near')
        if st.stage == 'approach' and st.last_valid_range is not None and st.last_fit_t is not None \
                and t - st.last_fit_t > BLIND_UPPER_S:
            r_up = st.last_valid_range - walking_speed * (t - st.last_fit_t)     # dead-reckoned range (commanded speed)
            # upper bound (2026-12-23): walking blind this long brakes now; the coast (mean + 2 SD) must not take the
            # stop below GOAL_RANGE_M, so a predicted range inside that margin is logged, not hidden
            margin_ok = r_up - COAST_MAX_M >= GOAL_RANGE_M
            st.stage = 'braking'
            st.brake_range = r_up
            st.brake_t = t
            st.brake_speed = speed
            st.no_fit_since = t              # the 'no_fit' hold counts from this brake, not from the walk
            st.note(t, 'brake_blind_upper', range=r_up, last_fit_age=t - st.last_fit_t, margin_ok=margin_ok)
            return ('brake', None)
        if t - st.no_fit_since > NO_FIT_HOLD_S:
            return ('hold', 'no_fit')
        if st.stage == 'approach' and st.last_valid_range is None:
            return ('stand', None)             # no accepted fit yet: never walk blind (review 2026-12-23, scripted refusal run)
        if st.stage == 'approach':
            return ('walk', st.step_speed if st.step_ins > 0 else walking_speed)
        if st.stage == 'stepwalk':
            # a step must measure its travel: no accepted fit for STEP_BLIND_S with no measured drop -> hold, not a blind walk
            measured = st.last_valid_range is not None and st.step_r0 is not None and st.last_valid_range <= st.step_r0 - STEP_TRAVEL_M
            if not measured and st.last_fit_t is not None and t - st.last_fit_t > STEP_BLIND_S:
                return ('hold', 'step_no_measurement')
            return ('walk', st.step_speed)
        if st.stage == 'braking':
            if t - st.brake_t > BRAKE_TIMEOUT_S:
                return ('hold', 'brake_timeout')
            return ('brake', None)
        if st.stage == 'rest':
            # a real gap in the fits (not one missed tick) restarts the rest average
            if st.last_fit_t is not None and t - st.last_fit_t > REST_GAP_S:
                st.rest_frames = []
            if motion_reset:                 # a push or walk with refused fits restarts the timer too (review 2026-12-23)
                st.rest_frames = []
                st.rest_t0 = None
            return ('stand', None)

    if st.stage in ('approach', 'stepwalk'):
        vx = st.step_speed if st.step_ins > 0 else walking_speed
        if not fit_ok:
            return ('walk', vx)
        if not st.first_done:
            # the first-stop aim follows the lateral measured now (median of the accepted fits of the last 0.3 s)
            st.lat_hist[:] = [e for e in st.lat_hist if t - e[0] <= AIM_LAT_WIN_S]
            lats = sorted(e[1] for e in st.lat_hist)
            med = None if not lats else lats[len(lats) // 2] if len(lats) % 2 else 0.5 * (lats[len(lats) // 2 - 1] + lats[len(lats) // 2])
            st.aim = first_aim(med)
            st.note(t, 'aim', aim=round(st.aim, 4), lat=None if med is None else round(med, 4))
        if st.first_done:
            trig = brake_trigger_range(aim=st.aim, runout=st.runout_est)
        else:
            trig = brake_trigger_range(aim=st.aim, runout=st.runout_first)
        # a step-in must have left rest before it may brake (a brake at standstill is not a stop)
        moving = speed is not None and speed > WALK_MIN_MPS
        travelled = st.step_r0 is None or rng <= st.step_r0 - STEP_TRAVEL_M
        if rng <= trig and (st.stage == 'approach' or (moving and travelled)):
            st.stage = 'braking'
            st.brake_range = rng
            st.brake_t = t
            st.brake_speed = speed
            st.note(t, 'brake', range=rng, speed=speed, runout_est=st.runout_est, trigger=trig, step_ins=st.step_ins)
            return ('brake', None)
        return ('walk', vx)

    if st.stage == 'braking':
        if t - st.brake_t > BRAKE_TIMEOUT_S:
            return ('hold', 'brake_timeout')
        if not at_rest:
            return ('brake', None)
        st.stage = 'rest'
        st.rest_frames = []
        st.rest_t0 = t
        st.rest_entry_t = t
        st.rest_range0 = float(rng) if fit_ok else None
        st.last_frame_id = None
        st.last_lat = None                   # re-baseline the wrong-edge guard on rest entry
        st.note(t, 'rest', range_at_brake=st.brake_range)

    if st.stage == 'rest':
        if motion_reset:
            st.rest_frames = []
            st.rest_t0 = None                # the base walks or is pushed: the rest timer restarts at the next quiet tick
            if fit_ok:
                st.rest_range0 = float(rng)  # re-anchor: a settle that stays moved must not reset every tick (review 2026-12-23)
            return ('stand', None)
        if not at_rest:
            st.rest_frames = []              # a flicker drops its frames; the rest timer keeps running from the entry
            return ('stand', None)
        if st.rest_t0 is None:
            st.rest_t0 = t                   # a flicker in rest restarts the timer (no None arithmetic)
        if not fit_ok:
            return ('stand', None)
        if not confirmed:
            # the final stance is not confirmed by both gates yet: stand and measure, hold after STANCE_CONFIRM_S
            if t - st.rest_t0 > STANCE_CONFIRM_S:
                return ('hold', 'stance_not_confirmed')
            return ('stand', None)
        if frame_id is None or frame_id != st.last_frame_id:
            st.rest_frames.append((rng, lat, yaw))
            st.last_frame_id = frame_id
        if len(st.rest_frames) < FIT_MIN_FRAMES or t - st.rest_t0 < MIN_REST_S:
            return ('stand', None)
        last = st.rest_frames[-FIT_MIN_FRAMES:]
        r = sum(x[0] for x in last) / len(last)
        e = sum(x[1] for x in last) / len(last)
        y = sum(x[2] for x in last) / len(last)
        if st.brake_range is not None and st.brake_speed is not None and st.brake_speed >= RUNOUT_MIN_BRAKE_MPS:
            obs = st.brake_range - r
            if 0.0 < obs < RUNOUT_MAX_M:
                st.runout_est = max(RUNOUT_MEAN_M, obs)      # never below the recorded mean
                st.note(t, 'runout_update', observed=obs, est=st.runout_est, speed=st.brake_speed)
        st.note(t, 'rest_measure', range=r, lat=e, yaw=y, n=len(last), runout_est=st.runout_est)
        err_r = r - st.goal_range
        err_e = e - st.goal_lat
        lo, hi = window_band(e) if st.slanted else (st.range_lo, st.range_hi)
        if lo - 1e-9 <= r <= hi + 1e-9 and abs(err_e) <= st.lat_tol and abs(y - st.goal_yaw) <= st.yaw_tol:
            st.stage = 'done'
            st.done_range = r
            st.done_lat = e
            st.note(t, 'done', range=r, lat=e, yaw=y)
            return ('done', None)
        if r < lo:
            return ('hold', 'overshoot')
        if st.step_ins >= MAX_STEP_INS:
            return ('hold', 'step_budget')
        if abs(err_e) > st.lat_tol:
            return ('hold', 'lateral_outside')
        if abs(y - st.goal_yaw) > st.yaw_tol:
            return ('hold', 'yaw_outside')
        # above the window: walk at the measured pulse speed; the brake trigger (goal + run-out) is already passed, so the walk brakes
        # right after it starts moving and the stop lands near the goal (or in the window)
        step = min(max(err_r - st.runout_est, 0.0), STEP_MAX_M)
        row = pulse_row(step)
        if row is None:
            return ('hold', 'step_too_small')     # no measured pulse covers the step: no step-in is commanded
        st.step_speed = float(row[0])
        st.step_ins += 1
        st.aim = st.goal_range
        st.first_done = True
        st.step_r0 = r                       # range at this rest: the step must travel STEP_TRAVEL_M before it may brake
        st.stage = 'stepwalk'
        st.note(t, 'step', metres=step, index=st.step_ins, err_r=err_r)
        return ('step', step)
    return ('hold', 'unknown_stage')


Measurement = namedtuple('Measurement', 'range_m lat_m yaw_rad quality age_s source')


def fit_measurement(t, rng, edge_pelvis, pelvis_y, yaw_rad, gate, source='fit'):
    """Adapter from the depth fit to Measurement. None unless the consistency gate accepts."""
    if rng is None or edge_pelvis is None or not _finite(rng, edge_pelvis, pelvis_y, yaw_rad):
        gate.push(None, None, None)
        return None
    ok, wy = gate.push(rng, edge_pelvis, pelvis_y)
    if not ok:
        return None
    return Measurement(range_m=float(rng), lat_m=float(wy), yaw_rad=float(yaw_rad), quality=float(len(gate.buf)),
                       age_s=0.0, source=source)


class ConsistencyGate:
    """Wrong-edge guard: GATE_FRAMES consecutive fits agree on the post edge (world y, spread <= 5 mm) and on
    range (<= 20 mm), and the median edge lies within 3 cm of the expected post. Pelvis y is policy odometry."""

    def __init__(self, post_y=GATE_POST_Y_M, n=GATE_FRAMES):
        self.post_y = post_y
        self.n = n
        self.buf = []

    def push(self, rng, edge_pelvis, pelvis_y):
        if rng is None or edge_pelvis is None or pelvis_y is None or not _finite(rng, edge_pelvis, pelvis_y):
            self.buf = []
            return False, None
        wy = pelvis_y + edge_pelvis
        self.buf.append((rng, wy))
        self.buf = self.buf[-self.n:]
        if len(self.buf) < self.n:
            return False, wy
        ws = [b[1] for b in self.buf]
        rs = [b[0] for b in self.buf]
        ok = (max(ws) - min(ws) <= GATE_LAT_SPREAD_M and max(rs) - min(rs) <= GATE_RANGE_SPREAD_M
              and abs(sorted(ws)[len(ws) // 2] - self.post_y) <= 0.03)
        return bool(ok), wy


# Final stance (coordinator 2026-12-22): at rest the stance is confirmed only when REST_CONS_N consecutive fits agree
# (edge within REST_CONS_EDGE_M, range within REST_CONS_RANGE_M) AND they match the accepted fit within STANCE_RANGE_M and
# STANCE_YAW_RAD. Not confirmed for STANCE_CONFIRM_S after rest began -> hold 'stance_not_confirmed'.
REST_CONS_N = 5
REST_CONS_EDGE_M = 0.005
REST_CONS_RANGE_M = 0.020
STANCE_RANGE_M = 0.010
STANCE_YAW_RAD = math.radians(1.0)
STANCE_CONFIRM_S = 2.0
WALK_JUMP_YAW_RAD = math.radians(5.0)   # a walking brake needs a fit whose heading is within this of the last accepted one


# Refusal of a rest fit on heading alone (coordinator 2026-12-22, variant A): the narrow rack-fit heading search is +/-6 deg
# about the seed heading, so a fit at 5 deg or more is at the edge of the search and is not used for the stance. A fit whose
# heading differs from the pelvis gyro heading by more than REST_GYRO_TOL_RAD is refused as well (gyro good to about 0.1 deg).
REST_HEAD_LIMIT_RAD = math.radians(5.0)
REST_GYRO_TOL_RAD = math.radians(3.0)


def rest_refusal(heading_rad, gyro_rad=None):
    """Reason a rest fit is refused on its heading, or None. Heading reasons: 'heading_limit', 'gyro_disagree'.
    gyro_rad must be a reference of the same kind as the fit heading (the fit bias is already fit minus gyro attitude),
    e.g. a trusted earlier bias; passing the raw gyro yaw would refuse a correct fit. Not wired (no caller passes it)."""
    if not math.isfinite(heading_rad):
        return None
    if abs(heading_rad) >= REST_HEAD_LIMIT_RAD:
        return 'heading_limit'
    if gyro_rad is not None and math.isfinite(gyro_rad) and abs(heading_rad - gyro_rad) > REST_GYRO_TOL_RAD:
        return 'gyro_disagree'
    return None


class RestConsistency:
    """Rest-only wrong-edge check: REST_CONS_N consecutive fits (edge in the pelvis frame, range, heading) agree.
    The pelvis is still at rest, so the edge in the pelvis frame is a valid spread test (no odometry needed)."""

    def __init__(self, n=REST_CONS_N):
        self.n = n
        self.buf = []

    def push(self, rng, edge_pelvis, heading_rad, gyro_rad=None):
        if not _finite(rng, edge_pelvis, heading_rad) or rest_refusal(heading_rad, gyro_rad) is not None:
            self.buf = []
            return False
        self.buf = (self.buf + [(rng, edge_pelvis, heading_rad)])[-self.n:]
        return self.ok()

    def ok(self):
        if len(self.buf) < self.n:
            return False
        rs = [b[0] for b in self.buf]
        es = [b[1] for b in self.buf]
        hs = [b[2] for b in self.buf]
        return (max(rs) - min(rs) <= REST_CONS_RANGE_M and max(es) - min(es) <= REST_CONS_EDGE_M
                and max(hs) - min(hs) <= STANCE_YAW_RAD)

    def mean(self):
        n = max(1, len(self.buf))
        return (sum(b[0] for b in self.buf) / n, sum(b[2] for b in self.buf) / n)


def stance_confirmed(fit_rng, fit_yaw, cons):
    """True when the rest consistency holds and the accepted fit agrees with it (10 mm, 1 deg)."""
    if fit_rng is None or fit_yaw is None or not cons.ok():
        return False
    r_m, y_m = cons.mean()
    return abs(fit_rng - r_m) <= STANCE_RANGE_M and abs(fit_yaw - y_m) <= STANCE_YAW_RAD


def closeout_spec():
    """The one-stop close-out window as a TRIM_ONE_NEW spec (navigation.read_one_spec keys). Goal 0.38 m range,
    lateral +0.02 m, +-0.04 m lateral, +-5 deg yaw, heading 0. The close-out window is WINDOW_LO_M..WINDOW_HI_M
    (0.38..0.44 m, preliminary); tol_range_m is the navigation window's half width and is not used by the close-out.
    Parameters, not measured."""
    return dict(range_m=GOAL_RANGE_M, lateral_m=0.02, heading_deg=0.0, tol_range_m=0.06, tol_lat_m=LAT_TOL_M, tol_yaw_deg=5.0)


def brake_lead_m():
    """Navigation brake lead under the close-out: the trigger is aim + run-out (brake_trigger_range) in visual range,
    i.e. goal + lead with lead = run-out (logged, compensated) + (aim - goal)."""
    return RUNOUT_LOGGED_COMP_M + (first_aim(0.02) - GOAL_RANGE_M)     # the live first-stop aim at the goal lateral (0.43)


def compensate(hist, t_frame, t_now, rng, y, yaw_now=0.0):
    """Age compensation for a fit taken at t_frame and used at t_now (item 1).

    hist: list of (t, dt, vx, vy, psi) sent body-frame commands (m/s, m/s, rad) with the sample time t and the
    interval dt it covered, newest last. The travel since t_frame is the integral of the command history over
    (t_frame, t_now]: world dx = vx cos(psi) - vy sin(psi) (range shrinks by dx), dy = vx sin(psi) + vy cos(psi).
    Returns (range_now, y_now). Policy-side only: the history is the robot's own commands, no truth.
    """
    dr = 0.0
    dy = 0.0
    for (t, dt, vx, vy, psi) in hist:
        if t <= t_frame or t > t_now:      # an entry at t covers the interval (t - dt, t]
            continue
        dt = min(dt, t - t_frame)          # only the part of the interval after the frame
        dx = vx * math.cos(psi) - vy * math.sin(psi)
        dyy = vx * math.sin(psi) + vy * math.cos(psi)
        dr += dx * dt
        dy += dyy * dt
    return rng - dr, y + dy


def prune(hist, t_now, keep_s=1.0):
    """Drop history older than keep_s (the compensation never looks back further than the largest age used)."""
    return [h for h in hist if h[0] >= t_now - keep_s]


RES_RANGE_M = 0.020            # residual gate: range residual against the dead-reckoned prediction
RES_LAT_STAND_M = 0.005        # lateral residual while standing
RES_LAT_WALK_M = 0.010         # lateral residual while walking
RES_INIT_N = 3                 # consistent fits needed to start the lock
RES_LOCK_GAP_S = 0.6           # a gap longer than this drops the lock (the next fits must start it again)
YAW_GATE_DEG = -30.0          # the lateral is accepted only above this heading for braking (coordinator, 2026-12-22)


class ResidualGate:
    """Item 2: a fit is accepted when its range and lateral agree with the prediction from the last accepted fit,
    dead-reckoned with the command history (compensate). Starting the lock needs RES_INIT_N consecutive fits that
    agree with each other (5 mm lateral, 20 mm range) and lie within plaus_m of the goal lateral.
    Inputs: time, visual range, lateral (the navigation's self.y, same frame as goal[1]), walking flag, history."""

    def __init__(self, goal_lat=0.02, plaus_m=0.35, init_n=RES_INIT_N):
        self.goal_lat = goal_lat          # navigation lateral frame (goal[1]); self.y is the navigation lateral
        self.plaus_m = plaus_m            # the lock starts only near the goal lateral (wrong edges sit 0.2 m and more away)
        self.init_n = init_n
        self.lock = None          # (t, range, lat) of the last accepted fit
        self.buf = []             # init buffer (t, range, lat)

    def push(self, t, rng, lat, walking, hist, yaw=None):
        """yaw (policy gyro yaw, rad): fits are accepted only above YAW_GATE_DEG (the wrong edges sit at the turn)."""
        if rng is None or lat is None or not _finite(rng, lat) or (yaw is not None and yaw < math.radians(YAW_GATE_DEG)):
            self.buf = []
            return False
        if self.lock is not None and t - self.lock[0] > RES_LOCK_GAP_S:
            self.lock = None
            self.buf = []
        if self.lock is None:
            self.buf = (self.buf + [(t, rng, lat)])[-self.init_n:]
            if len(self.buf) < self.init_n:
                return False
            # bring each buffered fit to the newest time before comparing (walking changes the range by 28 mm per 100 ms)
            adj = [compensate(hist, tb, t, rb, lb) for (tb, rb, lb) in self.buf]
            rs = [x[0] for x in adj]
            ls = [x[1] for x in adj]
            ok = (max(ls) - min(ls) <= RES_LAT_STAND_M and max(rs) - min(rs) <= RES_RANGE_M
                  and abs(sorted(ls)[len(ls) // 2] - self.goal_lat) <= self.plaus_m)
            if ok:
                self.lock = (t, sum(rs) / len(rs), sum(ls) / len(ls))
                self.buf = []
                return True
            return False
        t0, r0, y0 = self.lock
        r_pred, y_pred = compensate(hist, t0, t, r0, y0)
        tol = RES_LAT_WALK_M if walking else RES_LAT_STAND_M
        if abs(rng - r_pred) <= RES_RANGE_M and abs(lat - y_pred) <= tol:
            self.lock = (t, rng, lat)
            return True
        return False


# Lateral safety net (coordinator 2026-12-22, item 2, simplest version). Pure decision only; not wired into the walk yet.
# FINAL_LEG_LAT_M is an ASSUMPTION (lateral the final forward leg is taken to correct on its own); it must be measured.
# Offsets that leave a turn-walk-turn walk below WALK_MIN_CLEAN_M are not commanded blind (0.20 m/s gave -1 to 80 mm).
FINAL_LEG_LAT_M = 0.06
# Walking gate (decided 2026-12-22): while walking and braking a fit is accepted when it is plausible against the last
# accepted fit advanced by the commanded speed: range within WALK_PLAUS_RANGE_M, lateral within WALK_PLAUS_LAT_M, and
# (when a gyro reference exists) heading within REST_GYRO_TOL_RAD of it. The strict ResidualGate decides 'stance reached'.
WALK_PLAUS_RANGE_M = 0.060
WALK_PLAUS_LAT_M = 0.040
WALK_REF_EXPIRE_S = 0.6      # no accepted fit for this long: the walking reference is dropped and the strict lock decides
WALK_DRIFT_M = 0.10          # range may differ from the last strict-locked fit advanced by the speed by at most this
WALK_DRIFT_AGE_S = 1.0       # the drift bound applies for this long after the strict-locked anchor


def walk_drift_ok(strict_ref, t, r, speed):
    """strict_ref: (t, range) of the last strict-locked fit. True when the range is within WALK_DRIFT_M of it advanced by
    the commanded speed (bounds the build-up of small per-fit steps)."""
    t0, r0 = strict_ref
    if float(t) - float(t0) > WALK_DRIFT_AGE_S:
        return True                       # the anchor is old: the speed error would dominate; the plausibility gate decides
    pred = r0 - float(speed) * max(float(t) - float(t0), 0.0)
    return abs(float(r) - pred) <= WALK_DRIFT_M


def walk_plausible(last, t, r, y, speed, bias=None, gyro_ref=None):
    """last: (t, range, lateral) of the last accepted fit, or None. True when the fit is plausible for a walking step."""
    if last is None or not _finite(r, y):
        return False
    t0, r0, y0 = last
    pred = r0 - float(speed) * max(float(t) - float(t0), 0.0)
    if abs(r - pred) > WALK_PLAUS_RANGE_M or abs(y - y0) > WALK_PLAUS_LAT_M:
        return False
    if gyro_ref is not None and bias is not None and abs(float(bias) - float(gyro_ref)) > REST_GYRO_TOL_RAD:
        return False
    return True
WALK_MIN_CLEAN_M = 0.30


def lateral_plan(lat_err_m, corrections_done, table=None):
    """Decide the lateral action for an accepted fit at 0.8 to 0.9 m.

    lat_err_m: measured lateral minus the aim lateral (m). Returns (action, detail):
      ('none', None)                 the final leg corrects it
      ('turn_walk', move_m)          one turn-walk-turn of the measured difference (only when a calibrated pulse row exists)
      ('hold', 'lateral_uncorrectable')  otherwise, or after one correction already made
    """
    if not math.isfinite(lat_err_m):
        return ('hold', 'lateral_uncorrectable')
    if abs(lat_err_m) <= FINAL_LEG_LAT_M:
        return ('none', None)
    if corrections_done >= 1:
        return ('hold', 'lateral_uncorrectable')
    move = math.copysign(abs(lat_err_m) - FINAL_LEG_LAT_M, lat_err_m)    # aim at the nearest band point, not the centre
    if abs(move) < WALK_MIN_CLEAN_M or pulse_row(abs(move), table) is None:
        return ('hold', 'lateral_uncorrectable')
    return ('turn_walk', move)


POSTURE_WAIST_TOL_RAD = 0.05     # waist yaw/roll/pitch (joints 12-14) nominal 0.00 rad (recorded runs)
POSTURE_ARM_TOL_RAD = 0.10       # ASSUMPTION for the arm: to be measured against recorded carry posture
POSTURE_TRIES = 2                # one new posture attempt after the first failure


def posture_check(arm_err_rad, waist_err_rad, attempt):
    """Carry-posture guard before the walk. arm_err_rad / waist_err_rad: largest absolute joint error (rad) of the
    arm and waist groups from their targets, encoders only. attempt: 1 for the first try, 2 for the retry.
    Returns (action, reason): ('walk', None) when reached; ('retry', reason) once; ('hold', reason) otherwise."""
    if not (math.isfinite(arm_err_rad) and math.isfinite(waist_err_rad)):
        reason = 'posture_unreadable'
    elif waist_err_rad > POSTURE_WAIST_TOL_RAD:
        reason = 'waist_not_reached'
    elif arm_err_rad > POSTURE_ARM_TOL_RAD:
        reason = 'arm_not_reached'
    else:
        return ('walk', None)
    if attempt < POSTURE_TRIES:
        return ('retry', reason)
    return ('hold', reason)
