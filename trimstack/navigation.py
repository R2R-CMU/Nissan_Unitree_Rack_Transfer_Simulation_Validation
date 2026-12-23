"""Unloaded rack-to-rack navigation mission: S13 dock -> destination dock (DEST_SLOT) -> aisle start. Simulation only.

One controller process and one continuous plant; nothing is reset between legs.
  1. The existing S13 visual approach (approach.Approach, unchanged).
  2. Leave the S13 dock (head-depth step back), turn -90 deg, walk across to the destination
     front, turn +90 deg, then a visual approach to a destination opening (DestApproach).
  3. Leave the destination dock (head-depth step back), turn +90 deg, walk to the aisle start
     y, turn -90 deg, then re-anchor on the source rack at the start range.

Controller inputs are joint encoders, joint rates, pelvis gyro and accelerometer, and head depth
every 100 ms. Rack geometry comes from the design files (approach.xml, the S13 and destination observation
stances in reach.json and scene.json) and is used only as the reference for fits.
Truth (base pose, contacts, falls) is read only by the parent harness, for scoring.
"""
import argparse
import hashlib
import json
import multiprocessing as mp
import os
from pathlib import Path
from time import perf_counter

import mujoco as mj
import numpy as np

from . import dock_seq
from . import leg_odometry as _legodo
from . import part_monitor as _pmon
from . import closeout as _closeout
from .approach import Approach, start_qpos, _one_closeout_on, _one_closeout_window_ok
from .locomotion import LocoSkill, nav3_trace, wrap, WALK_SPEED, FORWARD_LEAD, MOVE_TIMEOUT, BACK_SPEED, VIS_LEAD, SETTLE_GYRO, SETTLE_RATE, YAW_TOL
from .motion import observe_qpos
from .policy import Sample
from .unloaded import _model, _joint_set, _score, sonic
from .unloaded_dock import NOMINAL_NOISE, plane_band, rack_front
from .vision import intrinsics

DEST_SLOT = 'D01'            # standing observe pose (base z 0.7842); D07 is a crouch unreachable from a walk
DEST_POST = 'target_post1_0'
# TRIM_ONE_CONTROLLER (development, default off): one SONIC instance from the leg-2 walk through the destination approach,
# the dock hold and the later stands. Off: each stage builds its own instance (unchanged).
ONE_CONTROLLER = os.environ.get('TRIM_ONE_CONTROLLER', '0') == '1'
# TRIM_ONE_LOG=<path> (diagnostic, read only, default unset): every 20 ms the active SONIC network's facing, wz, mode, speed,
# replan flag, reference yaw and plan count, flushed every 5 s. Changes no command.
ONE_LOG_PATH = os.environ.get('TRIM_ONE_LOG') or None
# TRIM_ONE_NEW (development, default off; needs TRIM_ONE_CONTROLLER, and turns on the dock hold): B, the rest rule.
# The dock window is judged only once the destination is at rest: joint rates and gyro under REST_RATE / REST_GYRO for
# REST_HOLD_S, and the heading (estimate) within REST_HEADING_DEG over REST_HEADING_WIN_S. No rest within REST_LIMIT_S fails
# the approach with a reason (no silent go-on). C (yaw by reference, lateral and range by steps) is an empty interface.
ONE_NEW = os.environ.get('TRIM_ONE_NEW', '0') == '1'
REST_LIMIT_S, REST_HOLD_S, REST_HEADING_DEG, REST_HEADING_WIN_S = 10.0, 1.0, 0.3, 3.0
REST_RATE, REST_GYRO = 0.05, 0.05


ONE_CREEP_VX = .28            # TRIM_ONE_NEW creep speed (m/s): 0.20 sits on the walk threshold (ctl-s9001-fold-on stalled at it)
ONE_WALK_MPS, ONE_WALK_PAD_S = .15, 3.0   # walk clock = remaining distance / 0.15 m/s + 3 s (replaces the fixed 5.6 s)
ONE_LAT_MIN = .25             # TRIM_ONE_NEW lateral command is 0 or at least this (commands 0.14 to 0.25 sit in the dead band)


def one_creep_vx(in_creep):
    """Forward command on the creep zone under TRIM_ONE_NEW: ONE_CREEP_VX (the instance CREEP_VX is set to it in carry.py)."""
    return ONE_CREEP_VX if in_creep else None


def one_walk_limit(t_now, ex_rem):
    """Clock limit for the walk (s): now + remaining distance / ONE_WALK_MPS + ONE_WALK_PAD_S. ex_rem in m (may be <= 0)."""
    return float(t_now) + ONE_WALK_PAD_S + max(0., float(ex_rem)) / ONE_WALK_MPS


ONE_THR_VX, ONE_THR_VY, ONE_THR_WZ = .20, .25, .30     # measured SONIC thresholds (forward, lateral, turn)
ONE_LAT_ON = os.environ.get('TRIM_ONE_LAT', '0') == '1'   # TRIM_ONE_NEW lateral parameter (default off): unloaded a50 table shows 70-90 mm in 1 s at 0.25 m/s; loaded cells pending
ONE_LAT_GAIN, ONE_LAT_CAP = 1.35, .30                     # when on: lateral command = gain * error, capped, dead band below ONE_LAT_MIN
ONE_MAX_RETRIES, ONE_APPROACH_MAX_S = 0, 60.          # TRIM_ONE_NEW (c): retries: 0 for loaded docking (walk-back retry off, coordinator decision 2026-12-22; code kept), and the whole approach
ONE_PRE_STAND_S = float(os.environ.get('TRIM_ONE_PRE_STAND_S', '0') or 0) if ONE_NEW else 0.   # TRIM_ONE_NEW: standing time (s) before the first approach (grip test); default 0 = no stand
ONE_SETTLE_S = 4.5                                    # TRIM_ONE_NEW (a): settle timeout after the brake (rest needs a 3 s heading window)
ONE_CLOSEOUT = os.environ.get('TRIM_ONE_CLOSEOUT', '0') == '1' and ONE_NEW   # TRIM_ONE_CLOSEOUT (default off): one-stop close-out, see trimstack/closeout.py
ONE_STOP_DIST_M = _closeout.brake_lead_m() if ONE_CLOSEOUT else .096   # close-out: brake lead = run-out 0.091 (closeout.RUNOUT_LOGGED_COMP_M) + (aim 0.43 - goal 0.38) = 0.141 m at the live aim 0.43 (first_aim at lateral 0.02); flag off: unchanged
#   flag off: ONE_STOP_DIST_M = .096 is the logged-range drop from brake tick to rest at 0.28 m/s, mean of 7 held stops (seed 7: 3, seed 9001: 4; sd 0.02); development only, single runs. True base displacement is shorter (mean 0.057 m, sd 0.015): the gap is the range latency. Flag-gated.
ONE_WALKBACK_MARGIN_M, ONE_WALKBACK_VX, ONE_WALKBACK_MAX_S = .44, .25, 12.   # TRIM_ONE_NEW (3): walk back to goal range + margin (0.95 m at the 0.51 m goal, rack in view), backward speed (admitted by the sanitizer), clock
ONE_BACK_REST_S, ONE_BACK_REST_MAX_S = 2., 6.        # TRIM_ONE_NEW (2): after a walk back, zero command until quiet (rates and gyro) for 2 s, at most 6 s, before forward (no direct reversal)
ONE_GAIT_AVG_S = .8                                   # TRIM_ONE_NEW (1): lateral estimate averaged over this window before steering on it (gait period not yet read from the policy)
# TRIM_ONE_CLOSEOUT (item 4): the approach starts centred on the spec lateral 0.02 m after the mean measured start shift (-0.106 m, DOCK_NOTES): target = 0.02 + 0.106 = 0.126 m absolute = INSERT_Y (0.0725) + 0.0535.
CLOSEOUT_LEG2_SHIFT_M = 0.02 + 0.106 - 0.0725
ONE_LEG2_SHIFT_M = (float(os.environ.get('TRIM_ONE_LEG2_SHIFT', CLOSEOUT_LEG2_SHIFT_M if ONE_CLOSEOUT else 0.10)) if ONE_NEW else 0.)   # TRIM_ONE_NEW (1a): lateral target of the leg-2 stand (m, + = left), so the right-ward start shift (about -0.08 m) lands the walk on the goal line; parameter, default 0.10 under the flag, 0 with it off
ONE_AIM_OFFSET_M = 0.                                 # TRIM_ONE_NEW (1): aim offset of the goal line (m, + = left) against the start shift; from the a50 table, 0 until then
ONE_REF_GAIN, ONE_REF_MAX_STEPS, ONE_REF_MAX_DEG = .74, 2, 12.   # TRIM_ONE_NEW (1b): bench C1c: pelvis turns about 0.74 deg per deg of held reference (one seed, unreviewed); at most two shifts, only for a heading error up to 12 deg
ONE_START_S = .5                                      # TRIM_ONE_NEW (1): the aim offset acts only in the first 0.5 s of the walk (the start shift), then the true goal line
ONE_GOAL_HEADING_RAD = float(os.environ.get('TRIM_ONE_GOAL_HEADING_RAD', '0') or 0) if ONE_NEW else 0.   # TRIM_ONE_NEW (1): heading aim (rad) of the held reference at the brake; parameter, 0 by default (candidate -0.033 from the first approaches, not set)


def one_stop_lead(lead_at_ref, speed, ref_speed=None):
    """TRIM_ONE_NEW (1): brake lead (m) at a commanded speed. Linear in speed through zero from the lead measured at ref_speed
    (ONE_CREEP_VX): one speed is measured, so the linearity is an assumption until zero-command stops at other speeds exist."""
    ref = ONE_CREEP_VX if ref_speed is None else float(ref_speed)
    return float(lead_at_ref) * float(speed) / ref


def one_sanitize(twist):
    """TRIM_ONE_NEW (b, revised): the lateral command is always 0 (sidesteps are hardly realised). The request is admitted
    only when its forward or turn component reaches the measured threshold (0.20 forward, 0.30 turn): a walking robot
    (forward at least 0.20) keeps small turn rates, a standing one needs one component over its threshold, otherwise the
    whole request is 0. Thresholds were measured from standing; they are admission bounds, not a dead-band fix."""
    vx, vy, wz = (float(v) for v in twist)
    if not (np.isfinite(vx) and np.isfinite(wz) and np.isfinite(vy)):
        return np.zeros(3)
    if abs(vx) >= ONE_THR_VX or abs(wz) >= ONE_THR_WZ:
        keep = ONE_LAT_ON and abs(vy) >= ONE_LAT_MIN    # lateral only when the parameter is on and the command clears its dead band
        return np.array([vx, vy if keep else 0., wz])
    return np.zeros(3)


def one_lat_cmd(vy):
    """Lateral command of the approach servo under TRIM_ONE_NEW: 0 when below ONE_LAT_MIN. In practice the servo clip is
    below ONE_LAT_MIN, so the servo gives 0; the brake-hold and retry servos are NOT covered by this (they still send up to
    0.135 m/s). No lateral replacement exists yet (lateral_range_step is an empty stub): TRIM_ONE_NEW is not a complete arm."""
    return float(vy) if abs(float(vy)) >= ONE_LAT_MIN else 0.


ONE_SPEC_DEFAULT = dict(range_m=.51, lateral_m=.0725, heading_deg=0., tol_range_m=.05, tol_lat_m=.03, tol_yaw_deg=float(np.degrees(.0524)))   # = the current 0.0524 rad
ONE_SPEC_RANGES = dict(range_m=(.30, .80), lateral_m=(-.20, .20), heading_deg=(0., 20.), tol_range_m=(1e-3, .075),
                       tol_lat_m=(1e-3, .075), tol_yaw_deg=(.1, 5.))   # tolerances capped at 0.075: _begin_transition rejects beyond it


def read_one_spec(path):
    """TRIM_ONE_NEW goal and window from a small JSON file (item 2). Strict: exactly the six keys, each a finite number
    inside its range, otherwise ValueError (no silent fallback). heading_deg is accepted only at 0 in this version
    (the yaw term of the approach is still zero-heading; item 5 is not built)."""
    import json, math

    def _no_dup(pairs):
        keys = [k for k, _ in pairs]
        if len(keys) != len(set(keys)):
            raise ValueError('ONE spec: duplicate keys')
        return dict(pairs)
    with open(path) as f:
        spec = json.load(f, object_pairs_hook=_no_dup)
    if not isinstance(spec, dict) or set(spec) != set(ONE_SPEC_DEFAULT):
        raise ValueError('ONE spec: keys must be exactly %s' % sorted(ONE_SPEC_DEFAULT))
    out = {}
    for k, v in spec.items():
        if isinstance(v, bool) or not isinstance(v, (int, float)):
            raise ValueError('ONE spec: %s must be a number' % k)
        try:
            v = float(v)
        except OverflowError:
            raise ValueError('ONE spec: %s out of range' % k)
        if not math.isfinite(v):
            raise ValueError('ONE spec: %s must be a finite number' % k)
        lo, hi = ONE_SPEC_RANGES[k]
        if not lo <= float(v) <= hi:
            raise ValueError('ONE spec: %s=%s outside [%s, %s]' % (k, v, lo, hi))
        out[k] = float(v)
    if out['heading_deg'] != 0.:
        raise ValueError('ONE spec: heading_deg must be 0 in this version (heading goal not built, item 5)')
    return out


YAW_STEP_MAX_DEG, YAW_TOTAL_CAP_DEG, YAW_STOP_DEG, YAW_MAX_UPDATES = 5., 5., 1., 3   # item 4 limits


def yaw_reference_correction(yaw_err_deg, applied_deg=0., updates=0):
    """C slot 1: one measure-and-repeat step of the heading reference at rest (item 4). Returns (step_deg, why).
    yaw_err_deg is the TARGET minus the MEASURED heading (deg); the step has the same sign. step_deg is the change of the
    reference to apply now, and 0 means stop, with the reason. applied_deg is the NET reference change already applied
    (signed, the caller accumulates it), updates the count of steps taken. The net value after the step is clipped to
    +/- YAW_TOTAL_CAP_DEG. Not wired into the walk yet: the reference-following gain is not settled (relapse 4 deg after
    step 1, peer report a0fd503224f3217e6)."""
    err = float(yaw_err_deg)
    applied = float(applied_deg)
    if not (np.isfinite(err) and np.isfinite(applied)):
        return 0., 'non-finite input'
    if abs(err) < YAW_STOP_DEG:
        return 0., 'within %.1f deg' % YAW_STOP_DEG
    if int(updates) >= YAW_MAX_UPDATES:
        return 0., 'updates exhausted (%d)' % YAW_MAX_UPDATES
    want = float(np.sign(err)) * min(abs(err), YAW_STEP_MAX_DEG)
    net = float(np.clip(applied + want, -YAW_TOTAL_CAP_DEG, YAW_TOTAL_CAP_DEG))
    step = net - applied
    if abs(step) < 1e-9:
        return 0., 'total cap %.1f deg reached in this direction' % YAW_TOTAL_CAP_DEG
    return step, 'step'



def lateral_range_step(ex, ey):
    """C slot 2 (empty): lateral and range correction as discrete steps. Returns None until the step table
    (a50d36ce9380c0ba7) is in; None means no command."""
    return None
SRC_POST = 'source_post1_0'
START = np.array([-1.45, 1.2725, 0.])       # aisle start pose (start_qpos nominal)
STEP_BACK_LEG1_M = .35                      # leave the S13 dock
STEP_BACK_LEG3_M = .18                      # round 9: step back only far enough to turn at the dock (visual stop)
STAND_S = 1.0                               # SONIC stand before the first primitive (as in loco_study)
ARM_RAMP_S = 1.0                            # arms return to the hanging zero pose before any leg move
CHECK_S = 1.0                               # start-pose visual check window
# --depth-average (opt-in, start check only). Used only when the per-frame fits give fewer than 3. Fixed a priori, not tuned.
AVG_FRAMES_MIN = 5                          # fewest window frames that can be averaged
AVG_VALID_FRAC = .5                         # a pixel is averaged only when at least this share of the window frames is valid
AVG_SWAY_M = .01                            # head-camera pose in the odometry frame (encoders, IMU attitude, odometry) must stay
AVG_SWAY_RAD = np.radians(.3)              # within this of the first window frame
# --point-pool (opt-in, start check only). Used only when the per-frame fits give fewer than 3. Fixed a priori, not tuned.
POOL_FRAMES_MIN = 5                         # fewest window frames that can be pooled
HALF_PI = np.pi / 2
GAP_MIN_M = .12                             # empty band that separates the two racks' front planes
GAP_BIN_M = .01
GAP_MIN_GROUP_M = .10                       # minimum width of the occupied group below the gap
GAP_LO, GAP_HI = -.80, .30                  # pelvis lateral window (same bounds as rack_front)
AISLE_HI = 0.                               # round 11: upper lateral bound for aisle fits (source rack on the right)
CHECK_YAW_M = .10                           # round 11: start-check yaw correction threshold. A turn stops inside YAW_TOL (.05),
                                            # residuals of .05-.07 were measured (round 11k/l), so .05 looped; final tolerance is .16
START_CORR_MIN_M = .10                      # dev/nav3 NAV3_START_CORR: minimum requested correction walk (m)
CORRECT_GAIN = .6                           # round 11: start correction walk commands 60 percent of the visual error (odometry stop overshoot)
AISLE_MIN_GROUP_M = .03                     # round 11: occupied groups narrower than this are noise at the aisle
TOL_XY, TOL_YAW = .075, .16                 # leg success tolerances (as approach_test)
EDGE_BAND_M = .08
POINTS_LAT_MAX = .28                         # _body_points clips pelvis lateral here                            # empty band beyond a single-group edge (fallback only)
ACQUIRE_RANGES = np.arange(.5, 1.65, .1)  # candidate rack-front distances for the first fit (m)
ACQUIRE_LATERAL_M = .5                       # looser lateral gate for the first fit only (m)
REACQ_RANGE_M = .20                         # dev/nav3: lost re-sweep accepts ranges within this of the last accepted range
SEQ_ON = os.environ.get('TRIM_DOCK_SEQ', '0') == '1'   # experiment (default off): sequenced dock law (dock_seq.py)
# TRIM_DEST_WINDOW_BAND (default off): the dock range acceptance is the per-grasp reach band from window_band.py (NOTES 39p,
# 39q), expressed in the aim coordinate and set on the approach as DestApproach.band. Without a band (unknown grasp) the
# window is the fixed |ex| <= range_tol, logged. Retry and done bounds (retry_ex_m) and the lateral and yaw bounds are unchanged.
DEST_WINDOW_BAND = os.environ.get('TRIM_DEST_WINDOW_BAND', '0') == '1'
ABOVE_ON = os.environ.get('TRIM_DOCK_ABOVE_THRESHOLD', '0') == '1'   # experiment (default off): above-threshold dock law (no sub-threshold commands)
ABOVE_VX, ABOVE_VY, ABOVE_WZ = .20, .25, .30          # commands at or above the measured SONIC thresholds (forward .20, lateral .25, turn .30)
ABOVE_FWD_RATE, ABOVE_LAT_RATE, ABOVE_YAW_RATE = .17, .157, .165   # realised rates (m/s, m/s, rad/s) for the pulse durations
ABOVE_PULSE_CAP_S, ABOVE_WAIT_S, ABOVE_TIMEOUT_S, ABOVE_MAX_PULSES = 1.0, .6, 20., 3
ABOVE_LAT_TRIG_M = .035     # lateral error that starts a lateral pulse (the acceptance bound)
ABOVE_EX_M = (-.060, .030)  # acceptance range error ex = range + goal_x (m); positive = pelvis short of the goal
# LATERAL_HOLD_ON (review 2026-12-22): the first-fit lateral check is logged; the hold is off until the start shift is
# accounted for (the leg-2 stand target is 0.106 m off the aim by design, so the hold fires at the start pose)
LATERAL_HOLD_ON = os.environ.get('TRIM_LATERAL_HOLD', '0') == '1'
LAT_CHECK_LO_M, LAT_CHECK_HI_M = 0.80, 0.90   # close-out: range window of the first lateral check (lateral safety net)
ABOVE_YAW_DEG = (-5., 3.)   # acceptance yaw window (deg); the in-place turn aims at ABOVE_YAW_AIM_DEG
ABOVE_YAW_AIM_DEG = -1.0
# TRANSIT NO-BACK CONTINUATION (default off). Odometry only (policy range -x, heading).
# TRIM_TRANSIT_CONTINUE=1: a leg stopped by the momentary range floor stands, walks back to CONT_REGAIN_TO on the stride
#   average (back-walk at BACK_SPEED, the characterised speed), and continues the rest of the leg; at most CONT_MAX times.
# TRIM_TRANSIT_HEADING0=1: hold heading 0 (facing the rack) instead of the leg-start heading yaw0 (separate question).
CONTINUE = os.environ.get('TRIM_TRANSIT_CONTINUE') == '1'
HEADING0 = os.environ.get('TRIM_TRANSIT_HEADING0') == '1'
RANGE_AVG_S = 1.6
CONT_MAX = int(os.environ.get('TRIM_TRANSIT_CONT_MAX') or '2')
CONT_STAND_S = float(os.environ.get('TRIM_TRANSIT_CONT_STAND_S') or '1.0')
from . import post_leg as _plc
CONT_REGAIN_TO = float(os.environ.get('TRIM_TRANSIT_CONT_REGAIN_TO') or str(_plc.RANGE_TARGET_M))
if not (_plc.RANGE_LIMIT_MIN_M <= CONT_REGAIN_TO <= _plc.RANGE_LIMIT_MAX_M):
    raise ValueError('TRIM_TRANSIT_CONT_REGAIN_TO %.3f must lie inside the post-leg limits %.2f to %.2f'
                     % (CONT_REGAIN_TO, _plc.RANGE_LIMIT_MIN_M, _plc.RANGE_LIMIT_MAX_M))
CONT_REGAIN_S = float(os.environ.get('TRIM_TRANSIT_CONT_REGAIN_S') or '4.0')
CONT_REGAIN_VX = BACK_SPEED


def cont_decision(kind, ok, cause, y_left, secs_left, cont_n):
    """Continuation rule (TRIM_TRANSIT_CONTINUE), pure so it can be tested without a simulation.
    Returns 'regain_fail' (range_regain did not reach the target: drop the rest of the plan), 'continue' (insert stand, regain,
    the rest of the leg), 'exhausted' (no continuation left: the leg fails), or None (leave the result as it is)."""
    if kind == 'range_regain':
        return None if ok else 'regain_fail'
    if kind != 'lat_hold' or not ok or cause != 'hard' or not y_left or secs_left <= .5:
        return None
    return 'continue' if cont_n < CONT_MAX else 'exhausted'
LAT_FLOOR_V = float(os.environ.get('TRIM_DEST_LAT_FLOOR', '0') or 0)   # experiment (default off, 0 = off): retry lateral speed floor above LAT_CLIP (m/s); SONIC realises about 0.02 at a 0.08-0.12 lateral command and 0.16 at 0.25
BRAKE_HOLD_X_M, BRAKE_HOLD_VX = .05, .15     # dev/nav3 NAV3_BRAKE_HOLD: x deadband (m) and hold speed (m/s, the gait stalls below ~0.15)
BRAKE_HOLD_Y_M, BRAKE_HOLD_YAW_RAD = .02, .04
# TRIM_DEST_BRAKE_LAT_FLOOR (experiment, default 0 = off): during the brake hold, a lateral command outside the dock
# window is raised to this speed (m/s) in its own direction. Evidence: the stalled approaches command 0.04-0.13 m/s
# lateral with the visual error flat (the gait does not realise commands below about 0.15 m/s).
BRAKE_LAT_FLOOR = float(os.environ.get('TRIM_DEST_BRAKE_LAT_FLOOR', '0') or 0)
# TRIM_DEST_LAT_PULSE (default 0 = off): in the transfer brake hold, a lateral residual outside the window gets a timed
# burst at +-LAT_PULSE_VY, then zero command for LAT_PULSE_SETTLE_S, then a re-measure. Duration: inverse of the measured
# plant table for that sign (NOTES, burst refit section), capped at LAT_PULSE_CAP_S. At most LAT_PULSE_N bursts per hold.
LAT_PULSE_ON = os.environ.get('TRIM_DEST_LAT_PULSE', '0') == '1'
# WAIT: bursts and settles must end inside this many seconds after the brake (1 s start + 3 x (2.5 s burst + 1.5 s settle) = 13 s)
LAT_PULSE_VY, LAT_PULSE_N, LAT_PULSE_SETTLE_S, LAT_PULSE_CAP_S, LAT_PULSE_WAIT_S = .30, 3, 1.5, 2.5, 13.0
# TRIM_DEST_RAMP_IN_HOLD (default off): the left-arm ramp (carry's hook, dest.ramp_hook) starts on the first quiet tick of the
# transfer brake hold, and dock-ready waits until the ramp is complete and the window holds. Retry and the lateral pulse
# correct the post-ramp offset under their own caps.
RAMP_IN_HOLD = os.environ.get('TRIM_DEST_RAMP_IN_HOLD', '0') == '1'
RAMP_DUR_S = 1.5      # the left-arm ramp duration (transfer_place.LEFT_HOLD_S); the settle timeout counts from its end
RAMP_TICK_S = .002    # overrun margin past ramp_t_end (the done() test is on the global clock; float rounding on the end tick)
# TRIM_DEST_RANGE_BACK (default off): the retry servo backs up when the range overshoots the window (ex < -range_tol).
# Measured (NOTES, backward characterisation): a -0.30 m/s burst moves the base backward by the table below after a 1.5 s
# settle (standing, unloaded, seeds 9301 and 9319). -0.05 and -0.10 m/s are not realised; -0.15 is realised about a third and
# only after about 1 s. So only -0.30 has a table. Durations are the inverse of the table, capped at RANGE_BACK_CAP_S.
RANGE_BACK_ON = os.environ.get('TRIM_DEST_RANGE_BACK', '0') == '1'
RANGE_BACK_VX, RANGE_BACK_SETTLE_S, RANGE_BACK_CAP_S, RANGE_BACK_MAX, RANGE_BACK_EXTRA_S = .30, 1.5, 1.0, 2, 3.0
RANGE_BACK_TABLE = ((0., .2, .3, .4, .5, 1.0), (0., .009, .012, .036, .068, .277))   # (burst s, backward displacement m)
LAT_PULSE_FREE_S = 1.05      # after a burst's settle, the quiet check waits this long before a settle-timeout retry
LAT_PULSE_START_S = 1.0       # no burst within this time of the brake (the table is measured from standing)
# Measured displacement along the command (m) after burst end + 1.5 s, by burst length (s); mean of seeds 9301/9319, loads 0/1.32 N.
LAT_PULSE_TABLE = {
    +1: ((0., 1.0, 1.2, 1.5, 2.0, 2.5), (0., .0015, .005, .171, .345, .580)),   # +0.30 at 1.3 s (0.0035) is below the 1.2 s mean; dropped to keep the table monotone
    -1: ((0., 1.0, 1.2, 1.3, 1.5, 2.0, 2.5), (0., .0015, .023, .095, .184, .350, .529)),
}
REACQ_LOST_S = .15                           # dev/nav3: no accepted destination fit for this long = lost (re-sweep, opt-in)
EARLY_STOP_M = .30                           # walk_to_y stops this far short of the odometry target
TURN_ACCEPT_RAD = .12                        # mission-level: a turn that times out in settle is accepted within this residual
MISSION_SETTLE_TIMEOUT_S = 6.0               # round 13: settle limit for mission walks and step backs (turns keep 3.0)
# Opt-in head-camera sensor-error model. --sensor-error = --sensor-error-noise (range noise + dropout) + --sensor-error-extrinsic
# (head-camera extrinsic error); --sensor-latency is separate. Off by default: the legacy stream is unchanged.
# Depth noise: sigma_z = sqrt(FLOOR^2 + (z^2 * DISP / (f * BASELINE))^2), the stereo model eps_z = z^2 * eps_d / (f * B)
# (Keselman et al., "Intel RealSense Stereoscopic Depth Cameras", arXiv:1705.05548, Eq. 2; disparity RMS 0.08 px static
# and 70 mm baseline from its R200 unit, Sec. 4.2). f is the simulated head camera's focal length in pixels.
# The 0.6 mm floor is the constant carried over from the earlier docked study. Dropout 5% is that study's value.
SENSOR_FLOOR_M = .0006
SENSOR_DISP_PX = .08
SENSOR_BASELINE_M = .07
SENSOR_DROPOUT = .05
# Head-camera extrinsic error, drawn once per episode from the seed (uniform per-axis bounds). ASSUMED magnitudes,
# not measured on any hardware; these are the residual sizes a hand-eye calibration might leave.
EXTRINSIC_ROT_DEG = .5
EXTRINSIC_TRANS_M = .003
MISSION_WALK_SPEED = .28                   # 0.20 stalled after the visual step back; 0.28 walked 2/2 (speed_test)                 # leg success tolerances (as approach_test)


def _body_points(d, depth, last_range, pooled=None):
    """Front-plane candidate points (pelvis frame) and their observed depths: the projection and gate of unloaded_dock.rack_front."""
    K = intrinsics(depth.shape)
    if pooled is None:
        camera = d.cam('g1_head_rgb')
        v, u = np.nonzero((depth > .15) & (depth < 3.))
        z = depth[v, u]
        P = np.column_stack(((u - K[0, 2]) * z / K[0, 0], (K[1, 2] - v) * z / K[1, 1], -z))
        P = P @ camera.xmat.reshape(3, 3).T + camera.xpos
    else:
        P, z = pooled      # --point-pool: the same points rack_front fitted, in the reference view's frame
    ok = (P[:, 2] > -.50) & (P[:, 2] < .47) & (P[:, 1] < .28) & (P[:, 1] > -.79)
    ok &= (abs(P[:, 0] - last_range) < .23) & (P[:, 0] > .18)
    return P[ok, :2], z[ok]


def gap_edge(e, hi=GAP_HI, min_group_m=0., trace=None):
    """Lateral face (pelvis frame, left positive) of the occupied group beside the empty band nearest the robot.

    Returns (edge or None, info). None when no band of at least GAP_MIN_M separates two occupied groups
    where the lower group spans at least GAP_MIN_GROUP_M. hi is the upper lateral bound of the window
    (round 11: 0.0 at the aisle, where the source rack front is always on the robot's right).
    """
    sel = e[(e > GAP_LO) & (e < hi)]
    if sel.size < 40:
        return None, dict(reason='too few front points', n=int(sel.size))
    edges = np.arange(GAP_LO, hi + GAP_BIN_M / 2, GAP_BIN_M)
    h, _ = np.histogram(sel, bins=edges)
    occ = h >= 5
    if trace is not None:   # diagnostic recorder only (NAV_STARTCHECK_LOG)
        trace.update(hist=h.tolist(), hist_lo_m=float(GAP_LO), n_sel=int(sel.size))
    groups = []
    i, n = 0, len(occ)
    while i < n:
        if occ[i]:
            j = i
            while j + 1 < n and occ[j + 1]:
                j += 1
            if (j - i + 1) * GAP_BIN_M >= min_group_m:      # round 11 aisle: ignore specks at the occupancy threshold
                groups.append((i, j))
            i = j + 1
        else:
            i += 1
    if trace is not None:
        trace['occ_bins'] = [[int(i), int(j)] for i, j in groups]
    cands = []
    for k in range(len(groups) - 1):
        lo_g, hi_g = groups[k], groups[k + 1]
        width = (hi_g[0] - lo_g[1] - 1) * GAP_BIN_M
        lower = (lo_g[1] - lo_g[0] + 1) * GAP_BIN_M
        if width >= GAP_MIN_M and lower >= GAP_MIN_GROUP_M:
            centre = edges[lo_g[1] + 1] + width / 2
            cands.append((abs(centre), k, width, lower))
    if not cands:
        # Single-group fallback: the other rack is outside the window, so the outer face of the top group must
        # have an empty band of EDGE_BAND_M before the window edge. Used only when no gap pair exists.
        if len(groups) == 1:
            a, b = groups[0]
            top = edges[b + 1]
            band = min(hi, POINTS_LAT_MAX) - top
            lower = (b - a + 1) * GAP_BIN_M
            if band >= EDGE_BAND_M and lower >= GAP_MIN_GROUP_M and top <= hi - EDGE_BAND_M:
                edge = float(np.max(sel[sel < top]))
                return edge, dict(single_edge=True, band_m=round(float(band), 3), lower_group_m=round(float(lower), 3),
                                  n=int(sel.size))
        return None, dict(reason='no gap', groups_m=[[round(float(edges[a]), 3), round(float(edges[b + 1]), 3)]
                                                    for a, b in groups])
    _, k, width, lower = min(cands)
    top = edges[groups[k][1] + 1]
    edge = float(np.max(sel[sel < top]))
    return edge, dict(gap_m=round(float(width), 3), lower_group_m=round(float(lower), 3), n=int(sel.size))


def rack_front_gap(m, d, depth, last_range, heading_bias, hi=GAP_HI, min_group_m=0., noise_spec=None, trace=None, pooled=None, search_rad=.105, search_n=29):
    """Distance and heading from unloaded_dock.rack_front, with the lateral edge taken at the gap.

    Both racks share the x=0 front plane, so rack_front's 99.9th-percentile edge can pick up the other
    rack when it falls inside the window. rack_front itself is not modified. Returns
    (distance, heading, edge, n, info) or None.
    """
    rf = None if trace is None else {}
    hit = rack_front(m, d, depth, last_range, heading_bias, noise_spec=noise_spec, trace=rf, pooled=pooled, search_rad=search_rad, search_n=search_n)
    if trace is not None:
        trace['rf'] = rf
    if hit is None:
        return None
    b, a = float(hit[0]), float(hit[1])
    Q, zQ = _body_points(d, depth, last_range, pooled=pooled)
    f_px = intrinsics(depth.shape)[0, 0]
    mask = np.abs(Q[:, 0] * np.cos(a) - Q[:, 1] * np.sin(a) - b) < plane_band(zQ, f_px, noise_spec, .0025)
    e = Q[mask, 0] * np.sin(a) + Q[mask, 1] * np.cos(a)
    gt = None if trace is None else {}
    edge, info = gap_edge(e, hi, min_group_m, trace=gt)
    if trace is not None:
        gt['info'] = info
        trace['gap'] = gt
    if edge is None:
        return None
    return b, a, edge, int(e.size), info


def dest_dock_qualifies(root, slot):
    """True when the dock lies beyond the +y end post of the destination rack (the post the gap edge uses)."""
    m = _model(Path(root))
    post = m.geom(DEST_POST)
    return bool(observe_qpos(Path(root), slot)[1] > post.pos[1] + post.size[1])


def dock_corridor_ok(q, goal, lat):
    """Stance check at the transition. Flag off: |x| and |y| within 0.075 m of the goal, yaw within 0.16 rad.
    Flag on (TRIM_ONE_CLOSEOUT): the range (-x of the pelvis) must lie in the close-out window at the measured lateral
    (closeout.window_band, the same source as the close-out), lateral within 0.075 m, yaw as before."""
    err = np.asarray(q[:2], float) - np.asarray(goal[:2], float)
    yaw = sonic.rotation(q[3:7])
    if not ONE_CLOSEOUT:
        return not (abs(err[0]) > .075 or abs(err[1]) > .075 or abs(np.arctan2(yaw[1, 0], yaw[0, 0])) > .16)
    yaw_ok = abs(np.arctan2(yaw[1, 0], yaw[0, 0])) <= .16
    lo, hi = _closeout.window_band(lat)
    rng = -float(q[0])
    return lo - 1e-9 <= rng <= hi + 1e-9 and abs(err[1]) <= .075 and yaw_ok


def _trace_corridor(app, src):
    """dev/nav3 (env NAV3_TRACE): per-frame corridor controller record. Diagnostic only; reads state, sets none."""
    if not os.environ.get('NAV3_TRACE'):
        return
    q = app._estimated_pose()
    nav3_trace(dict(src=src, t=round(float(app.t), 3), err_xy=q[:2] - app.goal[:2], yaw_err=float(np.arctan2(
        sonic.rotation(q[3:7])[1, 0], sonic.rotation(q[3:7])[0, 0])), range=float(app.range), y=float(app.y),
        bias=float(app.bias), last_seen=float(app.last_seen), halt=app.halt, stage=app.stage, reason=app.reason,
        twist=app.last_twist))


def _brake_hold_twist(app, yaw):
    """dev/nav3 (env NAV3_BRAKE_HOLD=1): corridor-referenced hold during brake and settle. Uses the estimate the corridor
    check uses (visual range, lateral y, yaw). Zero inside a deadband, so a settled robot is not disturbed."""
    if (os.environ.get('NAV3_BRAKE_HOLD') != '1' and not getattr(app, 'brake_hold', False)) \
            or app.nom is not None or app.stage != 'SONIC brake and settle':
        return np.zeros(3)
    if app.t - app.last_seen > .1:               # stale visual estimate: do not act on it
        return np.zeros(3)
    vx = 0.
    ex = float(app.range + app.goal[0])          # > 0: pelvis short of the goal (too far from the rack)
    if ex > BRAKE_HOLD_X_M:                      # forward only: a backward hold at 0.15 m/s steps in place and stalls the stop
        vx = BRAKE_HOLD_VX
    ey = float(app.goal[1] - app.y)
    gain, clip = getattr(app, 'LAT_GAIN', 1.35), getattr(app, 'LAT_CLIP', .135)
    vy = float(np.clip(gain * ey, -clip, clip)) if abs(ey) > BRAKE_HOLD_Y_M else 0.
    win_lat = max(app.window[0] if getattr(app, 'window', None) else 0., BRAKE_HOLD_Y_M)   # never inside the deadband
    if BRAKE_LAT_FLOOR > 0. and getattr(app, 'brake_hold', False) and abs(ey) > win_lat and abs(vy) < BRAKE_LAT_FLOOR:
        vy = float(np.sign(ey) * BRAKE_LAT_FLOOR)      # experiment: outside the window only, in the error's direction
    if LAT_PULSE_ON:
        lp = _lat_pulse_command(app, ex, ey, yaw)
        if lp is not None:
            vx, vy = lp                          # the pulse owns forward and lateral; the yaw term below still runs
    wz = float(np.clip(-1.2 * yaw, -.32, .32)) if abs(yaw) > BRAKE_HOLD_YAW_RAD else 0.
    return np.array([vx * np.cos(yaw) + vy * np.sin(yaw), vy * np.cos(yaw) - vx * np.sin(yaw), wz])


def lat_pulse_duration(e, sign=None):
    """Burst length (s) that moves the base by |e| (m) along sign(e) (default), from LAT_PULSE_TABLE; capped at LAT_PULSE_CAP_S."""
    s = (1 if e >= 0 else -1) if sign is None else sign
    ts, ds = LAT_PULSE_TABLE[s]
    ds_m = np.maximum.accumulate(np.asarray(ds, float))
    return float(min(LAT_PULSE_CAP_S, np.interp(abs(e), ds_m, ts)))


def _lat_pulse_start_d(app, ex, ey, yaw):
    """Burst length (s) if a burst may start on this tick, else None. The same gate decides the start and the pending flag."""
    win = getattr(app, 'window', None)
    if win is None or app.lp_n >= LAT_PULSE_N or app.halt is None:
        return None
    t = float(app.t)
    if t < app.halt + LAT_PULSE_START_S or t < getattr(app, 'lp_block', 0.):
        return None
    if _ramp_running(app):
        return None                              # no lateral burst while the left-arm ramp is moving the pelvis
    if abs(ey) <= max(win[0], BRAKE_HOLD_Y_M) or abs(yaw) > win[1] or abs(ex) > app.range_tol:
        return None
    d = lat_pulse_duration(ey)
    if t + d + LAT_PULSE_SETTLE_S > _lat_pulse_base(app) + LAT_PULSE_WAIT_S:     # the burst and its settle must end inside the wait
        return None
    return d


def _lat_pulse_command(app, ex, ey, yaw):
    """TRIM_DEST_LAT_PULSE: (vx, vy) while a lateral burst or its settle owns the command, else None (the brake hold runs).
    A running burst is aborted if the range leaves range_tol; the forward servo then takes over and new bursts wait one settle."""
    if not getattr(app, 'brake_hold', False) or getattr(app, 'lp_log', None) is None:
        return None
    t = float(app.t)
    if app.lp_end is not None:
        if abs(ex) > app.range_tol:
            app.lp_end, app.lp_quiet = None, None
            app.lp_block = t + LAT_PULSE_SETTLE_S
            app.lp_log.append(dict(t=round(t, 3), event='abort range', ex=round(float(ex), 4)))
            return None
        if t < app.lp_end:
            return 0., float(app.lp_sign * LAT_PULSE_VY)
        if t < app.lp_quiet:
            return 0., 0.
        app.lp_end, app.lp_quiet = None, None    # settled: the caller re-measures the window on this tick
    d = _lat_pulse_start_d(app, ex, ey, yaw)
    if d is None:
        return None
    app.lp_sign = 1. if ey > 0 else -1.
    app.lp_n += 1
    app.lp_end = t + d
    app.lp_quiet = app.lp_end + LAT_PULSE_SETTLE_S
    app.lp_free = app.lp_quiet + LAT_PULSE_FREE_S     # no settle-timeout retry before this (the table is displacement, not rates)
    app.lp_log.append(dict(t=round(t, 3), event='burst', n=app.lp_n, e=round(float(ey), 4), d=round(d, 3), sign=app.lp_sign))
    return 0., float(app.lp_sign * LAT_PULSE_VY)


def _lat_pulse_pending(app, ex, ey, yaw):
    """True while the pulse law owns the settle: a burst or its settle is running, a block after an abort is running, or
    a burst can start on this tick. Retry and transition decisions wait. Bounded by LAT_PULSE_WAIT_S after the brake."""
    if getattr(app, 'lp_log', None) is None or app.halt is None or app.t - _lat_pulse_base(app) >= LAT_PULSE_WAIT_S:
        return False
    if app.lp_end is not None and app.t < app.lp_quiet:
        return True
    if app.t < getattr(app, 'lp_block', 0.) or app.t < getattr(app, 'lp_free', -np.inf):
        return True
    return _lat_pulse_start_d(app, ex, ey, yaw) is not None


class S13Approach(Approach):
    """Leg 1 with the closed-loop re-approach (round 13): up to two re-walks before the observation transition."""
    max_retries = 2
    retry_brake_lead = .03        # brake 3 cm before the goal: the retry walk coasts about 5 cm at 0.15 m/s
    retry_min_speed = .15

    def _walk(self, obs):
        super()._walk(obs)
        _trace_corridor(self, 's13_walk')

    def _settle_twist(self, yaw):
        return _brake_hold_twist(self, yaw)


def range_back_duration(overshoot_m):
    """Backward burst length (s) for an overshoot (m) from RANGE_BACK_TABLE (-0.30 m/s), capped at RANGE_BACK_CAP_S."""
    ts, ds = RANGE_BACK_TABLE
    return float(min(RANGE_BACK_CAP_S, np.interp(abs(float(overshoot_m)), ds, ts)))


def _range_back(app, ex):
    """TRIM_DEST_RANGE_BACK: -RANGE_BACK_VX while a backward burst or its settle owns the forward command; None otherwise.
    A burst starts when ex < -retry_ex_m (the done bound), at most RANGE_BACK_MAX per retry attempt. The settle is 1.5 s of zero forward."""
    if getattr(app, 'rb_k', None) != app.retries:          # new attempt: reset the budget
        app.rb_k, app.rb_end, app.rb_quiet, app.rb_n = app.retries, None, None, 0
    t = float(app.t)
    if app.rb_end is not None:
        if t < app.rb_end:
            return -RANGE_BACK_VX
        if t < app.rb_quiet:
            return 0.
        app.rb_end, app.rb_quiet = None, None
    if float(ex) < -app.retry_ex_m and app.rb_n < RANGE_BACK_MAX:     # the same bound as done, so no dead band
        d = range_back_duration(-float(ex))
        app.rb_n += 1
        app.rb_end = t + d
        app.rb_quiet = app.rb_end + RANGE_BACK_SETTLE_S
        app.retry_log.append(dict(t=round(t, 3), event='range back', ex=round(float(ex), 4), d=round(d, 3), n=app.rb_n))
        return -RANGE_BACK_VX
    return None


def _lat_pulse_base(app):
    """Start of the pulse wait: the later of the brake and the end of the left-arm ramp (the budget runs after the ramp)."""
    return max(float(app.halt), float(getattr(app, 'ramp_t_end', float('-inf'))))


def _ramp_running(app):
    """TRIM_DEST_RAMP_IN_HOLD: the ramp has started, is not complete, and is inside its window (navigation clock).
    Past ramp_t_end this is False whatever the hook reports, so an overrun falls through to the window and timeout decisions."""
    h = getattr(app, 'ramp_hook', None)
    return bool(RAMP_IN_HOLD and getattr(app, 'brake_hold', False) and h is not None and app.ramp_started
                and float(app.t) < app.ramp_t_end and not h.done(float(app.t)))


def _ramp_pending(app):
    """TRIM_DEST_RAMP_IN_HOLD: True while the ramp runs (the settle decisions wait)."""
    return _ramp_running(app)


def _settle_timeout_due(app):
    """Settle-timeout branch: 2.5 s after the brake, or after the end of the ramp when the ramp ran (its pelvis shift is not a settle)."""
    return app.t - max(app.halt, app.ramp_t_end) > (ONE_SETTLE_S if ONE_NEW else 2.5)


def co_flush(app):
    """TRIM_ONE_CLOSEOUT: append the travel of the active command up to now, (t_start, now] as (now, dt, vx, vy, psi),
    so compensate() sees every interval up to the current time. The active command continues from now."""
    t = float(app.t)
    cur = getattr(app, '_co_cur', None)
    if cur is not None and t > cur[0]:
        app._co_hist.append((t, t - cur[0], cur[1], cur[2], cur[3]))
        app._co_cur = (t,) + tuple(cur[1:])
    app._co_hist = _closeout.prune(app._co_hist, t)


def co_record_command(app, sent):
    """TRIM_ONE_CLOSEOUT: the command sent now acts from now on. The travel of the previous command is flushed first."""
    co_flush(app)
    app._co_cur = (float(app.t), float(sent[0]), float(sent[1]), float(getattr(app, '_co_yaw', 0.)))


def co_apply_fit(app, distance, y_world, frame_s):
    """TRIM_ONE_CLOSEOUT: a fit taken at frame_s is brought to the current time by the travel since then. y_world is
    the navigation's own lateral (edge_y - edge), the same frame as goal[1]. One conversion point (item 3)."""
    r, y = _closeout.compensate(app._co_hist, float(frame_s), float(app.t), float(distance), float(y_world))
    app.range, app.y = r, y


def co_fit_accept(app, obs, distance, y_world, bias=0., edge=None):
    """TRIM_ONE_CLOSEOUT: an accepted fit goes to the close-out. Range and lateral are age compensated (co_apply_fit),
    the residual gate (dead-reckoned, closeout.ResidualGate) decides whether the fit counts, and the encoder waist
    (joints 12-14 of the 43-joint order: waist yaw, roll, pitch) goes with it for the waist guard."""
    if getattr(app, '_co_res', None) is None:
        app._co_res = _closeout.ResidualGate(goal_lat=float(app.goal[1]))
    co_flush(app)                         # the travel up to now is in the history before the fit is brought to now
    r, y = _closeout.compensate(app._co_hist, float(obs.frame_s), float(app.t), float(distance), float(y_world))
    walking = float(getattr(app, '_co_speed', 0.)) > _closeout.WALK_MIN_MPS
    ok_strict = app._co_res.push(float(app.t), r, y, walking, app._co_hist, yaw=float(getattr(app, '_co_yaw', 0.)))
    ok = ok_strict
    why = 'ok' if ok_strict else 'strict_lock'        # refusal reason for the dest log (audit fields, 2026-12-23)
    prev_acc = getattr(app, '_co_last_acc', None)     # the accepted value before this fit (age for the dest log)
    if getattr(app, '_co_rest_cons', None) is None:
        app._co_rest_cons = _closeout.RestConsistency()
    # gyro rule (review follow-up 2026-12-22): the reference is the median of the accepted fit biases of the approach
    # before the last leg (bias is already fit minus gyro attitude). A walk start closes the segment into the reference.
    seg = getattr(app, '_co_bias_seg', None)
    if seg is None:
        seg = app._co_bias_seg = []
    if walking and not getattr(app, '_co_was_walking', False):
        app._co_bias_ref = float(np.median(seg)) if seg else None
        app._co_bias_seg = []
    app._co_was_walking = walking
    gyro_ref = getattr(app, '_co_bias_ref', None)     # the reference fixed at the last walk start (used while walking too)
    refusal = _closeout.rest_refusal(float(bias), gyro_ref) if gyro_ref is not None else _closeout.rest_refusal(float(bias))
    if edge is not None:
        app._co_rest_cons.push(float(distance), float(edge), float(bias), gyro_ref)
    if ok and not walking and refusal is None:
        seg.append(float(bias))           # a refused fit does not enter the reference
    last_bias = getattr(app, '_co_last_bias', None)
    jump = walking and last_bias is not None and abs(float(bias) - last_bias) > _closeout.WALK_JUMP_YAW_RAD \
        and not app._co_rest_cons.ok()
    if not np.isfinite(float(bias)):
        ok = False                        # non-finite heading never enters the gyro reference (review 2026-12-22)
        why = 'nonfinite'
    if walking:
        # walking (decided 2026-12-22, reviewed): the fit passed the previous acceptance (the caller), and it must be finite,
        # not jump in heading, and be plausible against the last accepted fit (range, lateral, gyro reference). With no
        # accepted fit in the last WALK_REF_EXPIRE_S, or no accepted fit yet, the strict 3-fit lock decides (ok_strict).
        last_acc = getattr(app, '_co_last_acc', None)
        fresh = last_acc is not None and float(app.t) - last_acc[0] <= _closeout.WALK_REF_EXPIRE_S
        if not np.isfinite([r, y, bias]).all():
            ok = False
            why = 'nonfinite'
        elif not fresh:
            ok = bool(ok_strict) and not jump and refusal is None     # the strict lock and the heading rules (limit, gyro)
            why = 'ok' if ok else ('jump' if jump else ('rest_heading' if refusal is not None else 'strict_lock'))
        else:
            strict_ref = getattr(app, '_co_strict_ref', None)
            drift_ok = strict_ref is None or _closeout.walk_drift_ok(strict_ref, float(app.t), r, float(getattr(app, '_co_speed', 0.)))
            ok = (not jump) and drift_ok and _closeout.walk_plausible(
                last_acc, float(app.t), r, y, float(getattr(app, '_co_speed', 0.)), bias=float(bias), gyro_ref=gyro_ref)
            if ok:
                why = 'ok'
            elif jump:
                why = 'jump'
            elif not drift_ok:
                why = 'drift'
            else:
                if abs(r - (last_acc[1] - float(getattr(app, '_co_speed', 0.)) * (float(app.t) - last_acc[0]))) > _closeout.WALK_PLAUS_RANGE_M:
                    why = 'plausible_range'
                elif abs(y - last_acc[2]) > _closeout.WALK_PLAUS_LAT_M:
                    why = 'plausible_lat'
                else:
                    why = 'plausible_gyro'            # the gyro-reference refusal inside walk_plausible
    elif ok and refusal is not None:
        ok = False                        # review: a rest fit refused on heading (limit or gyro) is not a stance fit
        why = 'rest_heading'
    if not walking and not np.isfinite([r, y]).all():
        why = 'nonfinite'                 # non-finite range or lateral at rest (review finding 3)
    if ok:
        app._co_last_acc = (float(app.t), float(r), float(y))
    if ok and ok_strict and walking:
        app._co_strict_ref = (float(app.t), float(r))     # an accepted fit that also locks the strict gate anchors the drift bound
    elif ok_strict and not walking and ok:
        app._co_strict_ref = (float(app.t), float(r))     # at rest, the accepted strict lock
    if ok:                                # a rejected fit does not move the navigation state (range, lateral)
        app.range, app.y = r, y
        app._co_last_bias = float(bias)
    waist = tuple(float(v) for v in np.asarray(obs.joints, float)[12:15])
    app._co_fit = dict(ok=bool(ok), rng=float(r), lat=float(y), frame=obs.frame_s, waist=waist, bias=float(bias),
                       refusal=refusal, gyro_ref=gyro_ref, reason=why, raw=getattr(app, '_co_raw', None),
                       age=None if prev_acc is None else round(float(app.t) - float(prev_acc[0]), 3))
    app._co_fit_now = True


class DestApproach(Approach):
    """Approach to a destination opening: Approach's tick logic, with the lateral reference from the gap edge."""
    def _stance_outside(self, est):
        if _one_closeout_on():
            return not _one_closeout_window_ok(est, self.goal, float(self.y))
        return super()._stance_outside(est)


    def __init__(self, root, slot, weights, range0, y0, left_roll=None, shared=None):
        if not dest_dock_qualifies(root, slot):
            raise ValueError('Destination dock not qualified: ' + slot)
        # Approach's constructor accepts only S13; the S13 geometry it builds is overwritten here.
        super().__init__(root, 'S13', weights, left_roll=left_roll, shared=shared)
        self.slot = slot
        self.goal = observe_qpos(self.root, slot)
        post = self.m.geom(DEST_POST)
        self.edge_y = float(post.pos[1] + post.size[1])
        self.range = float(range0)
        self._fit_seed = float(range0)   # TRIM_ONE_CLOSEOUT: the rack-fit seed, separate from the gated navigation range
        self.bias = 0.
        self.acquired = False
        self.y = float(y0)
        self._co_hist, self._co_last_t, self._co_yaw = [], None, 0.   # TRIM_ONE_CLOSEOUT: command history for age compensation
        self.info.update(slot=slot, dest_edge_y=self.edge_y)
        self.debug = None
        # dev/nav3 (opt-in, env NAV3_DEST_REACQUIRE=1, default off): best-supported sweep and re-acquisition on loss.
        self.reacquire = os.environ.get('NAV3_DEST_REACQUIRE') == '1'
        if ABOVE_ON and SEQ_ON:
            raise ValueError('TRIM_DOCK_ABOVE_THRESHOLD and TRIM_DOCK_SEQ are exclusive')
        self.seq = dock_seq.DockSequencer() if SEQ_ON else None
        self._seq_logged = 0
        if ABOVE_ON:
            # TRIM_DOCK_ABOVE_THRESHOLD: heading pure pursuit on the approach (STEER), forward floor, pulse retry
            self.STEER = True
            self.above, self.above_pulses = None, 0
        self.retry_log = []
        # TRIM_DEST_LAT_PULSE state (per approach): bursts used, burst end, settle end, burst sign, log
        self.lp_n, self.lp_end, self.lp_quiet, self.lp_sign, self.lp_log = 0, None, None, 0., []
        self.lp_block, self.lp_free = 0., -np.inf

    # Corridor fix (round 7): the approach braked 0.065 m early at 0.32 m/s and stopped about 0.08 m past the
    # goal. Creep at walking speed inside CREEP_ZONE_M, then brake 0.06 m before the goal (round 11).
    def _settle_twist(self, yaw):
        return _brake_hold_twist(self, yaw)

    def _ramp_gate(self, joints):
        """TRIM_DEST_RAMP_IN_HOLD: start the ramp once (first quiet tick of the hold). True while it must run; False once the
        hook reports done, or past ramp_t_end (an overrun is logged once and the window decisions run)."""
        if not (RAMP_IN_HOLD and self.brake_hold and self.ramp_hook is not None):
            return False
        if not self.ramp_started:
            self.ramp_hook.start(float(self.t), np.asarray(joints, float))
            self.ramp_started = True
            self.ramp_t_end = float(self.t) + RAMP_DUR_S
            self.retry_log.append(dict(t=round(float(self.t), 3), event='ramp start'))
        if self.ramp_hook.done(float(self.t)):
            return False
        if float(self.t) > self.ramp_t_end + RAMP_TICK_S:
            if not self.ramp_overrun:
                self.ramp_overrun = True
                self.retry_log.append(dict(t=round(float(self.t), 3), event='ramp overrun'))
            return False
        return True

    brake_lead = .06     # round 11: was .03. Stops overshot the goal by +0.013..+0.051 m (round 11f, 5 seeds); a
                         # transient +0.07 m put right_hand_index_1_link on target_row3_shelf (5 ms, seed 5).
    CREEP_ZONE_M = .25
    CREEP_VX = .20
    # Transfer-mode knobs (carry sets these on its instance; the navigation defaults are unchanged).
    brake_hold = False          # NAV3 brake hold during the settle (transfer only)
    ramp_hook = None            # TRIM_DEST_RAMP_IN_HOLD: carry's left-arm ramp hook (start(t, joints), done(t)), transfer only
    ramp_started = False
    ramp_t_end = float('-inf')  # end of the ramp (the settle timeout counts from here, not from the brake)
    ramp_overrun = False
    LAT_GAIN = 1.35             # lateral servo gain and clip (m/s per m)
    LAT_CLIP = .135
    LAT_MIN = 0.0               # retry-only lateral speed floor (m/s); 0 = off (experiment)
    # Turn-walk-turn lateral correction (experiment, TRIM_DEST_TWF=1, retry only): for |ey| > TWF_MIN_M, turn to +-90 deg
    # toward the target, walk forward until the rack-frame lateral travel covers |ey|, then ALWAYS turn back to the rack yaw.
    TWF = False
    TWF_MIN_M = .03
    TWF_V = .20
    TWF_STAGE_S = 3.0
    TWF_DIR = 1.0               # heading sign experiment (TRIM_DEST_TWF_DIR); +1 = turn toward sign(ey)
    TWF_TURN_S = 6.0            # a 90 deg turn at the 0.42 rad/s cap takes about 4 s
    TWF_TOL_RAD = .05
    PULSE = False               # TRIM_DEST_PULSE (experiment, default off): pulse servo in the retry phase, budget = pulses
    PULSE_V = .20               # commanded pulse speed (m/s); realized about 0.155 (step table)
    PULSE_VREAL = .155
    PULSE_YAW = .20             # commanded yaw pulse (rad/s); realized about 0.113 (step table)
    PULSE_YREAL = .113
    PULSE_LEAD_S = .30          # brake lead subtracted from each pulse
    PULSE_WAIT_S = .60          # hold after each pulse for a fresh visual fix
    PULSE_MAX = 10              # budget: pulses + TWF starts
    PULSE_TWF_MAX = 3           # TWF starts per approach
    PULSE_TIMEOUT_S = 40.0      # overall retry-phase clock in pulse mode (replaces the 4 s clock)
    pulse = None
    pulses = 0
    twf_starts = 0
    TWF_BACK_W = .42            # back-turn rate cap (rad/s); TRIM_DEST_TWF_BACK_W, default .42 = unchanged
    # Turn compensation (TRIM_DEST_TWF_COMP, default off). Loaded gait model calibrated on development runs p117-p138:
    # mean pelvis translation (robot frame, metres) of an in-place turn, from turn_translation.py on loaded runs.
    TWF_COMP = False
    # Closed-loop walk (TRIM_DEST_TWF_CL, default off): walk until the leg-odometry displacement (skill.p, set per tick in
    # self.odo) along the walk direction reaches the target. No truth. Without odometry the time-based walk adds CL_DELAY_S.
    TWF_CL = False
    CL_TIMEOUT_S = 4.0
    CL_DELAY_S = 1.0            # step-table start latency of SONIC (measured about 1 s)
    odo = None
    # Pre-dock station (TRIM_DEST_STATION, default off). Turns and TWF are allowed only at the station, 1.0 m (visual range)
    # from the rack front, where the left hand (0.26 m dynamic reach, measured) plus 0.10 m clears the rack footprint. The
    # rack front is the visual range zero (rack footprint depth scene.json racks[].size[0] = 0.83 m, front face at pelvis x=0).
    # Only the policy's own range estimate is read; no scene geometry.
    STATION = False
    STATION_RANGE = 1.0
    STATION_CLEAR = .36
    BACKOUT_S = 6.0
    backout_wanted = False
    backout_t0 = None
    # Reach of the left hand from the pelvis, measured dynamically in simulation truth (evaluation only, not policy input):
    # max forward 0.077 m, max lateral 0.257 m, max horizontal radius 0.258 m over p150 and p164 (45.6-90 s).
    HAND_LAT_DYN = .257
    TWF_COMP_RIGHT_FWD = .169   # right back-turn (yaw -1.5, the h=+90 deg case): forward component
    TWF_COMP_LEFT_FWD = -.151   # left back-turn (yaw +1.5, the h=-90 deg case): forward component
    PP = False                  # TRIM_DEST_PP (experiment, default off): pure-pursuit re-approach in the retry phase (implies PULSE budget)
    PP_BACK_M = .35             # back off this far first (no in-place turn)
    PP_V = .20
    PP_LOOK_M = .40             # look-ahead distance on the goal line
    PP_KP = 1.2
    PP_WMAX = .32
    PP_STOP_EX = .06            # brake point: range error at which the forward walk stops (coast about 0.05 m)
    pp = None
    FWD_MIN = 0.0               # test knob (TRIM_DEST_FWD_MIN, default 0 = off): floor the retry forward speed when ex > 3 cm
    TWF_FORCE_LAT = 0.0         # test knob (TRIM_DEST_TWF_FORCE_LAT, default 0 = off): force one TWF correction at the dock settle
    twf_forced = False
    twf = None
    twf_retry = None
    window = None               # (lateral_m, yaw_rad) gate before the corridor check, or None (navigation default)
    range_tol = 0.05            # range bound of the window gate (m); TRIM_DOCK_ACCEPT_TIGHT sets 0.02
    band = None                 # TRIM_DEST_WINDOW_BAND: (ex_lo, ex_hi) in the aim coordinate, set by carry; None = fixed range_tol
    retry_ex_m = .03            # retry servo: forward and done bound on the range error (m); tight acceptance sets 0.015
    retry_yaw_rad = .04         # retry servo: yaw correction threshold (rad); tight acceptance sets 0.02
    STEER = False               # TRIM_DOCK_STEER: heading pure pursuit on the approach walk (experiment, default off)
    steer_target = None         # logging: target heading of the steering law (rad), None when not steering
    MAX_RETRIES = 0
    RETRY_TIMEOUT_S = 4.0
    retry_stage = False
    retries = 0
    _rest_ok_t = None          # TRIM_ONE_NEW (a): set by _rest_done; None = not at rest
    dock_rest = False          # TRIM_ONE_NEW (a): at rest when the approach transferred (recorded on both paths)
    walkback = None            # TRIM_ONE_NEW (3): dict(t0=...) while walking back out of the window
    rest_gate = None          # TRIM_ONE_NEW (2): time the walk back ended; forward waits for the quiet gate (_back_rest_ok)
    _quiet_t0 = None          # TRIM_ONE_NEW (2): start of the current unbroken quiet run inside the gate
    _one_ey_hist = None        # TRIM_ONE_NEW (1): lateral estimate history for the gait average
    aim = 0.                   # TRIM_ONE_NEW (1): lateral aim offset (m), set by carry or the harness
    ref_shift = 0.             # TRIM_ONE_NEW (1b): held-reference shift applied at the brake (rad)
    ref_shifts = 0             # TRIM_ONE_NEW (1b): shifts taken in this attempt
    brake_hold_set = False     # TRIM_ONE_NEW (1b): the held reference was set at the brake (approach.py keeps it at ready)
    _aim_t0 = None             # TRIM_ONE_NEW (1): time of the first forward command of this walk

    def _cmd(self, twist):
        """The one command call of the destination approach. TRIM_ONE_NEW (b) sanitizes the request first. Returns the
        command that was sent (the caller logs it; the raw request stays in the caller under its own name)."""
        sent = one_sanitize(twist) if ONE_NEW else twist
        self.network.command(sent)
        if ONE_CLOSEOUT:
            co_record_command(self, sent)
        return sent

    def _one_lim_check(self, t):
        """TRIM_ONE_NEW walk clock (c): fixed on the first walk tick and again after each retry, from the remaining distance
        (one_walk_limit). The first clock is never shorter than the old 5.6 s; a retry's clock has no floor. The whole
        approach is capped at ONE_APPROACH_MAX_S from its first walk tick."""
        if getattr(self, '_one_t0', None) is None:
            self._one_t0 = float(t)
        if float(t) - self._one_t0 > ONE_APPROACH_MAX_S:
            self.reason = 'Approach over %.0f s in total' % ONE_APPROACH_MAX_S
            return True
        if getattr(self, '_one_lim', None) is None or getattr(self, '_one_lim_retries', None) != self.retries:
            lim = one_walk_limit(t, self.range + self.goal[0])
            self._one_lim = max(5.6, lim) if self.retries == 0 else lim
            self._one_lim_retries = self.retries
            self.retry_log.append(dict(t=round(float(t), 3), event='walk limit', limit=round(self._one_lim, 3), retry=self.retries))
        return float(t) >= self._one_lim

    def _rest_done(self, obs, yaw):
        """TRIM_ONE_NEW: True once the destination has been at rest (rule above). Sets reason at the REST_LIMIT_S limit."""
        from collections import deque
        t = float(self.t)

        def _fresh():
            self._rest_hist, self._rest_t0, self._rest_quiet_t, self._rest_ok_t = deque(), t, None, None
            self.retry_log.append(dict(t=round(t, 3), event='rest timer start'))
        # a new settle (new brake, i.e. new self.halt) or a gap in the calls (another phase owned the ticks) restarts the rule
        if getattr(self, '_rest_hist', None) is None or getattr(self, '_rest_halt', None) != self.halt \
                or t - getattr(self, '_rest_last_t', -1.) > .025:
            _fresh()
        self._rest_halt, self._rest_last_t = self.halt, t
        if self._rest_ok_t is not None:
            return True
        self._rest_hist.append((t, float(yaw)))
        while self._rest_hist and t - self._rest_hist[0][0] > REST_HEADING_WIN_S:
            self._rest_hist.popleft()
        quiet = np.max(np.abs(obs.rates[:12])) < REST_RATE and np.linalg.norm(obs.gyro) < REST_GYRO
        if not quiet:
            self._rest_quiet_t = None
        elif self._rest_quiet_t is None:
            self._rest_quiet_t = t
        hist = [h for _, h in self._rest_hist]
        covered = self._rest_hist and t - self._rest_hist[0][0] >= REST_HEADING_WIN_S - 0.05
        heading_ok = bool(covered) and (np.degrees(max(hist) - min(hist)) < REST_HEADING_DEG)
        if quiet and self._rest_quiet_t is not None and t - self._rest_quiet_t >= REST_HOLD_S and heading_ok:
            self._rest_ok_t = t
            self.retry_log.append(dict(t=round(t, 3), event='rest reached', after_s=round(t - self._rest_t0, 3)))
            return True
        return False                       # no reason here: the settle timeout (2.5 s after the brake) decides, TRIM_ONE_NEW (a)

    def _co_tick(self, obs, yaw):
        """TRIM_ONE_CLOSEOUT: one tick of the close-out policy (closeout.decide). Returns the body twist.
        Policy-side inputs only: the accepted fit (age compensated, residual gated, with the encoder waist), the
        quiet test from rates and gyro, and the last commanded walk speed. A hold sets reason and stops the base."""
        zero = np.zeros(3)
        t_now = float(self.t)
        dt = t_now - float(getattr(self, '_fit_seed_t', t_now))
        self._fit_seed_t = t_now
        seed0 = float(getattr(self, '_fit_seed', self.range))
        self._fit_seed = max(seed0 - float(getattr(self, '_co_speed', 0.)) * dt, 0.05)   # dead reckoning of the seed
        if getattr(self, '_co_st', None) is None:
            self._co_st = _closeout.CloseoutState(goal_range=-float(self.goal[0]), goal_lat=float(self.goal[1]),
                                                  runout_first=_closeout.RUNOUT_LOGGED_COMP_M)
        st = self._co_st
        sl = self.__dict__.setdefault('_co_settle', {})      # settle log (review 2026-12-23): first quiet, decision, +2 s
        last_fit = getattr(self, '_co_fit', None)
        if 'decision' in sl and 'after_2s' not in sl and t_now >= sl['decision']['t'] + 2.0:   # not reached when the approach stops calling this tick after 'done'
            sl['after_2s'] = dict(t=round(t_now, 3), rng=round(float(last_fit['rng']), 4) if last_fit and last_fit.get('ok') else None,
                                  lat=round(float(last_fit['lat']), 4) if last_fit and last_fit.get('ok') else None)
            if isinstance(getattr(self, 'info', None), dict):
                self.info['settle'] = dict(sl)
        if self.reason or st.stage in ('done', 'hold'):      # reason starts as '' in Approach: test truthiness
            return zero
        fit = getattr(self, '_co_fit', None) if getattr(self, '_co_fit_now', False) else None
        self._co_fit_now = False
        ok = bool(fit is not None and fit['ok'])
        # windowed rest test (closeout.windowed_quiet; replaced the instantaneous quiet of 2026-12-23): 0.3 s means of leg rate
        # and gyro, and the accepted range changed less than 5 mm over 0.5 s
        t_obs = t_now
        rh = self.__dict__.setdefault('_co_rate_hist', [])
        rh.append((t_obs, float(np.linalg.norm(obs.rates[:12])), float(np.linalg.norm(obs.gyro))))
        rh[:] = [e for e in rh if t_obs - e[0] <= _closeout.REST_WIN_S + 1e-9]
        full = bool(rh) and t_obs - rh[0][0] >= _closeout.REST_WIN_S * 0.95
        leg_mean = float(np.mean([e[1] for e in rh])) if full else None
        gyro_mean = float(np.mean([e[2] for e in rh])) if full else None
        cam_hist = self.__dict__.setdefault('_co_rng_hist', [])
        if ok:
            cam_hist.append((t_obs, float(fit['rng'])))
        cam_hist[:] = [e for e in cam_hist if t_obs - e[0] <= 2.0 * _closeout.REST_CAM_WIN_S]
        # range change over the last 0.5 s: max minus min of the accepted fits in that window (a sway turning point is not quiet)
        win = [e[1] for e in cam_hist if t_obs - e[0] <= _closeout.REST_CAM_WIN_S]
        anchor = [e for e in cam_hist if e[0] <= t_obs - _closeout.REST_CAM_WIN_S]
        if anchor:                                  # the newest fit at or before the window start bounds the change too
            win = [anchor[-1][1]] + win
        covered = bool(anchor) and t_obs - anchor[-1][0] <= _closeout.REST_CAM_WIN_S + 0.15
        cam_change = (max(win) - min(win)) if (covered and win and t_obs - cam_hist[-1][0] <= 0.15) else None
        quiet = bool(_closeout.windowed_quiet(leg_mean, gyro_mean, cam_change))
        if quiet and 'first_quiet' not in sl and st.stage in ('braking', 'rest'):
            sl['first_quiet'] = dict(t=round(t_now, 3), rng=None if st.last_valid_range is None else round(float(st.last_valid_range), 4),
                                     lat=None if st.last_lat is None else round(float(st.last_lat), 4), yaw_est=round(float(yaw), 5))
        speed = 0. if quiet else float(getattr(self, '_co_speed', 0.))
        confirmed = bool(ok and _closeout.stance_confirmed(fit['rng'], fit['bias'], self._co_rest_cons))
        if ok and not getattr(self, '_co_lat_checked', False) and LAT_CHECK_LO_M <= fit['rng'] <= LAT_CHECK_HI_M:
            # lateral safety net (decision wired, action not yet): the first accepted fit at 0.80 to 0.90 m is logged and
            # held when its lateral is outside what the final leg corrects (closeout.lateral_plan; no turn-walk yet)
            self._co_lat_checked = True
            lat_err = float(fit['lat']) - float(self.goal[1])
            action, _ = _closeout.lateral_plan(lat_err, 0)
            self._co_lat_log = dict(range=round(float(fit['rng']), 4), lat=round(float(fit['lat']), 4),
                                    err=round(lat_err, 4), action=action)
            if isinstance(getattr(self, 'info', None), dict):
                self.info['lateral_check'] = dict(self._co_lat_log, t=round(float(self.t), 3), hold_on=bool(LATERAL_HOLD_ON))
            if action != 'none' and LATERAL_HOLD_ON:
                self.reason = 'Close-out hold: lateral_uncorrectable (lateral %.3f m, error %+.3f m)' % (fit['lat'], lat_err)
                return zero
        act = _closeout.decide(st, float(self.t), fit['rng'] if ok else None, fit['lat'] if ok else None, float(yaw),
                               speed, quiet, ok, walking_speed=float(self.CREEP_VX),
                               frame_id=fit['frame'] if ok else None, waist=fit['waist'] if ok else None,
                               confirmed=confirmed,
                               motion_reset=bool((leg_mean is not None and (leg_mean > _closeout.RESTART_RATE_X * _closeout.REST_LEG_MEAN
                                                 or gyro_mean > _closeout.RESTART_RATE_X * _closeout.REST_GYRO_MEAN))
                                                 or (ok and st.rest_range0 is not None and abs(float(fit['rng']) - st.rest_range0) > _closeout.RESTART_RANGE_M)))
        if act[0] == 'hold' and isinstance(getattr(self, 'info', None), dict):
            sl['hold'] = dict(t=round(float(self.t), 3), reason=str(act[1]))     # hold decisions also write the settle record
            self.info['settle'] = dict(sl)
        kind = act[0]
        if kind in ('walk', 'step'):
            v = float(act[1]) if kind == 'walk' else float(self._co_st.step_speed)
            self._co_speed = v
            self.halt, self.brake_hold_set = None, False
            self.network.heading_hold = None          # the walk is not held (the brake hold is set at the brake only)
            twist = np.array(self._one_approach_twist(yaw), float)
            twist[0] = v
            return twist
        if kind == 'brake':
            self._co_speed = 0.                   # the brake decision used the walk speed; the base decelerates from here
            if self.halt is None:
                self.stage = 'SONIC brake and settle'
                self.halt = float(self.t)
                self.network.heading_hold = self._one_hold_value()
                self.brake_hold_set = True
            return zero
        if kind == 'stand':
            return zero
        if kind == 'done':
            self.dock_rest = True
            sl['decision'] = dict(t=round(t_now, 3), rng=None if getattr(st, 'done_range', None) is None else round(float(st.done_range), 4),
                                  lat=None if getattr(st, 'done_lat', None) is None else round(float(st.done_lat), 4), yaw_est=round(float(yaw), 5))
            if isinstance(getattr(self, 'info', None), dict):
                self.info['settle'] = dict(sl)
                self.info['stance_reached_t'] = round(float(self.t), 3)     # time from 'stance reached' (audit)
            if getattr(st, 'done_range', None) is not None:
                self.range = float(st.done_range)   # the corridor judges the same range as the done decision
            if getattr(st, 'done_lat', None) is not None:
                self.y = float(st.done_lat)         # and the same lateral (the band is lateral-dependent)
            self._begin_transition()
            return zero
        self._co_speed = 0.                  # a hold commands no walk: the speed used by the predictors is zero
        refusal = getattr(self, '_co_fit', None) or {}
        why = (' (fit refused: %s)' % refusal['refusal']) if refusal.get('refusal') else ''
        self.reason = 'Close-out hold: %s%s' % (act[1], why)
        return zero

    def _window_ok(self, yaw):
        if self.window is None:
            return True
        lat, yaw_tol = self.window
        fresh = self.t - self.last_seen <= .3
        ex = float(self.range + self.goal[0])
        band = getattr(self, 'band', None)
        if DEST_WINDOW_BAND and band is not None:
            # TRIM_DEST_WINDOW_BAND: range acceptance is this grasp's reach band (aim coordinate); lateral and yaw unchanged
            return fresh and abs(self.goal[1] - self.y) <= lat and abs(yaw) <= yaw_tol and band[0] <= ex <= band[1]
        if ABOVE_ON:
            # TRIM_DOCK_ABOVE_THRESHOLD: conservative subset of the planner reach region (fit-based, no truth)
            ey = float(self.goal[1] - self.y)
            return (fresh and abs(ey) <= ABOVE_LAT_TRIG_M and ABOVE_EX_M[0] <= ex <= ABOVE_EX_M[1]
                    and np.radians(ABOVE_YAW_DEG[0]) <= yaw <= np.radians(ABOVE_YAW_DEG[1]))
        return fresh and abs(self.goal[1] - self.y) <= lat and abs(yaw) <= yaw_tol and abs(ex) <= self.range_tol

    def _retry_twist(self, yaw):
        """Corrective micro-approach: forward if the visual range is too long, lateral servo on the visual y."""
        ex = float(self.range + self.goal[0])
        ey = float(self.goal[1] - self.y)
        vx = float(np.clip(.6 * ex, 0., .15)) if ex > self.retry_ex_m else 0.
        if RANGE_BACK_ON:
            rb = _range_back(self, ex)                 # TRIM_DEST_RANGE_BACK: backward burst on overshoot, then settle
            if rb is not None:
                vx = rb
        if self.FWD_MIN > 0 and ex > self.retry_ex_m and not (RANGE_BACK_ON and getattr(self, 'rb_end', None) is not None):
            vx = max(vx, min(self.FWD_MIN, .15))     # test knob (capped at the servo's own 0.15 m/s) (TRIM_DEST_FWD_MIN, default 0): SONIC does not realize forward commands below about 0.15
        vy = float(np.clip(self.LAT_GAIN * ey, -self.LAT_CLIP, self.LAT_CLIP))
        if self.LAT_MIN and abs(ey) > (self.window[0] if self.window else 0.) and abs(vy) < self.LAT_MIN:
            vy = float(np.sign(ey) * self.LAT_MIN)     # experiment (TRIM_DEST_LAT_MIN, default 0): floor the retry lateral speed
        if LAT_FLOOR_V > 0. and self.window and abs(ey) > self.window[0] and abs(vy) < LAT_FLOOR_V:
            # experiment (TRIM_DEST_LAT_FLOOR, default off): lateral command above LAT_CLIP, outside the corridor tolerance
            vy = float(np.sign(ey) * LAT_FLOOR_V)
        wz = float(np.clip(-1.2 * yaw, -.32, .32)) if abs(yaw) > self.retry_yaw_rad else 0.
        ex_ok = abs(ex) <= self.retry_ex_m if RANGE_BACK_ON else ex <= self.retry_ex_m     # with range back, an overshoot is not done
        done = (ex_ok and abs(ey) <= self.window[0] and abs(yaw) <= self.window[1]) if self.window else True
        if RANGE_BACK_ON and getattr(self, 'rb_end', None) is not None:
            done = False                               # a backward burst or its settle is running
        return np.array([vx * np.cos(yaw) + vy * np.sin(yaw), vy * np.cos(yaw) - vx * np.sin(yaw), wz]), done

    def _above_twist(self, yaw):
        """TRIM_DOCK_ABOVE_THRESHOLD retry: distance-limited pulses at or above the SONIC thresholds, then a fresh fix.
        Order: in-place turn if yaw is outside the window, lateral pulse if |ey| is outside the window, forward pulse if
        short. No backward command (overshoot fails the attempt). At most ABOVE_MAX_PULSES pulses per attempt."""
        if self.t - self.last_seen > .3:
            return np.zeros(3), False
        if self._window_ok(yaw):
            self.above = None
            return np.zeros(3), True
        if getattr(self, '_above_k', None) != self.retries:       # new attempt: reset the pulse budget
            self._above_k, self.above, self.above_pulses = self.retries, None, 0
        if self.t - self.retry_t0 > ABOVE_TIMEOUT_S:
            return np.zeros(3), True
        a = self.above
        if a is not None:
            if self.t < a['end']:
                return a['twist'], False
            if self.t < a['end'] + ABOVE_WAIT_S:
                return np.zeros(3), False                        # hold for a fresh fix
            self.above = None
            self.above_pulses += 1
        if self.above_pulses >= ABOVE_MAX_PULSES:
            self.retry_log.append(dict(t=round(float(self.t), 3), event='pulses exhausted', pulses=self.above_pulses, retry=self.retries))
            return np.zeros(3), True
        ex = float(self.range + self.goal[0])
        ey = float(self.goal[1] - self.y)
        yaw_deg = float(np.degrees(yaw))
        if not (ABOVE_YAW_DEG[0] <= yaw_deg <= ABOVE_YAW_DEG[1]):
            err = yaw_deg - ABOVE_YAW_AIM_DEG
            w = -float(np.sign(err)) * ABOVE_WZ
            dur = min(ABOVE_PULSE_CAP_S, abs(np.radians(err)) / ABOVE_YAW_RATE)
            twist = np.array([0., 0., w])
        elif abs(ey) > ABOVE_LAT_TRIG_M:
            vy = float(np.sign(ey)) * ABOVE_VY
            dur = min(ABOVE_PULSE_CAP_S, abs(ey) / ABOVE_LAT_RATE)
            twist = np.array([vy * np.sin(yaw), vy * np.cos(yaw), 0.])
        elif ex > ABOVE_EX_M[1]:
            dur = min(ABOVE_PULSE_CAP_S, ex / ABOVE_FWD_RATE)
            twist = np.array([ABOVE_VX * np.cos(yaw), -ABOVE_VX * np.sin(yaw), 0.])
        else:
            return np.zeros(3), True                             # overshoot or out of reach: no backward command
        self.above = dict(twist=twist, end=float(self.t) + dur)
        return twist, False

    def _can_retry(self):
        if ONE_NEW:
            return self.retries < min(self.MAX_RETRIES, ONE_MAX_RETRIES)     # TRIM_ONE_NEW (c): at most ONE_MAX_RETRIES (1) under the flag
        if ABOVE_ON:
            return self.retries < 1
        if self.PULSE:   # both bounds: a settle retry that spends no pulse still counts as an attempt
            return self.pulses < self.PULSE_MAX and self.retries < self.PULSE_MAX
        return self.retries < self.MAX_RETRIES

    def _pulse_twist(self, yaw):
        """Pulse servo (TRIM_DEST_PULSE): realizable 0.2 pulses timed from the visual error, then a hold for a fresh fix.
        Lateral is not pulsed: it goes through TWF. Each pulse uses one unit of the budget (self.pulses)."""
        ex = float(self.range + self.goal[0])
        ey = float(self.goal[1] - self.y)
        if self.window is None:
            return np.zeros(3), True
        wy, wyaw = self.window
        if ex <= self.retry_ex_m and abs(ey) <= wy and abs(yaw) <= wyaw:
            self.pulse = None
            return np.zeros(3), True
        if self.t - self.retry_t0 > self.PULSE_TIMEOUT_S:
            return np.zeros(3), True
        if self.pulse is not None:
            if self.t < self.pulse['end']:
                return self.pulse['twist'], False
            if self.t < self.pulse['end'] + self.PULSE_WAIT_S:
                return np.zeros(3), False
            self.pulse = None
        if self.pulses >= self.PULSE_MAX:
            return np.zeros(3), True
        if abs(yaw) > wyaw:
            dur = max(abs(yaw) / self.PULSE_YREAL - self.PULSE_LEAD_S, .05)
            twist = np.array([0., 0., -float(np.sign(yaw)) * self.PULSE_YAW])
        elif ex > self.retry_ex_m:
            dur = max(ex / self.PULSE_VREAL - self.PULSE_LEAD_S, .05)
            twist = np.array([self.PULSE_V * np.cos(yaw), -self.PULSE_V * np.sin(yaw), 0.])
        else:
            return np.zeros(3), True            # only lateral is left: TWF handles it; with TWF off the window check decides
        self.pulses += 1
        self.pulse = dict(end=float(self.t) + float(dur), twist=twist)
        return twist, False

    def _pp_twist(self, yaw):
        """Pure-pursuit re-approach: back off, then walk forward at PP_V while steering yaw to a look-ahead point on the goal
        line. No in-place turn and no lateral command. Visual ex, ey and the estimator yaw only."""
        ex = float(self.range + self.goal[0])
        ey = float(self.goal[1] - self.y)
        if self.window is None:
            return np.zeros(3), True
        wy, wyaw = self.window
        if ex <= self.retry_ex_m and abs(ey) <= wy and abs(yaw) <= wyaw:
            self.pp = None
            return np.zeros(3), True
        if self.t - self.retry_t0 > self.PULSE_TIMEOUT_S:
            return np.zeros(3), True
        if self.pp is None and abs(ey) <= wy:
            return self._pulse_twist(yaw)          # only forward/yaw left: the pulse servo handles those (no attempt running)
        if self.pp is None:
            if self.pulses >= self.PULSE_MAX:
                return np.zeros(3), True
            self.pulses += 1
            self.pp = dict(phase='back', t0=float(self.t), dur=self.PP_BACK_M / self.PULSE_VREAL)
        p = self.pp
        if p['phase'] == 'back':
            if self.t - p['t0'] < p['dur']:
                return np.array([-self.PP_V, 0., 0.]), False      # body frame: straight back
            p['phase'], p['t0'] = 'fwd', float(self.t)
            return np.zeros(3), False
        if ex <= self.PP_STOP_EX:
            # brake: hold for a fresh fix; if the lateral error is still out, drop the attempt (next tick backs off again)
            p.setdefault('brake_t', float(self.t))
            if abs(ey) <= wy:
                self.pp = None                     # lateral inside the window: the pulse servo does the last few cm
                return self._pulse_twist(yaw)
            if self.t - p['brake_t'] >= self.PULSE_WAIT_S:
                self.pp = None                     # still out after a fresh fix: next tick starts a new back-off (one pulse)
            return np.zeros(3), False
        look = max(self.PP_LOOK_M, .2)
        desired = float(np.arctan2(ey, look))      # heading toward the goal-line point ahead (rack frame)
        wz = float(np.clip(self.PP_KP * (desired - yaw), -self.PP_WMAX, self.PP_WMAX))
        return np.array([self.PP_V, 0., wz]), False  # body-frame forward with yaw steering: sideways motion comes from the heading

    def _one_lead(self):
        """TRIM_ONE_NEW (1): brake lead at the instance creep speed (ONE_STOP_DIST_M at the measured 0.28 m/s)."""
        return one_stop_lead(ONE_STOP_DIST_M, self.CREEP_VX)

    def _one_attempt(self, why):
        """TRIM_ONE_NEW (3): an attempt that ends outside the window at rest walks back out to ONE_WALKBACK_RANGE_M, then
        approaches again. Counts as one retry (_can_retry, capped at ONE_MAX_RETRIES). Returns False when none is left."""
        if not self._can_retry():
            return False
        self.retries += 1
        self.retry_t0 = float(self.t)
        self.halt = None
        self.walkback = dict(t0=float(self.t))
        self.network.heading_hold = None      # the hold ends with the walk back (it is set again at the next brake)
        self.brake_hold_set = False
        self.ref_shift, self.ref_shifts = 0., 0
        self._one_ey_hist = None
        self._aim_t0 = None
        self.stage = 'walk back'
        self.retry_log.append(dict(t=round(float(self.t), 3), event='walk back start (%s)' % why, retry=self.retries))
        return True

    def _one_hold_value(self):
        """TRIM_ONE_NEW (1b): held reference in the yaw convention of _walk (goal heading plus the shift applied so far)."""
        return float(ONE_GOAL_HEADING_RAD - self.bias + self.ref_shift)   # set at the brake; later shifts add to the value already held

    def _one_ref_shift(self, yaw):
        """TRIM_ONE_NEW (1b): at rest, lateral and range inside the window but heading outside it (up to ONE_REF_MAX_DEG):
        shift the held reference by -error / ONE_REF_GAIN and restart the settle (the rest rule and the window run again).
        At most ONE_REF_MAX_STEPS shifts per attempt. Returns True when a shift was made."""
        if self.ref_shifts >= ONE_REF_MAX_STEPS or self.window is None or self._rest_ok_t is None:
            return False                       # only at a true rest (the rest rule, not the looser settle timeout)
        lat, yaw_tol = self.window
        ex = float(self.range + self.goal[0])
        ey = float(self.goal[1] - self.y)
        err = float(yaw) - ONE_GOAL_HEADING_RAD
        if not (abs(ey) <= lat and abs(ex) <= float(getattr(self, 'range_tol', .05)) and yaw_tol < abs(err) <= np.radians(ONE_REF_MAX_DEG)):
            return False
        step = -err / ONE_REF_GAIN
        self.ref_shift += step
        self.ref_shifts += 1
        self.network.heading_hold = float(self.network.heading_hold if self.network.heading_hold is not None else self._one_hold_value()) + step
        self.halt = float(self.t)
        self.retry_log.append(dict(t=round(float(self.t), 3), event='ref shift', err_deg=round(float(np.degrees(err)), 3),
                                   shift_deg=round(float(np.degrees(self.ref_shift)), 3), n=self.ref_shifts))
        return True

    def _back_rest_ok(self, obs):
        """TRIM_ONE_NEW (2): True once the zero command after a walk back has been quiet for ONE_BACK_REST_S (policy-side rates
        and gyro, not the full rest rule), or ONE_BACK_REST_MAX_S has passed. Clears the gate when it returns True."""
        t = float(self.t)
        el = t - float(self.rest_gate)
        quiet = bool(np.max(np.abs(obs.rates[:12])) < .2 and np.linalg.norm(obs.gyro) < .1)
        if quiet:
            if self._quiet_t0 is None:
                self._quiet_t0 = t                 # start of the current unbroken quiet run
        else:
            self._quiet_t0 = None
        held = 0. if self._quiet_t0 is None else t - self._quiet_t0
        if el >= ONE_BACK_REST_MAX_S or held >= ONE_BACK_REST_S:
            self.rest_gate = None
            self._quiet_t0 = None
            self.network.heading_hold = None       # the walk resumes without the walk-back hold (set again at the next brake)
            self.retry_log.append(dict(t=round(t, 3), event='walk back rest over', elapsed=round(el, 3), quiet_s=round(held, 3)))
            return True
        return False

    def _one_walkback_twist(self, yaw):
        """TRIM_ONE_NEW (3): straight back at ONE_WALKBACK_VX with heading held; ends at ONE_WALKBACK_RANGE_M (rack in view)."""
        t = float(self.t)
        if t - float(self.last_seen) > .3:
            self.reason = self.reason or 'Rack lost on walk back'
            self.walkback = None
            return np.zeros(3)
        if float(self.range) >= -float(self.goal[0]) + ONE_WALKBACK_MARGIN_M:
            self.walkback = None
            self.stage = 'SONIC visual approach'
            self.rest_gate = t
            self.network.heading_hold = self._one_hold_value()   # TRIM_ONE_NEW (2): hold the heading through the rest gate
            self.retry_log.append(dict(t=round(t, 3), event='walk back done', range=round(float(self.range), 4)))
            return np.zeros(3)
        if t - self.walkback['t0'] > ONE_WALKBACK_MAX_S:
            self.reason = self.reason or 'Walk back timeout'
            self.walkback = None
            return np.zeros(3)
        return np.array([-ONE_WALKBACK_VX, 0., float(np.clip(-1.2 * yaw, -.32, .32))])

    def _one_ey_avg(self, ey):
        """TRIM_ONE_NEW (1): mean lateral error over ONE_GAIT_AVG_S (the base swings by several cm per step)."""
        from collections import deque
        if self._one_ey_hist is None:
            self._one_ey_hist = deque()
        t = float(self.t)
        self._one_ey_hist.append((t, float(ey)))
        while self._one_ey_hist and t - self._one_ey_hist[0][0] > ONE_GAIT_AVG_S:
            self._one_ey_hist.popleft()
        return float(np.mean([e for _, e in self._one_ey_hist]))

    def _one_approach_twist(self, yaw):
        """TRIM_ONE_NEW (1): forward at the instance creep speed, no lateral command. The heading target is pure pursuit
        on the goal line (gait-averaged lateral), blending to ONE_GOAL_HEADING_RAD at the brake point (0.3 m blend)."""
        ex = float(self.range + self.goal[0])
        if self._aim_t0 is None:
            self._aim_t0 = float(self.t)     # the start shift follows the first forward command
        aim = self.aim if float(self.t) - self._aim_t0 < ONE_START_S else 0.
        ey = self._one_ey_avg(float(self.goal[1] + aim - self.y))
        blend = float(np.clip((ex - self._one_lead()) / .3, 0., 1.))
        target = blend * float(np.arctan2(ey, self.PP_LOOK_M)) + (1. - blend) * ONE_GOAL_HEADING_RAD
        self.steer_target = float(target)
        wz = float(np.clip(self.PP_KP * (target - yaw), -self.PP_WMAX, self.PP_WMAX))
        vy = 0.
        if ONE_LAT_ON:
            vy = one_lat_cmd(float(np.clip(ONE_LAT_GAIN * (self.goal[1] + aim - self.y), -ONE_LAT_CAP, ONE_LAT_CAP)))
        return np.array([float(self.CREEP_VX), vy, wz])

    def _at_station(self):
        return (not self.STATION) or float(self.range) >= self.STATION_RANGE - .05

    def _twf_active(self, yaw):
        if not self.TWF or self.PP:
            return False
        ey = float(self.goal[1] - self.y)
        if self.PULSE and self.pulse is not None and self.t < self.pulse['end'] + self.PULSE_WAIT_S:
            return False                          # pulse or fresh-fix hold in progress: no TWF yet
        forced = self.TWF_FORCE_LAT > 0 and not self.twf_forced
        again = self.PULSE and self.twf_starts < self.PULSE_TWF_MAX and self.pulses < self.PULSE_MAX
        if (self.twf is None or self.twf['done']) and (abs(ey) > self.TWF_MIN_M or forced) and (again if self.PULSE else self.twf_retry != self.retries):
            if not self._at_station():
                if not self.backout_wanted:
                    self.backout_wanted, self.backout_t0 = True, float(self.t)
                return False                        # turns only at the station: back straight out first
            self.backout_wanted = False
            lat = self.TWF_FORCE_LAT if forced else abs(ey)
            self.twf_forced = self.twf_forced or forced
            if self.PULSE:
                self.pulses += 1
                self.twf_starts += 1
                self.pulse = None
            h = float(self.TWF_DIR * (np.sign(ey) or 1.0) * np.pi / 2)
            # The back-turn (heading h -> 0) moves the pelvis along the walk direction by fwd_bt; walk less/more by that amount.
            fwd_bt = self.TWF_COMP_RIGHT_FWD if h > 0 else self.TWF_COMP_LEFT_FWD
            comp = -fwd_bt if (self.TWF_COMP and h < 0) else 0.   # h>0 (right back-turn) has no measured translation: left unshifted
            self.twf = dict(stage='turn', h=h, lat=lat, comp=float(comp),
                            walk=float(max(lat + comp, 0.)), t0=float(self.t), t1=float(self.t), done=False)
            self.retry_log.append(dict(t=round(float(self.t), 3), event='twf start', h=round(self.twf['h'], 4),
                                       ey=round(float(ey), 4), lat=round(float(lat), 4), forced=bool(forced), retry=self.retries,
                                       comp=round(float(comp), 4), walk=round(self.twf['walk'], 4)))
        return self.twf is not None and not self.twf['done']

    def _twf_twist(self, yaw):
        """One tick of the turn-walk-turn correction. Returns (body twist, finished). Each stage has its own timeout."""
        tw = self.twf
        limit = 2 * self.TWF_TURN_S + self.TWF_STAGE_S
        if self.TWF_CL:
            limit = 2 * self.TWF_TURN_S + max(self.TWF_STAGE_S, self.CL_TIMEOUT_S) + (self.PULSE_WAIT_S if self.PULSE else 0.)
        if self.t - tw['t0'] > limit:
            tw['done'] = True
            return np.zeros(3), True
        if tw['stage'] == 'turn':
            err = wrap(tw['h'] - yaw)
            if abs(err) < self.TWF_TOL_RAD or self.t - tw['t1'] > self.TWF_TURN_S:
                # A turn that stalled short of the heading is not walked (the walk would go toward the rack): turn back.
                tw['stage'], tw['t1'] = ('walk' if abs(err) < .15 else 'back'), float(self.t)
                return np.zeros(3), False
            return np.array([0., 0., float(np.clip(1.5 * err, -.42, .42))]), False
        if tw['stage'] == 'walk' and self.TWF_CL:
            # Walk on leg odometry (self.odo, advanced per tick when TRIM_DEST_ODO=1). Without it: time plus CL_DELAY_S.
            prog = None
            if 'odo0' not in tw and self.odo is not None:
                tw['odo0'] = np.array(self.odo, float)
                tw['dir'] = np.array([np.cos(tw['h'] - self.bias), np.sin(tw['h'] - self.bias)])   # odometry has no bias
            if 'odo0' in tw and self.odo is not None:
                prog = float((np.array(self.odo, float) - tw['odo0']) @ tw['dir'])
                done_walk, why = prog >= tw['walk'], 'odometry'
            else:
                done_walk, why = self.t - tw['t1'] >= (tw['walk'] + .01) / self.TWF_V + self.CL_DELAY_S, 'time+delay'
            if done_walk or self.t - tw['t1'] > self.CL_TIMEOUT_S:
                self.retry_log.append(dict(t=round(float(self.t), 3), event='walk end', why=why if done_walk else 'timeout',
                                           walk=round(float(tw['walk']), 4), prog=None if prog is None else round(prog, 4)))
                tw['stage'], tw['t1'] = ('fix' if self.PULSE else 'back'), float(self.t)
                return np.zeros(3), False
            return np.array([self.TWF_V, 0., 0.]), False
        if tw['stage'] == 'walk':
            # Time-based: DestApproach has no odometry. Distance = |ey| at the commanded speed; the retry servo corrects the rest.
            if self.t - tw['t1'] >= (tw['walk'] + .01) / self.TWF_V or self.t - tw['t1'] > self.TWF_STAGE_S:
                tw['stage'], tw['t1'] = ('fix' if self.PULSE else 'back'), float(self.t)
                return np.zeros(3), False
            return np.array([self.TWF_V, 0., 0.]), False
        if tw['stage'] == 'fix':
            # Pulse mode: hold and take a fresh visual fix before the back-turn, so the turn decision uses a current ey.
            if self.t - tw['t1'] >= self.PULSE_WAIT_S:
                tw['stage'], tw['t1'] = 'back', float(self.t)
            return np.zeros(3), False
        # back: always turn to the rack yaw (0 in the goal frame), as nav3 START_CORR v2 does
        err = wrap(0. - yaw)
        if abs(err) < self.TWF_TOL_RAD or self.t - tw['t1'] > self.TWF_TURN_S:
            tw['done'] = True
            return np.zeros(3), True
        return np.array([0., 0., float(np.clip(1.5 * err, -self.TWF_BACK_W, self.TWF_BACK_W))]), False

    def _walk(self, obs):
        d, job = self.d, self.job
        R = sonic.rotation(d.qpos[3:7])
        yaw = np.arctan2(R[1, 0], R[0, 0]) + self.bias
        self.steer_target = None   # logging: set again only on a STEER walk tick
        self.gate_yaw = float(yaw)   # logging only: the yaw the window gate and the settle use this tick (dest log field 12)
        twist = np.zeros(3)
        if ONE_NEW and not (.22 <= float(self.CREEP_VX) <= .5):
            # TRIM_ONE_NEW: checked on the instance value at each walk tick (carry.py sets it, but the class default 0.20 is also refused)
            raise ValueError('TRIM_ONE_NEW needs a creep speed of at least 0.22 m/s on the instance (a 0.20 command is zeroed after yaw rotation)')
        if (ABOVE_ON or SEQ_ON) and (self.TWF or self.PULSE or self.PP):
            raise ValueError('dock law flags (TRIM_DOCK_ABOVE_THRESHOLD, TRIM_DOCK_SEQ) are exclusive with TWF, PULSE and PP')
        if self.seq is not None and self.seq.done is None and self.nom is None:
            self._seq_walk(obs, yaw)
            return
        if ONE_NEW and self.walkback is not None:
            if self._one_t0 is not None and self.t - self._one_t0 > ONE_APPROACH_MAX_S:
                self.reason = self.reason or 'Approach over %.0f s in total' % ONE_APPROACH_MAX_S
                self.walkback = None
                twist = np.zeros(3)
            else:
                twist = self._one_walkback_twist(yaw)    # TRIM_ONE_NEW (3): walk back out, no retry servo
            sent = self._cmd(twist)
            self.last_twist = sent
            self.info.update(twist=sent.tolist(), twist_raw=np.asarray(twist, float).tolist(), retry=self.retries)
            return
        clock_out = self.PULSE and self.retry_stage and self.t - self.retry_t0 > self.PULSE_TIMEOUT_S
        if self.retry_stage and not clock_out and self._twf_active(yaw):
            twist, tdone = self._twf_twist(yaw)
            self.retry_log.append(dict(t=round(float(self.t), 3), event='twf', stage=self.twf['stage'], yaw=round(float(yaw), 4),
                                       ey=round(float(self.goal[1] - self.y), 4), retry=self.retries))
            if tdone:
                if self.PULSE:
                    self.pulse = dict(end=float(self.t), twist=np.zeros(3))   # hold for a fresh fix, then TWF may re-trigger
                else:
                    self.twf_retry = self.retries
                    self.retry_t0 = float(self.t)        # the retry clock restarts for the lateral servo after the turn back
            sent = self._cmd(twist)
            self.last_twist = sent
            self.info.update(twist=sent.tolist(), twist_raw=np.asarray(twist, float).tolist(), retry=self.retries, twf=self.twf['stage'])
            return
        if self.retry_stage:
            if self.STATION and self.backout_wanted and not ABOVE_ON:
                # Station rule: back straight out to the station as one move; the servo is not consulted (no pulses, no turns).
                if self._at_station() or self.t - self.backout_t0 > self.BACKOUT_S:
                    self.backout_wanted = False
                self.pulse = None
                twist, done = np.array([-self.PP_V, 0., 0.]), False
            elif self.t - self.last_seen > .16:       # stale rack fit: hold still, never servo on a frozen estimate
                twist, done = np.zeros(3), False
            else:
                twist, done = (self._above_twist(yaw) if ABOVE_ON else
                               (self._pp_twist(yaw) if self.PP else (self._pulse_twist(yaw) if self.PULSE else self._retry_twist(yaw))))
                if self.STATION and not ABOVE_ON and not self._at_station() and abs(twist[2]) > 1e-9 and np.hypot(twist[0], twist[1]) < .05:
                    # Pure in-place yaw away from the station: back out instead, and refund the pulse it used.
                    if self.PULSE:
                        self.pulses = max(0, self.pulses - 1)
                    self.pulse = None
                    self.backout_wanted, self.backout_t0 = True, float(self.t)
                    twist, done = np.array([-self.PP_V, 0., 0.]), False
            self.retry_log.append(dict(t=round(float(self.t), 3), ex=round(float(self.range + self.goal[0]), 4),
                                       ey=round(float(self.goal[1] - self.y), 4), yaw=round(float(yaw), 4),
                                       retry=self.retries, done=bool(done)))
            if done or self.t - self.retry_t0 > (self.PULSE_TIMEOUT_S if (self.PULSE or self.STATION or ABOVE_ON) else self.RETRY_TIMEOUT_S + (RANGE_BACK_EXTRA_S if RANGE_BACK_ON else 0.)):
                self.retry_stage = False
                self.backout_wanted, self.backout_t0 = False, None
                self.halt = None
            sent = self._cmd(twist)
            self.last_twist = sent
            self.info.update(twist=sent.tolist(), twist_raw=np.asarray(twist, float).tolist(), retry=self.retries)
            return
        self._co_yaw = float(yaw)           # TRIM_ONE_CLOSEOUT: heading for the command history
        gated = bool(ONE_NEW and self.rest_gate is not None and not self._back_rest_ok(obs))
        if ONE_NEW and getattr(self, '_one_t0', None) is None:
            self._one_t0 = float(self.t)
        if ONE_NEW and float(self.t) - getattr(self, '_one_t0', float(self.t)) > ONE_APPROACH_MAX_S:
            self.reason = self.reason or 'Approach over %.0f s in total' % ONE_APPROACH_MAX_S
        if ONE_CLOSEOUT and self.t >= .5 and not gated:
            # TRIM_ONE_CLOSEOUT: the close-out policy owns the approach, the brake, the settle and the window.
            twist = self._co_tick(obs, yaw)
            sent = self._cmd(twist)
            self.last_twist = sent
            self.info.update(twist=sent.tolist(), twist_raw=np.asarray(twist, float).tolist(), heading_rad=float(yaw),
                             closeout=self._co_st.stage, closeout_steps=self._co_st.step_ins)
            return
        if self.t >= .5 and self.halt is None and not gated:
            if self.t - self.last_seen > .3:
                self.reason = 'Rack lost'
            elif self.range < -self.goal[0] + (self._one_lead() if ONE_NEW else self.brake_lead):
                self.stage = 'SONIC brake and settle'
                self.halt = self.t
                if ONE_NEW:
                    self.network.heading_hold = self._one_hold_value()   # TRIM_ONE_NEW (1b): hold from the brake on, not during the walk
                    self.brake_hold_set = True    # approach.py keeps this hold at dock-ready (carry passes it to the placement stand)
                self.lp_n, self.lp_end, self.lp_quiet, self.lp_block, self.lp_free = 0, None, None, 0., -np.inf   # TRIM_DEST_LAT_PULSE: budget per brake hold
            elif (self._one_lim_check(self.t) if ONE_NEW else self.t >= 5.6):
                self.reason = self.reason or 'Approach timeout'
            else:
                self.stage = 'SONIC visual approach'
                if self.range < -self.goal[0] + self.CREEP_ZONE_M:
                    vx = self.CREEP_VX          # TRIM_ONE_NEW sets CREEP_VX on the instance (carry.py), so the record shows it
                else:
                    vx = min(.32, .15 + .45 * (self.range + self.goal[0] - .065))
                if ABOVE_ON:
                    vx = max(vx, ABOVE_VX)      # TRIM_DOCK_ABOVE_THRESHOLD: no sub-threshold forward command on the approach
                vy = np.clip(self.LAT_GAIN * (self.goal[1] - self.y), -self.LAT_CLIP, self.LAT_CLIP)
                if ONE_NEW:
                    vy = one_lat_cmd(vy)        # TRIM_ONE_NEW: no lateral command inside the dead band
                wz = np.clip(-1.2 * yaw, -.32, .32)
                if self.STEER:
                    # TRIM_DOCK_STEER (experiment, default off): the sidestep is not realised by the walk, so steer the heading
                    # at a look-ahead point on the lateral-corrected goal line, pure pursuit as in _pp_twist. The target heading
                    # blends to 0 over the 0.3 m before the brake point, so the walk arrives square (yaw 0 at the brake).
                    # The command is body frame (forward along the body, yaw steering), as in _pp_twist: a rack-frame
                    # rotation would cancel the sideways motion the heading produces.
                    ex_rem = float(self.range + self.goal[0])
                    blend = float(np.clip((ex_rem - self.brake_lead) / .3, 0., 1.))
                    self.steer_target = blend * float(np.arctan2(self.goal[1] - self.y, self.PP_LOOK_M))
                    wz = float(np.clip(self.PP_KP * (self.steer_target - yaw), -self.PP_WMAX, self.PP_WMAX))
                    twist = np.array([vx, 0., wz])
                else:
                    twist = np.array([vx * np.cos(yaw) + vy * np.sin(yaw), vy * np.cos(yaw) - vx * np.sin(yaw), wz])
                if ONE_NEW:
                    twist = self._one_approach_twist(yaw)   # TRIM_ONE_NEW (1): steering approach at the creep speed (lateral only if ONE_LAT_ON)
        elif gated:
            twist = np.zeros(3)                 # TRIM_ONE_NEW (2): zero after a walk back until quiet
        elif self.halt is not None:
            # TRIM_ONE_NEW: exactly zero after the brake (no brake hold, no servo), so the base can come to rest on its own
            twist = np.zeros(3) if ONE_NEW else self._settle_twist(yaw)     # dev/nav3 hook: zero in base; NAV3_BRAKE_HOLD only
        sent = self._cmd(twist)
        self.last_twist = sent
        self.info.update(twist=sent.tolist(), twist_raw=np.asarray(twist, float).tolist(), sonic_calls=self.network.tracker.calls,
                         plans=self.network.plans, heading_rad=float(yaw))
        if ONE_NEW and self.halt is not None:
            self._rest_done(obs, yaw)      # TRIM_ONE_NEW (a): the rest history runs from the brake, once per tick
        if self.halt is not None and self.t - self.halt >= 1.45:
            # TRIM_DEST_LAT_PULSE: while the pulse law owns the settle, no retry or transition decision is taken.
            pend = (LAT_PULSE_ON and self.brake_hold and self.window is not None and _lat_pulse_pending(
                self, float(self.range + self.goal[0]), float(self.goal[1] - self.y), yaw)) or _ramp_pending(self)
            if self.t - self.last_seen > .16:
                self.reason = 'Lost rack while settling'
            elif pend:
                pass
            elif ONE_NEW and not _settle_timeout_due(self) and self._rest_ok_t is None:
                pass                       # TRIM_ONE_NEW: the window is judged at rest; the settle timeout keeps priority (below)
            elif np.max(np.abs(obs.rates[:12])) < .2 and np.linalg.norm(obs.gyro) < .1:
                # Test knob: one forced correction at the dock settle, whatever the window says (TRIM_DEST_TWF_FORCE_LAT).
                forced_now = self.TWF and self.TWF_FORCE_LAT > 0 and not self.twf_forced and self.retries < self.MAX_RETRIES
                ramp_hold = self._ramp_gate(obs.joints)     # TRIM_DEST_RAMP_IN_HOLD: starts the ramp on the first quiet tick
                if ramp_hold:
                    pass
                elif (self.window is not None and not self._window_ok(yaw)) or forced_now:
                    if ONE_NEW and self._one_ref_shift(yaw):
                        return
                    if ONE_NEW and self._one_attempt('window'):
                        return
                    if self._can_retry():
                        self.retries += 1
                        self.retry_t0 = float(self.t)
                        self.retry_stage = True
                        self.backout_wanted, self.backout_t0 = False, None
                        self.pp = None
                        self.halt = None
                        self.stage = 'retry servo'
                        self.retry_log.append(dict(t=round(float(self.t), 3), event='retry start', retry=self.retries))
                        return
                    self.retry_log.append(dict(t=round(float(self.t), 3), event='retries exhausted', retry=self.retries))
                    # Transfer gate: the window is the acceptance, not the navigation corridor (75 mm).
                    self.reason = 'Dock window not reached after retries'
                    return
                if not ramp_hold:
                    if ONE_NEW:
                        self.dock_rest = self._rest_ok_t is not None     # TRIM_ONE_NEW (a): at rest at the transfer
                    self._begin_transition()
            elif _settle_timeout_due(self):
                # Transfer gate: a settle that never quiets still gets the visual window check and a retry (if any).
                if ONE_NEW and self.window is not None and not self._window_ok(yaw) and self._one_attempt('settle timeout'):
                    return
                if self.window is not None and self._can_retry() and not self._window_ok(yaw):
                    self.retries += 1
                    self.retry_t0 = float(self.t)
                    self.retry_stage = True
                    self.backout_wanted, self.backout_t0 = False, None
                    self.pp = None
                    self.halt = None
                    self.stage = 'retry servo'
                    self.retry_log.append(dict(t=round(float(self.t), 3), event='retry start (settle timeout)', retry=self.retries))
                    return
                if ONE_NEW:
                    # TRIM_ONE_NEW (a): timeout without rest. The window decides: inside, go on to the placement stand, where the
                    # 10 s hold decides; the record says rest=false, and the hold ends at rest only if it does.
                    self.dock_rest = self._rest_ok_t is not None
                    self.retry_log.append(dict(t=round(float(self.t), 3), event='settle timeout', rest=self.dock_rest))
                    if self.window is None or self._window_ok(yaw):
                        self._begin_transition()
                        return
                self.reason = 'Leg motion still above settle tolerance'
        _trace_corridor(self, 'dest_walk')

    def _seq_walk(self, obs, yaw):
        """TRIM_DOCK_SEQ: sequenced dock law. Estimates are the rack fit (range, lateral) and the gate yaw; gyro is the
        IMU rate. No truth. Completion hands over to the transition on success; failure ends the approach."""
        est = None
        if self.t - self.last_seen <= .16:
            est = dict(ex=float(self.range + self.goal[0]), ey=float(self.goal[1] - self.y), yaw=float(yaw))
        gyro = float(np.linalg.norm(obs.gyro))
        twist = np.array(self.seq.step(float(self.t), est, gyro), float)
        self.stage = 'SEQ ' + self.seq.state
        sent = self._cmd(twist)
        self.last_twist = sent
        self.info.update(twist=sent.tolist(), twist_raw=np.asarray(twist, float).tolist(), seq=self.seq.state, cycle=self.seq.cycle, heading_rad=float(yaw))
        if self.seq.done == 'ok':
            self.retry_log.append(dict(t=round(float(self.t), 3), event='seq ok', cycle=self.seq.cycle))
            self._begin_transition()
        elif self.seq.done == 'fail':
            self.retry_log.append(dict(t=round(float(self.t), 3), event='seq fail', reason=self.seq.reason, cycle=self.seq.cycle))
            self.reason = 'Dock window not reached after retries: ' + str(self.seq.reason)
        self.retry_log.extend(dict(t=e['t'], event='seq ' + e['state'], cycle=e['cycle'], reason=e['reason'])
                              for e in self.seq.events[self._seq_logged:])
        self._seq_logged = len(self.seq.events)

    def _begin_transition(self):
        """Unloaded destination dock: legs-only settle. The arms hold the walking posture.

        The S13 observe-pose arm path is not used here: for D01 it collides with target_row2_shelf
        (right_hand_index_1_link / pad_index). Approach's stance checks still apply: corridor (x/y within
        0.075 m), heading, height within 0.04 m and a recent rack estimate, with gyro and rates settled.
        """
        q = self._estimated_pose()
        if not dock_corridor_ok(q, self.goal, float(self.y)):
            self.reason = 'Stopped outside the approach corridor'
            return
        self.nom = q.copy()
        self.bank = (np.tile(self.d.qpos[self.qa], (45, 1)), np.zeros((45, 43)))   # hold current posture
        self.ramp = self.t
        self.stage = 'Unloaded destination dock: legs settle'

    def _visual(self, obs):
        def passes(h):
            return abs(h[1]) <= .18 and abs(self.edge_y - h[2] - self.goal[1]) <= ACQUIRE_LATERAL_M

        # Seed range first; while not yet acquired, sweep candidate ranges over the same depth frame when the seed
        # fails or is rejected by the gates. Sensor-only; no motion is commanded for this.
        seed = float(self._fit_seed) if ONE_CLOSEOUT else self.range   # the close-out seed follows raw fits and dead reckoning
        hit = rack_front_gap(self.m, self.d, obs.depth, seed, self.bias, noise_spec=self.noise_spec)
        if self.reacquire:
            # dev/nav3: sweep when the seed gives no fit before acquisition, or when the rack has been lost after it.
            lost = self.acquired and (obs.frame_s - self.last_seen) > REACQ_LOST_S and self.halt is None
            if (not self.acquired and hit is None) or (lost and (hit is None or not passes(hit))):
                # Lost (not settling): only ranges near the last accepted range, so a passing structure far away
                # (the robot's own hand, a farther rack) cannot take over the estimate.
                near = None if not self.acquired else (self.range - REACQ_RANGE_M, self.range + REACQ_RANGE_M)
                best = self._sweep_best(obs, passes, near)
                if best is not None:
                    hit = best
        elif hit is None and not self.acquired:
            # Sweep only when the seed range gives no fit (round-5c order; the sweep-on-rejected variant lost
            # seeds 1 and 2 in round 5d).
            for cand in ACQUIRE_RANGES:
                hit = rack_front_gap(self.m, self.d, obs.depth, float(cand), self.bias, noise_spec=self.noise_spec)
                if hit is not None:
                    break
        if ONE_CLOSEOUT and hit is None and self.acquired:
            # flag on: the rack was seen and is now missing from the seed window: one fit at the gated range (re-seed)
            hit = rack_front_gap(self.m, self.d, obs.depth, float(self.range), self.bias, noise_spec=self.noise_spec)
        rec = None
        if self.debug is not None:
            valid = int(np.count_nonzero((obs.depth > .15) & (obs.depth < 3.)))
            rec = dict(t=round(float(obs.frame_s), 3), range_in=round(float(self.range), 4),
                       bias_in=round(float(self.bias), 4), valid_depth_px=valid, hit=None, accepted=False)
            self.debug.append(rec)
            if len(self.debug) <= 3 and getattr(self, 'debug_dir', None):
                os.makedirs(self.debug_dir, exist_ok=True)
                np.savez(os.path.join(self.debug_dir, f'dest_frame_{len(self.debug)}.npz'), depth=obs.depth,
                         quat=self.d.qpos[3:7].copy(), joints=self.d.qpos[7:50].copy(), range_in=self.range)
        if hit is None:
            self.info['dest_fit'] = 'none'
            return
        distance, bias, edge, n, info = hit
        self._co_raw = (round(float(distance), 4), round(float(edge), 4), round(float(bias), 4))   # raw fit before the gate (dest log)
        if rec is not None:
            rec['hit'] = dict(distance=round(distance, 4), heading=round(bias, 4), edge_pelvis=round(edge, 4),
                              y_est=round(self.edge_y - edge, 4), n_front=n, **info)
        self.info['dest_fit'] = dict(info, edge_pelvis=round(edge, 4), n_front=n)
        guard = getattr(self, '_sw_odo_lat', None)
        if guard is not None:
            # TRIM_SIDEWAYS_HANDOVER: aliasing guard (the fit can see the source rack, 1.2 m off, above 0.70 m true lateral)
            from . import sideways as _sw
            refusal = _sw.fit_refusal(self.edge_y - edge, guard())
            if refusal is not None:
                self.info['dest_fit_refused'] = refusal
                return
        if not passes((distance, bias, edge)):
            return
        if rec is not None:
            rec['accepted'] = True
        if ONE_CLOSEOUT:
            was_acquired = self.acquired
            co_fit_accept(self, obs, distance, self.edge_y - edge, bias=bias, edge=edge)      # TRIM_ONE_CLOSEOUT: compensated, residual-gated, waist attached
            ok = bool(self._co_fit['ok'])
            if ok:
                self.acquired = True            # acquisition is the gate's decision under the flag
            if ok or not was_acquired:
                # before acquisition the seed follows raw passing fits (the rack may be far from the seed); after, accepted fits only
                self._fit_seed = float(distance)
        else:
            self.acquired = True
            self.range, self.bias, self.y = distance, bias, self.edge_y - edge
        if ONE_CLOSEOUT:
            self.rack_seen = obs.frame_s     # the rack is seen (stance check) even when the fit is not used
        if ONE_CLOSEOUT and not self._co_fit['ok']:
            return                          # review finding 8: a gate-rejected fit moves neither the heading nor last_seen
        if getattr(self, '_sw_bias_pending', None) is not None:
            self._sw_bias_collect(bias)     # TRIM_SIDEWAYS_HANDOVER: destination samples for the bias reference
        self.bias = bias
        self.last_seen = obs.frame_s
        self.info.update(range_m=distance, lateral_m=float(self.y), heading_bias_rad=bias, frame_s=obs.frame_s)

    def _sw_bias_collect(self, bias):
        """TRIM_SIDEWAYS_HANDOVER: the first accepted destination fits give the destination bias samples. When enough are
        in, choose the reference (sideways.choose_bias_reference: the source value if it agrees within 1 deg, else the
        destination median) and log both values. Until then no reference is set."""
        from . import sideways as _sw
        st = self._sw_bias_pending
        if np.isfinite(float(bias)):
            st['samples'].append(float(bias))
        if len(st['samples']) >= _sw.DEST_BIAS_SAMPLES:
            rec = _sw.choose_bias_reference(st['src'], st['samples'])
            # kept apart from _co_bias_ref: the close-out walk start overwrites that with its own segment median (logged only)
            self._sw_bias_ref = rec['chosen']
            self.retry_log.append(dict(t=round(float(self.t), 3), event='sideways bias ref', **rec))
            self._sw_bias_pending = None

    def _sweep_best(self, obs, passes, near=None):
        """dev/nav3 (NAV3_DEST_REACQUIRE): over all candidate ranges, the passing fit with the most front points.

        The first-fit sweep takes the first candidate that yields any fit. On held-out 3220-3299 that was a false
        fit on the robot's own right hand (351-495 points at 0.27 m), while the rack (about 2,600 points at
        1.13 m) sat later in the sweep. Sensor-only: the same depth frame and gates as before.
        """
        best = None
        for cand in ACQUIRE_RANGES:
            if near is not None and not (near[0] <= cand <= near[1]):
                continue
            h = rack_front_gap(self.m, self.d, obs.depth, float(cand), self.bias, noise_spec=self.noise_spec)
            if h is not None and passes(h) and (best is None or h[3] > best[3]):
                best = h
        return best


class MissionSkill(LocoSkill):
    """LocoSkill with one added primitive: walk forward while holding an IMU heading (in the odometry frame)."""

    LOG = None      # diagnostic only (NAV_SETTLE_LOG): per-block settle criteria, set by Mission
    TURN_FIX_BAND = None   # phase 4 (opt-in --turn-fix): rad. None = unchanged. Turn heading error in [YAW_TOL, band) uses the minimum step.
    TURN_HANDOVER = None   # phase 4 variant B (opt-in --turn-handover): rad. Move phase hands a turn to settle inside this band.
    TURN_OFFSET = None     # phase 4 candidate (opt-in --turn-offset): rad, aim turns this far beyond the requested angle.

    def _odometry(self, joints):
        # TRIM_LEG_ODOMETRY=1 (default off): lowest-ankle stance with the pelvis motion carried at each switch (leg_odometry).
        if _legodo.enabled():
            _legodo.update(self, joints)
            return
        super()._odometry(joints)

    def turn_in_place(self, angle):
        if self.TURN_OFFSET is not None and angle:
            angle = float(angle) + float(np.sign(angle)) * self.TURN_OFFSET
        super().turn_in_place(angle)
    y_vis_last = None   # round 11: (visual y, time) of the last gap-edge fit during a target-range back-walk

    def _stop_check(self, gyro, rates):
        """Round 11 settle criterion for walks and step backs (turns keep their heading-only settle).

        The LocoSkill test needs gyro norm < SETTLE_GYRO and leg rates < SETTLE_RATE in every block for SETTLE_HOLD.
        SONIC stand sway after a walk puts one block over the threshold every few blocks, and each miss resets the
        hold (round 10e: the flags were true in about half of the settle blocks, never 25 in a row for seeds 2 and 4).
        Here the same two thresholds apply to the mean over the trailing 0.5 s (25 blocks); the hold then counts
        consecutive True flags as before.
        """
        gn = float(np.linalg.norm(gyro[-1]))
        rm = float(np.max(np.abs(rates[:12])))
        buf = self.prim.setdefault('settle_buf', [])
        buf.append((gn, rm))
        del buf[:-25]
        still = len(buf) == 25 and float(np.mean([b[0] for b in buf])) < SETTLE_GYRO \
            and float(np.mean([b[1] for b in buf])) < SETTLE_RATE
        if MissionSkill.LOG is not None:
            MissionSkill.LOG.append([round(self.t, 3), self.prim['kind'], round(gn, 4), round(rm, 4), bool(still)])
        return bool(still)

    def _settle_timeout(self):
        """Round 13: walk and step-back settles get MISSION_SETTLE_TIMEOUT_S (seed 5045 converged at about 2.7 s after the
        walk stopped, past the 3.0 s LocoSkill limit). Turns keep the LocoSkill limit."""
        if self.prim['kind'] == 'turn':
            return super()._settle_timeout()
        return MISSION_SETTLE_TIMEOUT_S

    def block(self, joints, rates, gyro, accel, t_end, override=None, depth=None):
        """LocoSkill.block calls _visual only during a back-walk; the destination-rack camera fit runs here during the
        sideways leg and its stands (TRIM_SIDEWAYS_HANDOVER only). Otherwise unchanged. The fit runs BEFORE super().block,
        so its attitude and odometry lateral are the previous block's (one 20 ms block old); the pelvis height is zero and the joints are this block's."""
        from . import sideways as _sw
        if depth is not None and _sw.handover_enabled() and (self.prim is None or self.prim['kind'] == 'lat_hold'):
            self._sw_camera(joints, depth)
        return super().block(joints, rates, gyro, accel, t_end, override=override, depth=depth)

    def _rack_fit_at(self, joints, depth):
        """Post-leg stage (TRIM_TRANSIT_POST_LEG): the destination-rack fit at this pose, as _sw_camera sets it up (pelvis
        height zero, attitude of the previous block, current joints, odometry range seed). (range, lateral) or None.
        No sideways refusal rule here: the stage decides with its own rest and reach checks."""
        f = self._rack_fit_full(joints, depth)
        return None if f is None else (f[0], f[1])

    def _rack_fit_full(self, joints, depth):
        """As _rack_fit_at, with the rack-front yaw: the pelvis heading plus the fit's heading correction (the same term
        DestApproach adds). Returns (range, lateral, yaw_rad) or None."""
        from . import sideways as _sw
        self.vd.qpos[:] = 0.
        self.vd.qpos[2] = 0.
        self.vd.qpos[3:7] = self.quat
        self.vd.qpos[7:] = joints
        hit = rack_front_gap(self.m, self.vd, depth, -float(self.p[0]), float(self.last_bias), noise_spec=self.noise_spec)
        if hit is None:
            return None
        if abs(float(hit[1])) >= 0.100:
            return None            # the correction is at the edge of the search window (search_rad 0.105): not trusted
        cam = float(_sw.camera_lateral(hit[2]))
        if _sw.fit_refusal(cam, self.p[1]) is not None:
            return None            # the source rack or an alias (odometry lateral above 0.60 m): not a dock fit
        return float(hit[0]), cam, float(self.heading) + float(hit[1])

    def _sw_camera(self, joints, depth):
        """TRIM_SIDEWAYS_HANDOVER: the destination-rack fit during the sideways leg (stop by camera) and in the stands
        (correction). Refused fits (sideways.fit_refusal) never count. Evaluation truth is not used.
        The view pose is set as DestApproach does: pelvis height zero, attitude from the previous block, current joints."""
        from . import sideways as _sw
        p = self.prim
        self.vd.qpos[:] = 0.
        self.vd.qpos[2] = 0.           # pelvis height 0, as the destination fit (DestApproach) and the offline measurement
        self.vd.qpos[3:7] = self.quat
        self.vd.qpos[7:] = joints
        seed = -float(self.p[0])          # the range start from odometry (the 0.9 default found no fit at close range)
        hit = rack_front_gap(self.m, self.vd, depth, seed, float(self.last_bias), noise_spec=self.noise_spec)
        if hit is None:
            self._sw_n_ok = 0
            self._sw_refusals = getattr(self, '_sw_refusals', []) + ['no fit']     # logged: a fallback to odometry
        else:
            cam = _sw.camera_lateral(hit[2])
            refusal = _sw.fit_refusal(cam, self.p[1])
            if refusal is None:
                self._sw_n_ok = getattr(self, '_sw_n_ok', 0) + 1
                self._sw_cam = cam
                if p is None:
                    self._sw_cam_list = getattr(self, '_sw_cam_list', []) + [cam]    # stand fits for the correction
            else:
                self._sw_n_ok = 0
                self._sw_refusals = getattr(self, '_sw_refusals', []) + [refusal]
        if p is not None:
            p['cam_n'] = getattr(self, '_sw_n_ok', 0)
            p['cam_lat'] = getattr(self, '_sw_cam', None)

    def _visual(self, joints, depth):
        """LocoSkill range fit, plus (round 11) the gap-edge lateral fit for a target-range back-walk."""
        super()._visual(joints, depth)
        p = self.prim
        if p is None or p['kind'] != 'vis_back' or 'target_range' not in p or depth is None:
            return
        hit = rack_front_gap(self.m, self.vd, depth, self.last_range, self.last_bias, hi=AISLE_HI, min_group_m=AISLE_MIN_GROUP_M,
                              noise_spec=self.noise_spec)
        if hit is not None:
            y_new = float(p['src_edge'] - hit[2])          # world y of the robot (estimate frame, heading near 0)
            fresh = 'y_vis' in p and self.t - p['y_t'] < .3
            if not fresh or abs(y_new - p['y_vis']) <= .06:    # jump gate: reject a lateral fit more than 0.06 m from the last
                p['y_vis'] = y_new
                p['y_t'] = self.t
                self.y_vis_last = (y_new, self.t)

    def lat_hold(self, speed, seconds, y_stop, range_floor=None):
        """Timed sideways walk (body frame: +speed = body left), yaw held at the start yaw, development (sideways.py).
        Default (flags off): ends after `seconds` or when odometry y reaches y_stop, never past it.
        TRIM_SIDEWAYS_DIST=1: the stop is y_stop minus the coasting distance, and `seconds` is only a safety timer
        (1.5 x the expected duration). The start yaw is also the stand's heading reference (network.heading_hold).
        range_floor (TRIM_TRANSIT_NOBACK): an additional stop when the odometry range (-x) falls below it."""
        from . import sideways as _sw
        rf = {} if range_floor is None else {'range_floor': float(range_floor)}
        if _sw.dist_enabled():
            coast = _sw.coast_m()
            self._begin('lat_hold', speed=float(speed), seconds=_sw.safety_timer_s(self.p[1], y_stop),
                        y_stop=_sw.stop_y(float(y_stop), float(speed), coast), dist=True, coast=coast, y_target=float(y_stop), **rf)
            if HEADING0:
                self.prim.update(heading_zero=True)
            self.network.heading_hold = None       # a previous leg's reference must not act during this walk
            self.lat_stop_cause = None
            self._sw_n_ok, self._sw_cam, self._sw_cam_list = 0, None, []   # camera state belongs to this leg
            self._sw_refusals = []
            return
        self._begin('lat_hold', speed=float(speed), seconds=float(seconds), y_stop=float(y_stop), **rf)
        if HEADING0:
            self.prim.update(heading_zero=True)

    def _range_avg(self, p, r):
        """Stride-averaged odometry range over RANGE_AVG_S; None until the window is full."""
        hist = p['hist']
        hist.append((self.t, r))
        while hist and self.t - hist[0][0] > RANGE_AVG_S:
            hist.pop(0)
        if self.t - p['t0'] < RANGE_AVG_S:
            return None
        return float(np.mean([v for _, v in hist]))

    def range_regain(self, target, seconds):
        """Backward walk on the odometry range until its stride average reaches target (continuation after a floor stop)."""
        self.network.heading_hold = None       # the previous leg's heading reference must not act during the back-walk
        self._begin('range_regain', target=float(target), seconds=float(seconds), hist=[])

    def walk_hold(self, distance, heading, speed=None):
        """speed None keeps WALK_SPEED (the characterised default)."""
        self._begin('walk_hold', distance=float(distance), heading=float(heading),
                    speed=WALK_SPEED if speed is None else float(speed))

    def _twist(self):
        p = self.prim
        if self.TURN_FIX_BAND is not None and p is not None and p['kind'] == 'turn' and self.mode == 'moving':
            # Deadband fix: the planner ignores yaw commands near the tolerance edge, so a small PI twist stalls the
            # turn at 0.05-0.07 rad until the watchdog. The minimum step from the settle phase carries it through.
            err = p['target'] - self.yaw_u
            if YAW_TOL <= abs(err) < self.TURN_FIX_BAND:
                return np.array([0., 0., np.sign(err) * .2])
        if self.TURN_HANDOVER is not None and p is not None and p['kind'] == 'turn' and self.mode == 'moving':
            # Variant B: zero twist once inside the handover band, so the move phase ends and settle takes over.
            if abs(p['target'] - self.yaw_u) < self.TURN_HANDOVER:
                return np.zeros(3)
        p = self.prim
        if p['kind'] == 'vis_back' and 'target_range' in p:
            # Round 11: stop when the head-depth range (rack_front, visual) reaches the target; waits for a fit.
            if p['r'] is None:
                return np.zeros(3)
            if p['r'] >= p['target_range'] - VIS_LEAD:
                return np.zeros(3)
            # Heading hold on the IMU heading at the start of the back-walk: an unheld back-walk drifted 0.2 rad (seed 1).
            err = wrap(p['yaw_hold'] - self.yaw_u)
            # Lateral servo on the visual gap edge to the aisle start y (DestApproach gains and clip).
            vy = 0.
            if 'y_vis' in p and self.t - p['y_t'] < .3:
                vy = float(np.clip(1.35 * (START[1] - p['y_vis']), -.135, .135))
            return np.array([-BACK_SPEED, vy, np.clip(1.2 * err, -.3, .3)])
        if p['kind'] == 'lat_hold':
            lat = self.p[1]
            if p.get('dist') and _sw_handover_on():
                from . import sideways as _sw
                lat = _sw.stop_lateral(p.get('cam_n', 0), self.p[1], p.get('cam_lat'))   # camera once 3 fits are accepted
            # TRIM_TRANSIT_NOBACK: the policy's own odometry range (-x) below the floor is an additional stop (policy input only)
            floor_hit = p.get('range_floor') is not None and -self.p[0] < p['range_floor']
            timer_hit = self.t - p['t0'] >= p['seconds']
            if not p.get('stopped') and (timer_hit or floor_hit or (lat - p['y_stop']) * np.sign(p['speed']) >= 0):
                # latched stop: the zero twist lets block() enter settling (a nonzero brake yaw never settles)
                p['stopped'] = True
                p['stop_cause'] = 'range_floor' if floor_hit else ('timer' if timer_hit else 'distance')   # the floor wins a tie (continuation and correction checks)
                if floor_hit:
                    p['cause'] = 'hard'              # floor cause of the continuation rule (TRIM_TRANSIT_CONTINUE)
                    p['cause_t'] = float(self.t - p['t0'])
                self.events.append((round(self.t, 3), 'lat_stop_' + p['stop_cause']))
                self.lat_stop_cause = p['stop_cause']
                if p.get('dist'):
                    # the leg's yaw0 is the held reference for braking and the stand (set at the stop, not during the walk)
                    self.network.heading_hold = 0.0 if p.get('heading_zero') else float(p['yaw0'])   # the reference the walk steered to
            if p.get('stopped'):
                return np.zeros(3)
            yaw_ref = 0. if p.get('heading_zero') else p['yaw0']
            err = wrap(yaw_ref - self.yaw_u)
            return np.array([0., p['speed'], np.clip(1.2 * err, -.3, .3)])
        if p['kind'] == 'range_regain':
            r = -float(self.p[0])
            avg = self._range_avg(p, r)
            if avg is not None and avg >= p['target']:
                return np.zeros(3)
            return np.array([-CONT_REGAIN_VX, 0., np.clip(1.2 * wrap(p['yaw_u0'] - self.yaw_u), -.3, .3)])
        if p['kind'] == 'walk_hold':
            travelled = float((self.p - p['p0']) @ self._fwd())
            if travelled >= p['distance'] - FORWARD_LEAD:
                return np.zeros(3)
            err = wrap(p['heading'] - self.yaw_u)
            return np.array([p['speed'], 0., np.clip(1.2 * err, -.3, .3)])
        if p['kind'] == 'walk_to':
            # Round 9: LocoSkill.walk_to commands WALK_SPEED (0.20 m/s), below the gait threshold for short moves.
            delta = p['goal'] - self.p
            dist = float(np.linalg.norm(delta))
            # Round 11: stop within 0.04 m. The 0.07 m stop (LocoSkill walk_to margin) left the start correction
            # 0.07 m short (round 11g seed 3: correction 0.106 m, moved 0.07 m). A 0.02 m stop never met the gait
            # sway (round 11h seed 3: move timeout). Speed stays at MISSION_WALK_SPEED (slower stalls the gait).
            if dist < .04:
                return np.zeros(3)
            R = sonic.rotation(self.quat)[:2, :2]
            body = R.T @ delta / dist
            return np.array([*(body * MISSION_WALK_SPEED), 0.])
        return super()._twist()

    def _timeout(self):
        p = self.prim
        if p['kind'] in ('lat_hold', 'range_regain'):
            return MOVE_TIMEOUT + p['seconds']
        if p['kind'] == 'walk_hold':
            return MOVE_TIMEOUT + p['distance'] / .1
        if p['kind'] == 'walk_to':
            return MOVE_TIMEOUT + float(np.linalg.norm(p['goal'] - p['p0'])) / .1
        return super()._timeout()


def _sw_enabled():
    from . import sideways as _sw
    return _sw.enabled()


def result_entry(res, t_end, item_joints=None, stop_cause=None, refusals=None):
    """One entry of Mission.results (the skill's result plus the time). The transit fields are added only with the
    transit flag (TRIM_TRANSIT_TEST), so the flags-off record is the stock record."""
    entry = dict(kind=res['kind'], ok=res['ok'], reason=res['reason'], yaw_rad=res['yaw_rad'], forward_m=res['forward_m'],
                 duration_s=res['duration_s'], t_end=t_end)
    if _sw_enabled():
        entry.update(lateral_m=res.get('lateral_m'), joints_at_start=item_joints, stop_cause=stop_cause,
                     camera_refusals=list(refusals or []))   # refused or missing camera fits during the leg (the log of _sw_refusals)
    return entry


def _sw_handover_on():
    from . import sideways as _sw
    return _sw.handover_enabled()


class Mission:
    """Child-side state machine. Sees sensor packets only."""

    def __init__(self, root, weights, dest_slot=DEST_SLOT, crouch=False, turn_fix=None, turn_handover=None,
                 turn_offset=None, noise_aware=False, depth_average=False, point_pool=False, turn_timeout_accept=False,
                 start_tag=False, start_check_v2=False, left_roll=None):
        self.root = Path(root)
        self.left_roll = left_roll   # the held left shoulder roll the approach plans with (None = off)
        # --turn-timeout-accept (opt-in, off by default): a turn that ends in a MOVE timeout is accepted by the settle-timeout
        # rule (|residual| < TURN_ACCEPT_RAD, residual from the IMU heading estimate, never truth). Off: unchanged.
        self.turn_timeout_accept = bool(turn_timeout_accept)
        # --depth-average: start-check fallback on the per-pixel mean of the window frames. Off: no buffering, no extra work.
        self.depth_average = bool(depth_average)
        self.avg_log = [] if self.depth_average else None
        # --point-pool: start-check fallback on the pooled points of the window frames. Off: no buffering, no extra work.
        self.point_pool = bool(point_pool)
        self.pool_log = [] if self.point_pool else None
        # --start-tag (opt-in, off by default): start-check fallback on the head-RGB board of AprilTags, used only when the
        # depth fits give fewer than 3. Off: no import, no buffers, no extra work.
        # --start-check-v2 (opt-in, off by default; needs --tag-board and implies --start-tag): rack-tag arbitration of a depth
        # fit that disagrees with odometry, and a per-check fit-count log. Off: no log, no extra work.
        self.start_check_v2 = bool(start_check_v2)
        self.sc2_log = [] if self.start_check_v2 else None
        self.start_tag = bool(start_tag)
        self.tag_log = [] if self.start_tag else None
        if self.start_tag:
            from . import start_tag as tagmod
            from . import handeye
            from .vision import intrinsics as _intr
            self.tagmod = tagmod
            self.tag_det = handeye._detector()
            self.tag_K = _intr(tagmod.RGB_HW)
            self.tag_mj = None                     # allocated on first use (the model is loaded below)
        # --noise-aware: the policy's plane bands use the nominal datasheet spec. Policy-side only; no simulator flag reaches here.
        self.noise_spec = NOMINAL_NOISE if noise_aware else None
        self.weights = weights
        self.dest_slot = dest_slot
        if ONE_CONTROLLER and crouch:
            raise ValueError('TRIM_ONE_CONTROLLER does not support the crouch destination approach')
        from .approach import DOCK_HOLD
        if ONE_NEW and not ONE_CONTROLLER:
            raise ValueError('TRIM_ONE_NEW needs TRIM_ONE_CONTROLLER=1')
        if ONE_NEW and (LAT_PULSE_ON or SEQ_ON or ABOVE_ON or os.environ.get('TRIM_DEST_PULSE') == '1'
                        or os.environ.get('TRIM_DEST_PP') == '1' or os.environ.get('TRIM_DEST_TWF') == '1'
                        or os.environ.get('TRIM_DOCK_REAPPROACH') == '1' or float(os.environ.get('TRIM_DEST_LAT_FLOOR', '0') or 0) > 0
                        or float(os.environ.get('TRIM_DEST_BRAKE_LAT_FLOOR', '0') or 0) > 0
                        or os.environ.get('TRIM_DEST_BRAKE_LEAD') or os.environ.get('TRIM_DOCK_STEER') == '1'
                        or os.environ.get('TRIM_DEST_STATION') == '1' or os.environ.get('TRIM_DEST_RANGE_BACK') == '1'
                        or os.environ.get('TRIM_DEST_RETRIES') or os.environ.get('TRIM_DEST_WINDOW_BAND') == '1'):
            raise ValueError('TRIM_ONE_NEW is not reconciled with TRIM_DEST_LAT_PULSE, TRIM_DOCK_SEQ, TRIM_DOCK_ABOVE_THRESHOLD, TRIM_DEST_PULSE, TRIM_DEST_PP, TRIM_DEST_TWF, TRIM_DOCK_REAPPROACH or the lateral floors')
        if ONE_NEW and not (.22 <= float(os.environ.get('TRIM_DEST_CREEP_VX', ONE_CREEP_VX) or ONE_CREEP_VX) <= .5):
            raise ValueError('TRIM_ONE_NEW needs a creep speed of at least 0.22 m/s (a 0.20 command is zeroed after yaw rotation)')
        if DOCK_HOLD and not ONE_CONTROLLER:
            raise ValueError('TRIM_ONE_DOCK_HOLD needs TRIM_ONE_CONTROLLER=1')
        self.crouch = crouch                   # opt-in crouch transition (trimstack.crouch); default off
        self.m = _model(self.root)
        self.cam_mj = mj.MjData(self.m) if self.depth_average else None
        self.qa, self.va, self.limits = _joint_set(self.m)
        self.cd = mj.MjData(self.m)            # joint-state mirror, used only for the torque law
        self.goal_s13 = observe_qpos(self.root, 'S13')
        self.goal_dest = observe_qpos(self.root, dest_slot)
        self.vd = mj.MjData(self.m)
        self.src_edge = float(self.m.geom(SRC_POST).pos[1] + self.m.geom(SRC_POST).size[1])
        self.app = S13Approach(self.root, 'S13', weights, left_roll=self.left_roll)
        self.app.noise_spec = self.noise_spec
        self.dest = None
        self.dest_t0 = 0.
        self.stage = 'approach_s13'
        self.skill = None
        self.ctrl = None          # TRIM_ONE_CONTROLLER: the shared walking job (set by the first leg-2 skill)
        self.plan = []
        self.act = None
        self.results = []
        self.events = []
        self.gyro_buf = []
        self.accel_buf = []
        self.ms = 0
        self.check = None
        self.debug = [] if os.environ.get('NAV_DEBUG_LOG') else None
        self.vis_to_active = False
        self.check_corrections = 0      # round 11: visual re-check after each start correction (at most two)
        self.sc_log = [] if os.environ.get('NAV_STARTCHECK_LOG') else None   # diagnostic only; see _sc_try
        MissionSkill.LOG = [] if os.environ.get('NAV_SETTLE_LOG') else None
        MissionSkill.TURN_FIX_BAND = float(turn_fix) if turn_fix else None
        MissionSkill.TURN_HANDOVER = float(turn_handover) if turn_handover else None
        MissionSkill.TURN_OFFSET = float(turn_offset) if turn_offset else None

    # ---- utilities -----------------------------------------------------
    def _torque(self, tq, joints, rates):
        """Position target to clipped torque (the same law the harness applies to plant joints)."""
        self.cd.qpos[7:] = joints
        self.cd.qvel[6:] = rates
        tau = self.skill.job.kp * (tq - self.cd.qpos[self.qa]) - self.skill.job.kd * self.cd.qvel[self.va]
        return np.clip(tau, self.limits[:, 0], self.limits[:, 1])

    def _event(self, name):
        self.events.append((round(self.ms * .001, 3), name))
        return name

    def _new_skill(self, quat, x_rack, y_rack, range_m, bias, joints):
        """Start a LocoSkill stage seeded from the last sensor-based rack-frame pose (no truth)."""
        shared = self.ctrl if ONE_CONTROLLER else None
        skill = MissionSkill(self.root, self.weights, left_roll=getattr(self, 'left_roll', None), shared=shared)
        if ONE_CONTROLLER:
            self.ctrl = skill.job
            skill.network.heading_hold = None    # leg-3 turns follow their own heading: the dock hold ends here
        skill.noise_spec = self.noise_spec
        # Shared: the attitude is the shared SONIC data view (one gyro frame); the rack-fit bias stays in last_bias.
        skill.quat = (np.asarray(shared.data.qpos[3:7], float).copy() if shared is not None
                      else np.asarray(quat, float).copy())
        skill.heading = float(np.arctan2(sonic.rotation(skill.quat)[1, 0], sonic.rotation(skill.quat)[0, 0]))
        skill.yaw_u = skill.heading
        skill.p = np.array([x_rack, y_rack], float)
        skill.anchor = None
        skill.stance = None
        skill.last_range = float(range_m)
        skill.last_bias = float(bias)
        skill.last_joints = np.asarray(joints, float).copy()
        if shared is None:
            skill.hold_arms()                  # arms keep their current posture until the arm ramp (a shared job keeps its targets)
        self.gyro_buf, self.accel_buf = [], []  # the fit already includes samples up to handoff
        self.skill = skill
        return skill

    # ---- stage transitions ----------------------------------------------
    def _leg1_done(self, joints):
        y_rack = float(self.app.y)
        self._new_skill(self.app.imu, -float(self.app.range), y_rack, self.app.range, 0., joints)
        self.plan = [('stand', STAND_S), ('arms', ), ('vis_back', STEP_BACK_LEG1_M), ('turn', -HALF_PI),
                     ('walk_to_y', self.goal_dest[1] + ONE_LEG2_SHIFT_M, -HALF_PI), ('turn', HALF_PI)]
        self.stage = 'leg2_skill'
        return self._event('S13 dock ready')

    def _start_dest(self):
        if self.crouch:
            from .crouch import CrouchDestApproach as Dest
        else:
            Dest = DestApproach
        extra = {}
        if ONE_CONTROLLER:
            if self.crouch or self.ctrl is None:
                raise ValueError('TRIM_ONE_CONTROLLER needs the plain destination approach after a leg-2 walk')
            extra = dict(shared=self.ctrl)
        self.dest = Dest(self.root, self.dest_slot, self.weights,
                         range0=-float(self.skill.p[0]), y0=float(self.skill.p[1]), left_roll=self.left_roll, **extra)
        self.dest.noise_spec = self.noise_spec
        self.dest.debug = self.debug
        self.dest.debug_dir = os.environ.get('NAV_DEBUG_LOG')
        self.dest.d.qpos[3:7] = self.skill.quat
        self.dest_t0 = self.ms * .001
        self.stage = 'dest_approach'
        return self._event('Destination approach started')

    def _dest_odometry(self, joints, gyro):
        """Advance the policy's leg/IMU odometry (LocoSkill._odometry) during dest_approach, which otherwise does not run
        skill.block. Policy-visible inputs only: pelvis IMU gyro and encoders."""
        sk = self.skill
        # Mission.step passes one 1 kHz pelvis gyro sample per call (3,), so one integration step per tick.
        mj.mju_quatIntegrate(sk.quat, np.asarray(gyro, float).reshape(3), .001)
        sk.data.qpos[3:7] = sk.quat
        sk.data.qpos[7:] = joints
        sk._odometry(joints)
        self.dest.odo = np.array(sk.p, float)

    def _dest_done(self, joints):
        if self.crouch:
            # Opt-in: stand back up to walking height first. The dock event is recorded now (dock metric unchanged).
            ev = self._event('Destination dock ready')   # the dock happened even if the stand-up is blocked
            if self.dest.begin_stand_up():
                self.stage = 'stand_up'
                return ev
            self.stage = 'failed'
            self._event('failed stand-up')
            return 'Destination dock ready'
        self._leg3(joints)
        return self._event('Destination dock ready')

    def _leg3(self, joints):
        if ONE_CONTROLLER and float(self.dest.bias) != 0.:
            # the shared attitude is the gyro frame; the rack-fit bias is not yet carried into leg-3 absolute headings
            raise ValueError('TRIM_ONE_CONTROLLER leg 3: nonzero dock bias not supported (carry the bias first)')
        y_rack = float(self.dest.y)
        self._new_skill(self.dest.imu, -float(self.dest.range), y_rack, self.dest.range, 0., joints)
        # Round 10b: no stand and no arm ramp at the dock (the contact starts there). Step back with the arms
        # unchanged, then the mirror return: +y to the aisle y, -x to the start x (forward walks only), yaw 0.
        self.plan = [('stand', STAND_S), ('step_back_odo', STEP_BACK_LEG3_M), ('turn', HALF_PI),
                     ('walk_to_y', START[1], HALF_PI, 0.), ('turn', -HALF_PI), ('aisle_fit', ),
                     ('vis_to', -float(START[0])), ('check', )]
        self.stage = 'leg3_skill'

    def _ctrl_log_row(self, t):
        # the network of the current stage: the destination's only while it is the live one
        net = None
        if self.dest is not None and self.stage in ('dest_approach', 'docked', 'stand_up'):
            net = self.dest.network
        elif self.skill is not None:
            net = self.skill.network
        if net is None:
            return
        flush = self.ms % 5000 == 0 or getattr(self, '_ctrl_stage', None) != self.stage
        self._ctrl_stage = self.stage
        lr = getattr(net, 'last_request', None) or {}
        ref = net.reference
        ryaw = None
        if ref is not None and len(ref):
            R = sonic.rotation(ref[min(int(net.age * 30), len(ref) - 1), 3:7])
            ryaw = float(np.arctan2(R[1, 0], R[0, 0]))
        tw = lr.get('twist') or [0., 0., 0.]
        self.ctrl_rows = getattr(self, 'ctrl_rows', [])
        self.ctrl_rows.append(dict(t=round(float(t), 3), stage=self.stage, facing=lr.get('facing'), vx=tw[0], vy=tw[1], wz=tw[2], mode=lr.get('mode'),
                                   speed=lr.get('speed'), replanned=lr.get('replanned'), ref_yaw=ryaw,
                                   plans=net.plans, age=round(float(net.age), 3)))
        if flush:
            try:
                with open(ONE_LOG_PATH, 'w') as f:
                    json.dump(dict(rows=self.ctrl_rows), f, default=str)
            except OSError:
                pass                       # diagnostic only: a failed write never stops the control step

    # ---- per-millisecond step -------------------------------------------
    # TRIM_PART_MONITOR (default off): policy-side part-loss monitor (trimstack/part_monitor.py), called by carry.tick
    # after the FINAL hand command of the tick is set (the carry overwrites the hand slots). Armed at the first call (the
    # first carry tick that reaches nav.step: the carry posture phase, about 1.5 s, returns before it and is NOT monitored);
    # the reference is the first REF_S seconds of those calls; the monitor acts only in the walk stages. The reference is the carry posture, so it is not used during the insertion (re-reference first).
    _pm_t0 = None
    _pm = None
    _pm_q = None
    _pm_tau = None
    _pm_no_grip = False
    part_reason = None
    _pre_stand_done = False
    PM_STAGES = ('approach_s13', 'leg2_skill', 'dest_approach', 'post_leg')   # post_leg: the part monitor covers the post-leg stage too; the chain uses pm_cont
    docked_hold = False        # set by TransferMission.start (TRIM_INSERT_CONT with TRIM_TRANSIT_POST_LEG)
    pm_cont = False            # set by the carry while a continuation runs: the part monitor runs through it (review M5)

    def part_watch(self, t, joints, tau):
        """TRIM_PART_MONITOR: arm at the first call, alarm on the frozen rule, stop the mission with reason 'part lost'."""
        if not _pmon.enabled():
            return
        if self._pm_t0 is None:
            self._pm_t0 = float(t)
            self._pm_q, self._pm_tau = [], []
        q = np.asarray(joints, float)[list(_pmon.ENCODER_COLS)]
        tc = np.asarray(tau, float)[list(_pmon.TORQUE_COLS)]
        if self._pm is None and not self._pm_no_grip:
            if float(t) - self._pm_t0 < _pmon.REF_S:
                self._pm_q.append(q)
                self._pm_tau.append(tc)
                return
            self._pm = _pmon.from_window(np.array(self._pm_q), np.array(self._pm_tau)) if self._pm_q else None
            self._pm_q = self._pm_tau = None
            if self._pm is None:
                self._pm_no_grip = True
                self._event('part monitor: no grip in the reference window')
            else:
                self._event('part monitor armed')
            return
        if self._pm is None or (self.stage not in self.PM_STAGES and not self.pm_cont):
            return
        st = self._pm.update(t, q, tc)
        if st == 'alarm':
            self.part_alarm = dict(self._pm.alarm)
            self.part_reason = 'part lost at %.3f s (part monitor: %s)' % (self._pm.alarm['t'], self._pm.alarm['reason'])
            self.stage = 'failed'          # carry._place_reason stops the run with part_reason
            self._event('part lost (monitor alarm)')

    def step(self, t, joints, rates, gyro, accel, depth, frame_s, rgb=None):
        self.ms = int(round(t * 1000))
        if ONE_LOG_PATH is not None and self.ms % 20 == 0:
            self._ctrl_log_row(t)
        self.gyro_buf = (self.gyro_buf + [np.asarray(gyro, float)])[-20:]
        self.accel_buf = (self.accel_buf + [np.asarray(accel, float)])[-20:]
        status = dict(stage=self.stage, event=None, fail=False, done=False, reason='')
        if self.stage == 'approach_s13':
            tau, _, _, reason, info = self.app.tick(Sample(t, joints.copy(), rates.copy(), gyro.copy(),
                                                          accel.copy(), None, depth, frame_s))
            if self.app.ready:
                status['event'] = self._leg1_done(joints)
            elif reason:
                status.update(fail=True, reason='S13 approach: ' + str(reason))
                status['event'] = self._event('failed S13 approach')
                self.stage = 'failed'
            return tau, status
        if self.stage == 'stand_up':
            tl = t - self.dest_t0
            tau, _, _, reason, info = self.dest.tick(Sample(tl, joints.copy(), rates.copy(), gyro.copy(),
                                                          accel.copy(), None, None, None))
            if reason:
                status.update(fail=True, reason='Stand-up: ' + str(reason))
                status['event'] = self._event('failed stand-up')
                self.stage = 'failed'
            elif self.dest.stood:
                self._leg3(joints)
            return tau, status
        if self.stage == 'docked' and ONE_CONTROLLER and self.dest is not None:
            # TRIM_ONE_CONTROLLER: the dock hold is the shared SONIC instance (zero twist, heading hold), never zeros.
            tau, _, _, reason, info = self.dest.tick(Sample(t - self.dest_t0, joints.copy(), rates.copy(), gyro.copy(),
                                                          accel.copy(), None, None, None))
            if reason:
                status.update(fail=True, reason='Docked hold: ' + str(reason))
            return np.asarray(tau, float), status
        if self.stage == 'dest_approach':
            tl = t - self.dest_t0
            fs = tl if depth is not None else None
            if os.environ.get('TRIM_DEST_ODO', '0') == '1':
                self._dest_odometry(joints, gyro)                # leg/IMU odometry advanced per dest tick (experiment)
            tau, _, _, reason, info = self.dest.tick(Sample(tl, joints.copy(), rates.copy(), gyro.copy(),
                                                          accel.copy(), None, depth, fs))
            if self.dest.ready:
                status['event'] = self._dest_done(joints)
                if self.stage == 'failed':
                    status.update(fail=True, reason='Stand-up: ' + str(self.dest.reason))
            elif reason:
                status.update(fail=True, reason='Destination approach: ' + str(reason))
                status['event'] = self._event('failed destination approach')
                self.stage = 'failed'
            return tau, status
        if self.stage in ('leg2_skill', 'leg3_skill', 'stand_test', 'post_leg') or (self.stage == 'docked' and self.docked_hold):   # stand_test: carry stand experiment (TRIM_CARRY_STAND_TEST); post_leg: TRIM_TRANSIT_POST_LEG; docked: chain hold only
            return self._skill_step(t, joints, rates, depth, status, rgb)
        status.update(done=self.stage == 'done', fail=self.stage == 'failed')
        return np.zeros(43), status

    def takeover_refusal(self, t):
        """The chain's take-over check (docked, before the continuation takes over): the newest rack fit against the
        UNSHRUNK box. None inside; otherwise the reason with the box hash. A missing or stale fit refuses."""
        pl = getattr(self, '_pl', None)
        if pl is None or pl.box is None:
            return 'no docking box at take-over'
        f = getattr(self, 'docked_fit', None)
        t_dec = pl.log[-1]['t_handover'] if pl.log else None
        if f is None or t_dec is None or f[0] <= t_dec or float(t) - f[0] > 0.2:
            return 'at take-over: no rack fit newer than the dock decision (%s) and within 0.2 s (newest %s)' % (
                t_dec, None if f is None else round(f[0], 3))
        return pl.recheck_takeover(f[1], f[2], f[3])

    def _skill_step(self, t, joints, rates, depth, status, rgb=None):
        skill = self.skill
        if self.stage == 'docked' and self.docked_hold and depth is not None:
            f3 = skill._rack_fit_full(joints, depth)      # keeps the newest rack fit for the take-over check
            if f3 is not None:
                self.docked_fit = (float(t),) + tuple(f3)
        pool_take = self.point_pool and self.check is not None and depth is not None and self.check.get('mode') != 'aisle'
        if self.check is not None and depth is not None:
            view = self._pelvis_view(joints)
            frame = None if self.sc_log is None else dict(
                t=round(float(t), 4), ms=self.ms, mode=self.check.get('mode'), odo_x=float(skill.p[0]), odo_y=float(skill.p[1]),
                odo_heading=float(skill.heading), seed_range=float(skill.last_range), bias_seed=float(skill.last_bias),
                n_depth_valid=int(np.count_nonzero((depth > .15) & (depth < 3.))), attempts=[])
            if self.check.get('mode') == 'aisle':
                # Aisle: range and plane heading from rack_front (yaw correction); the gap edge only when it exists.
                raw = self._sc_try(frame, rack_front, self.m, view, depth, skill.last_range, skill.last_bias, noise_spec=skill.noise_spec)
                if raw is None:
                    for cand in ACQUIRE_RANGES:
                        raw = self._sc_try(frame, rack_front, self.m, view, depth, float(cand), skill.last_bias, noise_spec=skill.noise_spec)
                        if raw is not None:
                            break
                if raw is None:
                    self.check['fits'].append(None)
                else:
                    skill.last_range = float(raw[0])
                    gap = self._sc_try(frame, rack_front_gap, self.m, view, depth, float(raw[0]), float(raw[1]), hi=AISLE_HI,
                                       min_group_m=AISLE_MIN_GROUP_M, noise_spec=skill.noise_spec)
                    self.check['fits'].append((float(raw[0]), float(raw[1]), None if gap is None else float(gap[2])))
            else:
                hit = self._sc_try(frame, rack_front_gap, self.m, view, depth, skill.last_range, skill.last_bias, noise_spec=skill.noise_spec)
                if hit is None:
                    # Round 11: acquisition sweep over candidate ranges when the odometry seed misses (sensor-only, as DestApproach).
                    for cand in ACQUIRE_RANGES:
                        hit = self._sc_try(frame, rack_front_gap, self.m, view, depth, float(cand), skill.last_bias, noise_spec=skill.noise_spec)
                        if hit is not None:
                            break
                if hit is not None:
                    skill.last_range = float(hit[0])
                self.check['fits'].append(None if hit is None else (hit[0], hit[1], hit[2]))
            if self.depth_average and self.check.get('mode') != 'aisle':
                self.check.setdefault('frames', []).append(self._window_frame(view, depth, skill))
            if frame is not None:
                frame['fit'] = self.check['fits'][-1] if self.check['fits'] else None
                frame['fit'] = None if frame['fit'] is None else [float(v) for v in frame['fit'] if v is not None]
                self.sc_log.append(frame)
        if self.start_tag and self.check is not None and rgb is not None and self.check.get('mode') != 'aisle':
            est = self._tag_sample(rgb, joints)
            self.check.setdefault('tags', []).append(est)
            self.tag_log.append([round(float(t), 4), None if est is None else [float(v) for v in est]])
        if self.ms % 20 == 0 and self.ms > 0:
            *_, fallen = skill.block(joints, rates, np.asarray(self.gyro_buf, float),
                                     np.asarray(self.accel_buf, float), round(t, 6), depth=depth)
            if fallen:
                self.stage = 'failed'
                status.update(fail=True, reason='fall (sensor tilt)')
                status['event'] = self._event('failed fall')
                return np.zeros(43), status
            if pool_take and self.check is not None:
                # --point-pool: the pose is taken after this block's gyro and leg odometry, so it is at the depth frame's time.
                self.check.setdefault('pool', []).append(self._pool_frame(depth, joints, skill))
            self._pl_in = (t, rates, self.gyro_buf[-1] if self.gyro_buf else np.zeros(3), depth)   # post-leg inputs (TRIM_TRANSIT_POST_LEG)
            self._advance(status, joints)
            if self.stage in ('failed', 'done'):
                status.update(done=self.stage == 'done', fail=self.stage == 'failed')
                if status['event'] is None:
                    status['event'] = self.events[-1][1]
                return np.zeros(43), status
        return self._torque(skill.job.targetq.copy(), joints, rates), status

    def _tag_sample(self, rgb, joints):
        """--start-tag: pelvis (x, y, yaw) from one head-RGB frame, or None. The camera is body-relative: the gyro attitude
        with its heading removed, the policy height and the encoders. Only the layout's tag IDs are used."""
        skill = self.skill
        h = -float(skill.heading) / 2.
        q = np.zeros(4)
        mj.mju_mulQuat(q, np.array([np.cos(h), 0., 0., np.sin(h)]), np.asarray(skill.quat, float))
        if self.tag_mj is None:
            self.tag_mj = mj.MjData(self.m)
        d = self.tag_mj
        d.qpos[:] = 0.
        d.qpos[2] = skill.height
        d.qpos[3:7] = q
        d.qpos[7:] = joints
        mj.mj_kinematics(self.m, d)
        mj.mj_camlight(self.m, d)
        cam = d.cam('g1_head_rgb')
        hit = self.tagmod.estimate_body_pose(rgb, self.tag_K, cam.xmat, cam.xpos, self.tagmod.LAYOUT, detector=self.tag_det)
        if hit is None:
            return None
        x, y, yaw = self.tagmod.pose_xy_yaw(hit[0])
        return (x, y, yaw, hit[1], hit[2])

    @staticmethod
    def _tag_fit(tags):
        """--start-tag: medians over at least 3 frames with a board detection, or None."""
        hits = [h for h in tags if h is not None]
        if len(hits) < 3:
            return None
        return (float(np.median([h[0] for h in hits])), float(np.median([h[1] for h in hits])),
                float(np.median([h[2] for h in hits])), len(hits))

    def _window_frame(self, view, depth, skill):
        """--depth-average: one start-check frame. The head-camera pose uses the odometry position, height and attitude
        (policy state) with the joint encoders; view is the pelvis-frame qpos used by the fits."""
        q = np.array(view.qpos, float)
        q[:2] = skill.p
        self.cam_mj.qpos[:] = q
        mj.mj_kinematics(self.m, self.cam_mj)
        mj.mj_camlight(self.m, self.cam_mj)      # camera poses are set by mj_camlight, as in unloaded_dock.rack_front
        cam = self.cam_mj.cam('g1_head_rgb')
        return dict(depth=np.array(depth, copy=True), q_pelvis=np.array(view.qpos, float),
                    cam_xpos=np.array(cam.xpos, float), cam_xmat=np.array(cam.xmat, float).reshape(3, 3))

    def _pool_frame(self, depth, joints, skill):
        """--point-pool: one start-check frame. Keeps the depth, the pelvis-frame qpos used by rack_front (attitude from
        skill.quat, height, encoders) and the odometry xy skill.p at the same time. Policy-visible state only."""
        view = self._pelvis_view(joints)
        return dict(depth=np.array(depth, copy=True), q=np.array(view.qpos, float), p=np.array(skill.p, float))

    def _pooled_fit(self, frames):
        """--point-pool: one start-check fit on all window points, moved into the last frame's pelvis frame.

        rack_front projects each frame's depth through the encoder FK with the odometry attitude, so its points are in the
        odometry axes relative to the pelvis xy. The only frame-to-frame motion left is the pelvis xy from odometry, so
        each frame is shifted by (skill.p_i - skill.p_last). No rotation and no sway gate. Every point keeps its observed
        depth for the plane bands. The fit is the unchanged rack_front_gap, with its thresholds and the same seed sweep.
        """
        log = dict(n_frames=len(frames), gate='none')
        self.pool_log.append(log)
        if len(frames) < POOL_FRAMES_MIN:
            log['gate'] = 'too few frames'
            return None
        ref = frames[-1]
        drift = max(float(np.hypot(*(f['p'] - ref['p']))) for f in frames)
        log.update(pelvis_xy_spread_m=round(drift, 5))
        P_all, z_all = [], []
        for f in frames:
            self.vd.qpos[:] = f['q']
            mj.mj_kinematics(self.m, self.vd)
            mj.mj_camlight(self.m, self.vd)
            camera = self.vd.cam('g1_head_rgb')
            K = intrinsics(f['depth'].shape)
            v, u = np.nonzero((f['depth'] > .15) & (f['depth'] < 3.))
            z = f['depth'][v, u]
            P = np.column_stack(((u - K[0, 2]) * z / K[0, 0], (K[1, 2] - v) * z / K[1, 1], -z))
            P = P @ camera.xmat.reshape(3, 3).T + camera.xpos
            P[:, :2] += f['p'] - ref['p']          # odometry xy of this frame relative to the reference frame
            P_all.append(P)
            z_all.append(z)
        P_all = np.concatenate(P_all)
        z_all = np.concatenate(z_all)
        log.update(n_points=int(len(z_all)))
        self.vd.qpos[:] = ref['q']
        seeds = [self.skill.last_range] + [float(c) for c in ACQUIRE_RANGES]
        for seed in seeds:
            hit = rack_front_gap(self.m, self.vd, ref['depth'], float(seed), self.skill.last_bias,
                                 noise_spec=self.skill.noise_spec, pooled=(P_all, z_all))
            if hit is not None:
                log.update(gate='ok', seed_range=round(float(seed), 3), range=round(float(hit[0]), 4),
                           bias=round(float(hit[1]), 5), edge=round(float(hit[2]), 4))
                return float(hit[0]), float(hit[1]), float(hit[2])
        log['gate'] = 'fit'
        return None

    def _averaged_fit(self, frames):
        """--depth-average: one start-check fit on the per-pixel mean depth of the window frames. Policy-visible inputs only.

        Returns (range, heading, edge) or None. Gate: the head-camera pose stays within AVG_SWAY_M and AVG_SWAY_RAD of the
        first frame. A pixel is averaged only when AVG_VALID_FRAC of the frames have a valid depth there. The fit and its
        thresholds are the per-frame ones (rack_front, gap_edge), with the same seed and acquisition sweep.
        """
        log = dict(n_frames=len(frames), gate='none')
        self.avg_log.append(log)
        if len(frames) < AVG_FRAMES_MIN:
            log['gate'] = 'too few frames'
            return None
        p0, R0 = frames[0]['cam_xpos'], frames[0]['cam_xmat']
        drift = max(float(np.linalg.norm(f['cam_xpos'] - p0)) for f in frames)
        rot = max(float(np.arccos(np.clip((np.trace(R0.T @ f['cam_xmat']) - 1.) / 2., -1., 1.))) for f in frames)
        log.update(cam_drift_m=round(drift, 5), cam_rot_deg=round(float(np.degrees(rot)), 4))
        if drift > AVG_SWAY_M or rot > AVG_SWAY_RAD:
            log['gate'] = 'sway'
            return None
        stack = np.stack([f['depth'] for f in frames]).astype(np.float64)
        valid = (stack > .15) & (stack < 3.)
        cnt = valid.sum(axis=0)
        need = int(np.ceil(AVG_VALID_FRAC * len(frames)))
        mean = np.where(valid, stack, 0.).sum(axis=0) / np.maximum(cnt, 1)
        avg = np.where(cnt >= need, mean, 0.).astype(np.float32)
        log['valid_px'] = int(np.count_nonzero(cnt >= need))
        self.vd.qpos[:] = frames[-1]['q_pelvis']
        seeds = [self.skill.last_range] + [float(c) for c in ACQUIRE_RANGES]
        for seed in seeds:
            hit = rack_front_gap(self.m, self.vd, avg, float(seed), self.skill.last_bias, noise_spec=self.skill.noise_spec)
            if hit is not None:
                log.update(gate='ok', seed_range=round(float(seed), 3), range=round(float(hit[0]), 4),
                           bias=round(float(hit[1]), 5), edge=round(float(hit[2]), 4))
                return float(hit[0]), float(hit[1]), float(hit[2])
        log['gate'] = 'fit'
        return None

    def _sc_try(self, frame, call, *args, **kw):
        """Start-check diagnostic: the same pure fit call, with a trace dict when NAV_STARTCHECK_LOG is set. No effect on values."""
        if frame is None:
            return call(*args, **kw)
        att = {}
        frame['attempts'].append(att)
        return call(*args, trace=att, **kw)

    def _pelvis_view(self, joints):
        """Pelvis-frame kinematics for rack_front (the frame LocoSkill uses for its own rack fit)."""
        skill = self.skill
        self.vd.qpos[:] = 0.
        self.vd.qpos[2] = skill.height
        self.vd.qpos[3:7] = skill.quat
        self.vd.qpos[7:] = joints
        return self.vd

    def _post_leg_tick(self, status, joints):
        """TRIM_TRANSIT_POST_LEG: one block of the post-leg stage (trimstack/post_leg.py). The stop is already commanded
        (the plan is empty); rest and fits come from this block's inputs; the decision starts a correction, the approach
        or the docked end, or fails with a reason."""
        from . import post_leg as _pl
        if getattr(self, '_pl', None) is None:
            hook = getattr(self, 'post_hook', None)
            if hook is None and self.docked_hold:
                from . import standing_hook as _sh
                hook = _sh.ContinuationHook()       # the chain's arming adapter (the take-over is the carry's continuation)
            box = (getattr(self, 'post_box', None) or _pl.load_box()) if self.docked_hold else None   # the chain: the box file, validated at start
            self._pl = _pl.PostLegStage(hook=hook, box=box)
            self._pl_rest = _pl.RestWindow()
            self._pl_t0 = float(self._pl_in[0])
            status['event'] = self._event('post-leg stage start')
        t, rates, gyro, depth = self._pl_in
        skill = self.skill
        f3 = skill._rack_fit_full(joints, depth) if depth is not None else None
        fit = None if f3 is None else (f3[0], f3[1])
        rng, lat = (fit if fit is not None else (None, None))
        rack_yaw = None if f3 is None else f3[2]
        if f3 is not None:
            self.docked_fit = (float(t),) + tuple(f3)      # the newest estimate (the take-over recheck reads it)
        leg = float(np.linalg.norm(np.asarray(rates, float)[:12]))
        gy = float(np.linalg.norm(np.asarray(gyro, float)))
        leg_m, gyro_m, cam = self._pl_rest.push(t, leg, gy, rng=rng)
        frame = int(round(float(t) * 1000)) if depth is not None else None
        act, pay = self._pl.tick(t, leg_m, gyro_m, cam, fit is not None, rng, lat, float(skill.heading), frame_id=frame,
                                 rack_yaw=rack_yaw)
        if act == 'hold':
            return np.zeros(43), status
        if act == 'correct':
            rec = self._pl.log[-1]
            err = float(rec['lat']) - _pl.correction_target(rec['lat'], self._pl.reach)
            speed, secs = pay
            skill.network.heading_hold = None
            floor = getattr(self, 'transit_floor', None)          # the range floor from the carry (no-back plan)
            kw = {} if floor is None else {'range_floor': float(floor)}
            self._corr_floor_pending = floor is not None          # a floor stop during the correction fails (result handler)
            self.leg_item = None                                  # a correction is not a plan leg (no continuation)
            skill._begin('lat_hold', speed=float(speed), seconds=float(secs), y_stop=float(skill.p[1] - err), **kw)
            self.act = ('walk_hold',)
            status['event'] = self._event('post-leg correction %.2f m/s %.2f s' % (speed, secs))
            return np.zeros(43), status
        if act == 'docked':
            self.post_result = pay
            if self.docked_hold:
                # chain (TRIM_INSERT_CONT with TRIM_TRANSIT_POST_LEG): stay standing; carry arms the take-over here
                self.stage = 'docked'
                status['event'] = self._event('post-leg docked: standing, take-over armed')
                return np.zeros(43), status
            self.stage = 'done'
            status.update(done=True)
            status['event'] = self._event('post-leg docked')
            return np.zeros(43), status
        if act == 'approach':
            self.post_result = pay
            status['event'] = self._start_dest()
            return np.zeros(43), status
        self.stage = 'failed'
        status.update(fail=True, reason='post-leg: ' + str(pay))
        status['event'] = self._event('failed post-leg')
        return np.zeros(43), status

    def _advance(self, status, joints):
        """Runs at each 20 ms control block: completes or starts plan actions."""
        skill = self.skill
        if self.act is not None:
            kind = self.act[0]
            if kind == 'stand':
                if self.ms * .001 - self.act[1] >= self.act[2]:
                    self.act = None
            elif kind == 'arms':
                q0, t0 = self.act[1], self.act[2]
                frac = float(np.clip((self.ms * .001 - t0) / ARM_RAMP_S, 0., 1.))
                skill.job.targetq[skill.arm_idx] = q0[skill.arm_idx] * (1. - frac)
                from .left_rest import write_ref_roll
                write_ref_roll(skill.job, skill.m, getattr(skill, 'left_roll', None))
                if frac >= 1.:
                    self.act = None
            elif kind == 'check':
                if self.ms * .001 - self.act[1] >= CHECK_S:
                    self._finish_check(status)
                    return
            elif skill.mode in ('done', 'failed'):
                res = skill.result
                refusals = list(getattr(skill, '_sw_refusals', None) or []) if _sw_enabled() else []
                self.results.append(result_entry(res, t_end=round(self.ms * .001, 3), item_joints=getattr(self, 'item_joints', None),
                                                 stop_cause=getattr(skill, 'lat_stop_cause', None), refusals=refusals))
                if 'cause' in res:
                    self.results[-1]['cause'] = res['cause']
                if self.stage == 'post_leg' and getattr(self, '_pl', None) is not None and self._pl.stage == 'correct':
                    self._pl.correction_done()           # the stage checks again at the next rest
                if _sw_enabled():
                    skill._sw_refusals = []          # each leg's entry lists only its own refusals
                if getattr(self, '_corr_floor_pending', False):
                    # a correction that stopped on the range floor with the lateral still off is a failure, not a pass
                    self._corr_floor_pending = False
                    if getattr(skill, 'lat_stop_cause', None) == 'range_floor':
                        self.stage = 'failed'
                        status.update(fail=True, reason='range floor during the correction: lateral not corrected')
                        status['event'] = self._event('failed correction on range floor')
                        return None
                leg = getattr(self, 'leg_item', None)
                if CONTINUE and leg is not None:
                    from . import sideways as _sw
                    # the leg's effective stop: in distance mode the coast is subtracted from the plan's y (the walk stops there)
                    y_eff = _sw.stop_y(float(leg[3]), float(leg[1]), _sw.coast_m()) if _sw.dist_enabled() else float(leg[3])
                    y_left = (skill.p[1] - float(leg[3])) * np.sign(leg[1]) < 0      # short of the plan stop: regain applies
                    y_eff_left = (skill.p[1] - y_eff) * np.sign(leg[1]) < 0          # still short of the coast-adjusted stop
                    secs_left = leg[2] - res.get('cause_t', res['duration_s']) if res['kind'] == 'lat_hold' else 0.
                    dec = cont_decision(res['kind'], res['ok'], res.get('cause'), y_left, secs_left, getattr(skill, 'cont_n', 0))
                    if dec == 'exhausted' and not y_eff_left:
                        dec = None                  # inside the coast band the walk is finished: the leg is accepted
                    if dec == 'regain_fail':
                        # the range was not regained: the stage fails and no further leg runs near the rack
                        self.plan = []
                        self.results[-1].update(ok=False, reason='range not regained')
                    elif dec == 'continue':
                        skill.cont_n = getattr(skill, 'cont_n', 0) + 1
                        cont_items = [('stand', CONT_STAND_S), ('range_regain', CONT_REGAIN_TO, CONT_REGAIN_S)]
                        if y_eff_left:      # inside the coast band the walk itself is finished: only the regain runs, then the correction
                            cont_items.append(('lat_hold', leg[1], secs_left, leg[3], leg[4] if len(leg) > 4 else None, 'cont'))
                        self.plan[:0] = cont_items
                        self.results[-1]['continued'] = skill.cont_n
                    elif dec == 'exhausted':
                        res = dict(res, ok=False, reason='range floor, continuations exhausted')
                        self.results[-1].update(ok=False, reason=res['reason'])
                        self.plan = []                  # the leg fails: nothing further runs
                turn_angle = self.act[1] if (self.act is not None and len(self.act) > 1) else None
                self.act = None
                settle_to = res['reason'] == 'settle timeout'
                move_to = self.turn_timeout_accept and res['reason'] == 'move timeout'
                if (not res['ok'] and res['kind'] == 'turn' and (settle_to or move_to)
                        and turn_angle is not None):
                    residual = float(turn_angle - res['yaw_rad'])     # IMU-measured, sensor-only
                    if abs(residual) < TURN_ACCEPT_RAD:
                        accepted = 'settle timeout accepted' if settle_to else 'move timeout accepted'
                        self.results[-1].update(ok=True, reason=accepted, residual_rad=residual)
                        if move_to:
                            self._event('turn move timeout accepted residual %.4f' % residual)
                        res = dict(res, ok=True)
                    else:
                        self.results[-1].update(residual_rad=residual)
                if not res['ok']:
                    self.stage = 'failed'
                    status.update(fail=True, reason=f"{res['kind']}: {res['reason']}")
                    status['event'] = self._event('failed ' + res['kind'])
                    return
                if res['kind'] == 'vis_back':
                    skill.p[0] = -float(skill.last_range)    # re-anchor x on the rack-front range
                    if self.vis_to_active and skill.y_vis_last is not None \
                            and self.ms * .001 - skill.y_vis_last[1] < .3:
                        skill.p[1] = float(skill.y_vis_last[0])      # round 11: re-anchor y on the visual gap edge
                    self.vis_to_active = False
                    skill.anchor = None
        if self.act is not None:
            return
        if not self.plan and self.stage == 'post_leg':
            return self._post_leg_tick(status, joints)
        if not self.plan and self.stage == 'docked' and self.docked_hold:
            return                                   # held standing until the take-over ends (no 'done': it would give zero legs)
        if not self.plan:
            if self.stage == 'leg2_skill' and ONE_PRE_STAND_S > 0 and not self._pre_stand_done:
                self._pre_stand_done = True
                self.plan = [('stand', ONE_PRE_STAND_S)]     # standing before the first approach (TRIM_ONE_PRE_STAND_S)
                status['event'] = self._event('pre-approach stand')
                return
            if self.stage == 'leg2_skill':
                status['event'] = self._start_dest()
                return
            self.stage = 'done'
            status['event'] = self._event('mission done')
            return
        item = self.plan.pop(0)
        kind = item[0]
        self.item_joints = [round(float(v), 4) for v in np.asarray(joints, float)]   # posture log: joints at each segment start
        if kind == 'stand':
            self.act = ('stand', self.ms * .001, float(item[1]) if len(item) > 1 else STAND_S)   # duration from the plan (default STAND_S)
        elif kind == 'arms':
            self.act = ('arms', np.asarray(joints, float).copy(), self.ms * .001)
        elif kind == 'vis_back':
            skill.step_back_visual(item[1], skill.last_range)
            self.act = ('vis_back',)
        elif kind == 'step_back_odo':
            # Round 10b: odometry step back, for the dock posture where the head sees no rack front at 0.35 m.
            skill.step_back(item[1])
            self.act = ('step_back',)
        elif kind == 'turn':
            skill.turn_in_place(item[1])
            self.act = ('turn', float(item[1]))
        elif kind == 'lat_corr':
            # One correction leg after the transit leg and its stand (TRIM_SIDEWAYS_HANDOVER): decided from the odometry
            # lateral at this moment; no leg when inside the 0.04 m window. Speed and seconds: sideways.correction_leg.
            from . import sideways as _sw
            cams = list(getattr(skill, '_sw_cam_list', []))
            skill._sw_cam_list = []
            # the stand's refusals are stored on the leg's own entry (written before the stand), whether or not a correction runs
            stand_ref = list(getattr(skill, '_sw_refusals', None) or [])
            skill._sw_refusals = []
            if _sw_enabled() and self.results and self.results[-1]['kind'] == 'lat_hold':
                self.results[-1]['stand_refusals'] = stand_ref
            c, lat_used = _sw.correction_from_camera(cams if len(cams) >= 3 else [], skill.p[1], item[1])
            self.events.append((round(self.ms * .001, 3), 'lat_corr lateral %.3f from %s speed %s' % (
                lat_used, 'camera' if len(cams) >= 3 else 'odometry', 'none' if c is None else '%.2f' % c[0])))
            if c is None:
                self.act = None
                return self._advance(status, joints)
            # own stop at the target, no coast offset (lat_hold's distance mode would stop at once for errors under 0.12 m);
            # the timer is the helper's cap (CORRECTION_MAX_S), so a large error cannot run longer than that
            # the target is in the camera frame when the camera was used: the odometry stop is shifted by the same error
            # no-back (TRIM_TRANSIT_NOBACK): the correction carries the range floor; a leg that already stopped on the floor
            # with the lateral still off ends with a reason (no sideways correction into a rack)
            floor = item[2] if len(item) > 2 else None
            if floor is not None and -skill.p[0] < floor:
                self.stage = 'failed'
                status.update(fail=True, reason='range floor at the leg stop, lateral off: no correction')
                status['event'] = self._event('failed range floor, no correction')
                return None
            skill.network.heading_hold = None      # a leg's hold must not add to this correction's yaw command
            kw = {} if floor is None else {'range_floor': float(floor)}
            self._corr_floor_pending = floor is not None
            self.leg_item = None                                  # a correction is not a plan leg (no continuation)
            skill._begin('lat_hold', speed=float(c[0]), seconds=float(c[1]), y_stop=float(skill.p[1] + item[1] - lat_used), **kw)
            self.act = ('walk_hold',)
        elif kind == 'walk_hold':
            skill.walk_hold(item[1], item[2])
            self.act = ('walk_hold',)
        elif kind == 'lat_hold':
            if len(item) <= 5:
                skill.cont_n = 0                      # a leg from the plan; continuations are counted from here
            self.leg_item = item
            skill.lat_hold(item[1], item[2], item[3], item[4] if len(item) > 4 else None)   # transit test (sideways.py) and no-back range floor (item[4])
            self.act = ('walk_hold',)
        elif kind == 'range_regain':
            skill.range_regain(item[1], item[2])
            self.act = ('walk_hold',)
        elif kind == 'aisle_fit':
            # Round 11: visual re-anchor of odometry y on the source rack front before the back-walk (sensor-only).
            skill.last_range = float(max(.5, -skill.p[0]))     # gate seed from odometry x (the dock range is stale)
            self.check = dict(fits=[], mode='aisle')
            self.act = ('check', self.ms * .001)
        elif kind == 'vis_to':
            # Round 11: back-walk on the head-depth rack-front range until the target range (no 180 degree turn).
            seed = float(max(.5, -skill.p[0]))           # range seed from odometry (the dock range is stale here)
            if os.environ.get('NAV3_BACK_SEED') == '1':
                # dev/nav3: seed the back-walk from the physical bound (0.3 m, not 0.5 m) and from the aisle heading
                # measured by the start check, instead of 0. Trace seed 7008: range 0.50 vs 0.62 true; heading 0 vs -0.08.
                seed = float(max(.3, -skill.p[0]))
                skill.step_back_visual(max(.3, float(item[1]) - seed) + .5, seed)
                skill.last_bias = float(getattr(self, 'aisle_bias', 0.))
            else:
                skill.step_back_visual(max(.3, float(item[1]) - seed) + .5, seed)
            skill.prim['target_range'] = float(item[1])
            skill.prim['yaw_hold'] = float(skill.yaw_u)
            skill.prim['src_edge'] = self.src_edge
            self.vis_to_active = True
            self.act = ('vis_back',)
        elif kind == 'check':
            # Round 10b: seed the start-check range gate from odometry (the robot's own estimate), not the dock range.
            skill.last_range = float(max(.5, -skill.p[0]))
            self.check = dict(fits=[])
            self.act = ('check', self.ms * .001)
        elif kind == 'walk_to_xy':
            # Forward distance along the heading from the odometry position to the target x (x-walks only).
            fwd = np.array([np.cos(float(item[2])), np.sin(float(item[2]))])
            target = np.array([float(item[1]), float(skill.p[1])])   # x-walk: the y component is the current y
            dist = float((target - skill.p) @ fwd) - float(item[3])
            if dist < -.10:
                self.stage = 'failed'
                status.update(fail=True, reason='walk_to_xy overshoot')
                status['event'] = self._event('failed walk_to_xy overshoot')
                return
            if dist <= .05:
                self.act = None
                return self._advance(status, joints)
            skill.walk_hold(dist, item[2], speed=MISSION_WALK_SPEED)
            self.act = ('walk_hold',)
        elif kind == 'walk_to_y':
            # Distance from the current odometry y to the target y, at the moment the walk starts.
            direction = -1. if item[2] < 0 else 1.
            # Leg odometry drifted 0.19 m past the target in one walk (round 5 diagnostic): stop EARLY_STOP_M short,
            # so the destination rack stays inside the lateral window where both fronts are visible.
            remaining = direction * (float(item[1]) - float(skill.p[1]))   # odometry distance to the target
            if remaining < -.10:
                self.stage = 'failed'
                status.update(fail=True, reason='walk_to_y overshoot')
                status['event'] = self._event('failed walk_to_y overshoot')
                return
            margin = float(item[3]) if len(item) > 3 else EARLY_STOP_M   # return walk: no early stop
            dist = remaining - margin
            if dist <= .05:
                self.act = None
                return self._advance(status, joints)
            skill.walk_hold(dist, item[2], speed=MISSION_WALK_SPEED)
            self.act = ('walk_hold',)
        elif kind == 'turn_fix_abs':
            angle = float(wrap(item[1] - skill.yaw_u))   # measured at the moment the turn starts
            if abs(angle) < .02:
                self.act = None
                return self._advance(status, joints)
            skill.turn_in_place(angle)
            self.act = ('turn', angle)

    def _finish_check(self, status):
        """Aisle start check: fit the source rack and correct the pose with two short primitives."""
        mode = self.check.get('mode')
        fits = [f for f in self.check['fits'] if f is not None]
        frames = self.check.get('frames') or []
        pool_frames = self.check.get('pool') or []
        tags = self.check.get('tags') or []
        n_window = len(self.check['fits'])
        self.check = None
        if mode == 'aisle':
            if len(fits) < 3:
                self.stage = 'failed'
                status.update(fail=True, reason='aisle fit: rack not visible')
                status['event'] = self._event('failed aisle fit')
                return
            bias = float(np.median([f[1] for f in fits]))
            self.aisle_bias = bias                              # dev/nav3: used by NAV3_BACK_SEED only
            yaw_abs = float(wrap(self.skill.heading + bias))     # absolute yaw of the robot (rack front is at yaw 0)
            edges = [f[2] for f in fits if f[2] is not None]
            rec = dict(kind='aisle_fit', ok=True, odo_y_before=float(self.skill.p[1]), yaw_visual=yaw_abs, n=len(fits),
                       n_edge=len(edges))
            ranges = [f[0] for f in fits]
            x_vis = -float(np.median(ranges))
            y_vis = self.src_edge - float(np.median(edges)) if len(edges) >= 3 else None
            # Plausibility gate (round 11 review): re-anchor only when the visual fit moves odometry by less than 0.30 m.
            ok_x = abs(x_vis - self.skill.p[0]) < .30
            ok_y = y_vis is not None and abs(y_vis - self.skill.p[1]) < .30
            if ok_x:
                self.skill.p[0] = x_vis                           # round 11: x from the aisle rack-front range
            if ok_y:
                rec.update(reason='odometry y re-anchored', y_visual=y_vis)
                self.skill.p[1] = y_vis
            else:
                rec.update(reason='y not re-anchored (no gap edge or fit beyond 0.30 m of odometry)')
            self.skill.anchor = None                               # else the stance anchor restores the old odometry
            rec.update(x_visual=float(self.skill.p[0]))
            self.results.append(rec)
            self.act = None
            if abs(yaw_abs) > YAW_TOL:
                self.plan.insert(0, ('turn_fix_abs', float(self.skill.yaw_u - yaw_abs)))
            return
        if self.start_check_v2:   # per-frame valid fit count, logged before any fallback changes it
            self.sc2_log.append(dict(t=round(self.ms * .001, 3), window=n_window, depth_fits=len(fits),
                                     tag_frames=sum(h is not None for h in tags)))
        averaged = False
        pooled = False
        if len(fits) < 3 and self.point_pool:
            hit = self._pooled_fit(pool_frames)
            if hit is not None:
                fits, pooled = [hit], True        # --point-pool: counted as one fit, as the averaged path is
        if len(fits) < 3 and self.depth_average and not pooled:
            avg = self._averaged_fit(frames)
            if avg is not None:
                fits, averaged = [avg], True      # --depth-average: the check passes on either path
        tag = None
        if len(fits) < 3 and not averaged and not pooled and self.start_tag:
            tag = self._tag_fit(tags)           # --start-tag: the board pose replaces the depth fit (same checks below)
        if len(fits) < 3 and not averaged and not pooled and tag is None:
            self.stage = 'failed'
            status.update(fail=True, reason='start check: rack not visible')
            status['event'] = self._event('failed start check')
            return
        n_fit = len(fits)
        if tag is not None:
            x_est, y_est = tag[0], tag[1]
            bias = float(wrap(tag[2] - self.skill.heading))     # yaw_abs = wrap(psi + bias) is then the board yaw
            n_fit = tag[3]
        else:
            rng_m = float(np.median([f[0] for f in fits]))
            bias = float(np.median([f[1] for f in fits]))
            y_est = self.src_edge - float(np.median([f[2] for f in fits]))
            x_est = -rng_m
        # Round 10b: reject a fit that disagrees with odometry by more than 0.3 m (seed 4 round 9 was 1 m off).
        odo_x, odo_y = float(self.skill.p[0]), float(self.skill.p[1])
        if abs(x_est - odo_x) > .30 or abs(y_est - odo_y) > .30:
            if not (self.start_check_v2 and tag is None and self._arbitrate(x_est, y_est, odo_x, odo_y, tags)):
                self.check_estimate = dict(x=x_est, y=y_est, odo_x=odo_x, odo_y=odo_y, rejected=True, n=n_fit,
                                           **({'tag': True} if tag is not None else {}))
                self.stage = 'failed'
                status.update(fail=True, reason='start check rejected: fit disagrees with odometry')
                status['event'] = self._event('failed start check (inconsistent)')
                return
            self.skill.p[0], self.skill.p[1] = x_est, y_est   # accepted fit: re-anchor odometry, as the aisle and vis_back gates do
            self.skill.anchor = None
        dx, dy = START[0] - x_est, START[1] - y_est
        self.check_estimate = dict(x=x_est, y=y_est, bias=bias, n=n_fit)
        if tag is not None:
            self.check_estimate['tag'] = True
        if averaged:
            self.check_estimate['averaged'] = True
        if pooled:
            self.check_estimate['pooled'] = True
        psi = float(wrap(self.skill.heading))
        yaw_at_check = float(self.skill.yaw_u)
        yaw_abs = float(wrap(psi + bias))          # absolute yaw of the robot (the start yaw is 0)
        if abs(dx) <= .075 and abs(dy) <= .075 and abs(yaw_abs) <= CHECK_YAW_M:
            # Round 9: already inside the start tolerance; a short correction would stall below the gait threshold.
            self.results.append(dict(kind='start_check', ok=True, reason='within tolerance, correction skipped',
                                     x_est=x_est, y_est=y_est, correction=[float(dx), float(dy)], bias=bias, yaw_abs=yaw_abs,
                                     n=n_fit))
            self.act = None
            return
        if self.check_corrections >= 2:
            self.stage = 'failed'
            status.update(fail=True, reason='start check: correction limit reached')
            status['event'] = self._event('failed start check (limit)')
            return
        self.plan = []
        self.check_corrections += 1
        if abs(dx) > .075 or abs(dy) > .075:
            c, sn = np.cos(-(psi + bias)), np.sin(-(psi + bias))   # rack-frame offset -> body frame
            # A start-check-v2 stop compensation (goal extended by the 0.04 m walk_to stop) was tried on dev seed 3122 and
            # removed before the held-out test: the extended walk overshot (0.143 m moved for 0.085 m needed) and yawed
            # +0.22 rad. Short walks are not linear in the command (dead band, then overshoot); see FINDINGS.
            if os.environ.get('NAV3_START_CORR') == '1':
                # dev/nav3: walk_to stops when less than 0.07 m remains (locomotion.FORWARD_LEAD + 0.05), so the 0.6-gain
                # request of a 0.08-0.11 m error (0.05-0.07 m) never moved the robot (7016, 3303: 0.001-0.023 m delivered).
                # Full visual error, and at least START_CORR_MIN_M requested so the walk leaves the stop threshold.
                vx, vy = (c * dx - sn * dy), (sn * dx + c * dy)
                n = float(np.hypot(vx, vy))
                if 0. < n < START_CORR_MIN_M:
                    vx, vy = vx * START_CORR_MIN_M / n, vy * START_CORR_MIN_M / n
                self.skill.walk_to(vx, vy)
            else:
                self.skill.walk_to(CORRECT_GAIN * (c * dx - sn * dy), CORRECT_GAIN * (sn * dx + c * dy))
            self.act = ('walk_to',)
        else:
            self.act = None
        if abs(yaw_abs) > CHECK_YAW_M:
            self.plan.append(('turn_fix_abs', yaw_at_check - (psi + bias)))
        self.plan.append(('check', ))               # visual re-check after the correction (closed loop, max 2 corrections)
        self.results.append(dict(kind='start_check', ok=True, reason='visual', x_est=x_est, y_est=y_est,
                                 correction=[float(dx), float(dy)], bias=bias, yaw_abs=yaw_abs, n=n_fit))

    def _arbitrate(self, x_est, y_est, odo_x, odo_y, tags):
        """--start-check-v2: the depth fit disagrees with odometry. The rack-tag pose decides. Inputs are head-RGB detections,
        the depth fit and odometry only. Returns True to accept the depth fit."""
        tag = self._tag_fit(tags)
        rec = dict(t=round(self.ms * .001, 3), fit=[x_est, y_est], odo=[odo_x, odo_y])
        if tag is None:
            verdict = 'no tag pose'
        else:
            rec['tag'] = [tag[0], tag[1]]
            if max(abs(tag[0] - x_est), abs(tag[1] - y_est)) <= .05:
                verdict = 'accept fit'
            elif abs(tag[0] - odo_x) <= .30 and abs(tag[1] - odo_y) <= .30:
                verdict = 'reject: tag agrees with odometry'
            else:
                verdict = 'reject: tag agrees with neither'
        rec['verdict'] = verdict
        self.sc2_log.append(rec)
        self._event('start check arbitration: ' + verdict)
        return verdict == 'accept fit'

    def summary(self):
        return dict(results=self.results, events=self.events, stage=self.stage, check=getattr(self, 'check_estimate', None),
                    dest_debug=self.debug, settle_log=MissionSkill.LOG,
                    dest_ready_estimate=getattr(self.dest, 'ready_estimate', None),
                    dest_t0=self.dest_t0, startcheck_log=self.sc_log,
                    **({'depth_average': self.avg_log} if self.depth_average else {}),
                    **({'point_pool': self.pool_log} if self.point_pool else {}),
                    **({'tag_log': self.tag_log} if self.start_tag else {}),
                    **({'start_check_v2': self.sc2_log} if self.start_check_v2 else {}))


def _worker(pipe, root, weights, dest_slot=DEST_SLOT, crouch=False, turn_fix=None, turn_handover=None, turn_offset=None,
            noise_aware=False, depth_average=False, point_pool=False, turn_timeout_accept=False, start_tag=False,
            start_check_v2=False, left_roll=None):
    mission = Mission(root, weights, dest_slot=dest_slot, crouch=crouch, turn_fix=turn_fix, turn_handover=turn_handover, left_roll=left_roll,
                      turn_offset=turn_offset, noise_aware=noise_aware, depth_average=depth_average, point_pool=point_pool,
                      turn_timeout_accept=turn_timeout_accept, start_tag=start_tag, start_check_v2=start_check_v2)
    pipe.send('ready')
    while True:
        packet = pipe.recv()
        if packet is None:
            break
        t, joints, rates, gyro, accel, depth, frame_s, rgb = packet
        tau, status = mission.step(t, joints, rates, gyro, accel, depth, frame_s, rgb)
        pipe.send((tau, status))
    pipe.send(mission.summary())
    pipe.close()


def _rack_contacts(m, d, pairs=None):
    """Robot-to-rack contacts in the plant (evaluator only). Robot is the pelvis tree; racks and fixtures are source*/target* bodies.

    If pairs is a list, it receives (robot body, rack geom, rack body) for each contact.
    """
    pelvis = m.body('pelvis').id
    rack = []
    for a, b in d.contact.geom:
        ba, bb = m.geom_bodyid[[a, b]]
        ra, rb = m.body_rootid[ba], m.body_rootid[bb]
        if (ra == pelvis) == (rb == pelvis):
            continue
        robot_g, other_g = (a, b) if ra == pelvis else (b, a)
        other = bb if ra == pelvis else ba
        name = m.body(other).name
        if name.startswith(('source', 'target')):
            rack.append(name)
            if pairs is not None:
                pairs.append((m.body(m.geom_bodyid[robot_g]).name, m.geom(other_g).name, name))
    return rack


def _pose_error(d, goal_xy, goal_yaw):
    base = d.qpos[:2]
    yaw = float(np.arctan2(sonic.rotation(d.qpos[3:7])[1, 0], sonic.rotation(d.qpos[3:7])[0, 0]))
    return dict(x=float(base[0] - goal_xy[0]), y=float(base[1] - goal_xy[1]),
                yaw=float(wrap(yaw - goal_yaw)))


_ESTIMATE_LOG = os.environ.get('TRIM_ESTIMATE_LOG', '1') != '0'   # record-only; '0' disables the output fields


def _truth_at(snap, t0):
    """Evaluator truth at the dock-ready step (parent process only; never sent to the controller).
    t is relative to the destination approach start, the same base as the policy's frame_s."""
    if snap is None:
        return None
    return dict(t=round(snap['t'] - t0, 3), x=snap['base'][0], y=snap['base'][1], yaw=snap['yaw_rad'])


def _head_extrinsic(m, seed):
    """Perturb the g1_head_rgb camera pose on the parent's in-memory plant model only (the worker loads its own
    model from the root, so the controller keeps nominal extrinsics). Returns the drawn error for the evaluator record."""
    rng = np.random.default_rng([seed, 0x5E1])
    rot = np.radians(rng.uniform(-EXTRINSIC_ROT_DEG, EXTRINSIC_ROT_DEG, 3))
    trans = rng.uniform(-EXTRINSIC_TRANS_M, EXTRINSIC_TRANS_M, 3)
    cid = m.camera('g1_head_rgb').id
    q = np.zeros(4)
    qe = np.array([1., 0., 0., 0.])
    for axis, ang in zip(np.eye(3), rot):     # rotation about the camera's own x, y, z axes in turn
        mj.mju_axisAngle2Quat(q, axis, ang)
        tmp = np.zeros(4)
        mj.mju_mulQuat(tmp, qe, q)
        qe = tmp
    quat = np.zeros(4)
    mj.mju_mulQuat(quat, m.cam_quat[cid].copy(), qe)
    m.cam_quat[cid] = quat
    m.cam_pos[cid] = m.cam_pos[cid] + trans
    return dict(rot_deg=np.degrees(rot).round(4).tolist(), trans_m=trans.round(6).tolist())


def _sensor_depth(depth, rng, f_px):
    """Per-pixel depth error (stereo quadratic model, floor in quadrature) and dropout, drawn on the simulator side."""
    z = depth.astype(np.float64)
    sig = np.sqrt(SENSOR_FLOOR_M ** 2 + (z ** 2 * SENSOR_DISP_PX / (f_px * SENSOR_BASELINE_M)) ** 2)
    out = z + rng.normal(0., 1., z.shape) * sig
    out[rng.random(z.shape) < SENSOR_DROPOUT] = 0.
    return out.astype(np.float32)


def start_tag_eval(tag_log, truth, placement, layout):
    """Evaluation only: board-pose error of each start-check frame against the parent's truth at the same time stamp."""
    truth_at = {round(float(r[0]), 4): r[1:] for r in (truth or [])}
    rows = []
    for t, est in tag_log:
        tr = truth_at.get(round(float(t), 4))
        if est is None or tr is None:
            rows.append(dict(t=t, detected=est is not None))
            continue
        err_yaw = float(np.degrees(np.arctan2(np.sin(est[2] - tr[2]), np.cos(est[2] - tr[2]))))
        rows.append(dict(t=t, detected=True, ex=est[0] - tr[0], ey=est[1] - tr[1], eyaw_deg=err_yaw))
    return dict(layout=layout, placement=placement, frames=len(tag_log), detected=sum(1 for r in rows if r['detected']),
                errors=[r for r in rows if r.get('ex') is not None])


def run(out, seed, root=None, weights=None, max_s=150., dest_slot=DEST_SLOT, crouch=False, solver='release',
        turn_fix=None, turn_handover=None, turn_offset=None, sensor_error=False, sensor_latency=False,
        sensor_noise=False, sensor_extrinsic=False, noise_aware=False, depth_average=False, point_pool=False,
        turn_timeout_accept=False, start_tag=False, tag_board=False, start_check_v2=False, left_roll=None):
    out = Path(out)
    if start_check_v2 and not tag_board:
        raise ValueError('--start-check-v2 requires --tag-board')
    start_tag = bool(start_tag or start_check_v2)  # --start-check-v2 implies the --start-tag fallback
    tag_board = bool(tag_board or start_tag)     # --start-tag implies --tag-board (same physical scene)
    out.mkdir(parents=True, exist_ok=False)
    root = Path(os.environ['TRIM_ROOT'] if root is None else root)
    weights = os.environ['TRIM_MODELS'] if weights is None else weights
    m = mj.MjModel.from_xml_path(str(root / 'g1_free.xml'))
    if start_tag and sensor_latency:
        raise ValueError('--start-tag is not combined with --sensor-latency')
    if tag_board:
        # --tag-board: scene variant with the board plates and the per-seed placement offset (plant model only). No policy use.
        from . import start_tag as tagmod
        tag_dir = tagmod.build_scene(root, out / 'scene_start_tag', tagmod.LAYOUT, rot=tagmod.RGB_ROT)
        m = mj.MjModel.from_xml_path(str(tag_dir / 'g1_free.xml'))
        R_off, t_off = tagmod.draw_placement_offset(seed)
        tagmod.apply_placement_offset(m, tagmod.LAYOUT, R_off, t_off)
        placement = dict(trans_m=t_off.round(6).tolist(),
                         rot_deg=round(float(np.degrees(np.arccos(np.clip((np.trace(R_off) - 1) / 2, -1, 1)))), 4))
    # Solver profile (engine.py convention). 'release' leaves the model untouched; 'stick' is impratio 50 for the physics model only.
    if solver == 'stick':
        m.opt.impratio = 50.
    elif solver != 'release':
        raise ValueError('Unknown solver profile')
    d = mj.MjData(m)
    assert np.isclose(m.opt.timestep, .001) and m.nu == 43
    d.qpos[:50] = start_qpos(root)
    # Left shoulder roll hold (the same law as the engine; None = off). Fed from the sensed packet the mission receives.
    from .left_rest import maybe_hold
    roll_hold = maybe_hold(m, lambda: _model(root), d, target=left_roll)
    rng = np.random.default_rng(seed)
    if seed:      # the engine's seed-perturbed walk start
        d.qpos[:2] += rng.uniform([-.075, -.03], [.075, .03])
        angle = rng.uniform(-.055, .055)
        d.qpos[3:7] = [np.cos(angle / 2), 0., 0., np.sin(angle / 2)]
    mj.mj_forward(m, d)
    goal_s13 = observe_qpos(root, 'S13')
    goal_dest = observe_qpos(root, dest_slot)
    start_truth = dict(x=float(d.qpos[0]), y=float(d.qpos[1]))
    ctx = mp.get_context('spawn')
    parent, child = ctx.Pipe()
    proc = ctx.Process(target=_worker, args=(child, str(root), weights, dest_slot, crouch, turn_fix, turn_handover, turn_offset, noise_aware,
                                                          depth_average, point_pool, turn_timeout_accept, start_tag,
                                                          start_check_v2, left_roll))
    proc.start()
    child.close()
    assert parent.recv() == 'ready'
    marks = {}          # event name -> truth snapshot
    legs = {1: dict(t0=0., leg_fall=0, rack_ms=0, invalid_ms=0, pairs=set()),
            2: dict(t0=None, leg_fall=0, rack_ms=0, invalid_ms=0, pairs=set()),
            3: dict(t0=None, leg_fall=0, rack_ms=0, invalid_ms=0, pairs=set())}
    leg_now = 1
    trace = []
    carry_log = [] if os.environ.get('TRIM_CARRY_LOG') else None   # diagnostic only, see the step-back analysis
    leg2_t0 = None
    # Diagnostic only (NAV_DEBUG_LOG): truth is logged by the parent for analysis and never sent to the controller.
    debug_truth = [] if os.environ.get('NAV_DEBUG_LOG') else None
    contact_log = []   # evaluator only: time, stage, leg and the robot body / rack geom pairs of each contact step
    falls = 0
    prev_fell = False
    first_fall = None
    rack_pairs = set()
    stage_t = {}
    reason = ''
    final = None
    wall0 = perf_counter()
    # --sensor-error = --sensor-error-noise + --sensor-error-extrinsic (same streams, so the combined run is unchanged).
    noise_on = bool(sensor_error or sensor_noise)
    extrinsic_on = bool(sensor_error or sensor_extrinsic)
    sensor_on = bool(noise_on or extrinsic_on or sensor_latency)
    extrinsic = None
    f_px = None
    if extrinsic_on:
        extrinsic = _head_extrinsic(m, seed)            # parent-side plant model only
    if noise_on:
        cid = m.camera('g1_head_rgb').id
        f_px = (270 / 2.) / np.tan(np.radians(m.cam_fovy[cid]) / 2.)
    srng = np.random.default_rng([seed, 0x5E2]) if noise_on else None   # per-frame depth error, simulator side
    consumed = [] if sensor_on else None                # sha256 of each depth array sent to the controller (replay record)
    held = None                                         # one-frame latency buffer (depth, frame_s)
    cam_renderer = mj.Renderer(m, height=270, width=480, max_geom=8000)
    # --start-tag: head RGB frames at the depth rate, from a separate noise stream; truth is recorded for evaluation only.
    rgb_renderer = mj.Renderer(m, height=tagmod.RGB_HW[0], width=tagmod.RGB_HW[1], max_geom=8000) if start_tag else None
    tag_rng = np.random.default_rng([seed, 0x7A8]) if start_tag else None
    tag_truth = [] if start_tag else None
    try:
        for i in range(int(round(max_s / .001))):
            t = i * .001
            depth = None
            frame = None
            rgb = None
            if i % 100 == 0:
                mj.mj_forward(m, d)
                cam_renderer.update_scene(d, camera='g1_head_rgb')
                cam_renderer.enable_depth_rendering()
                depth = cam_renderer.render().copy()
                cam_renderer.disable_depth_rendering()
                if noise_on:
                    depth = _sensor_depth(depth, srng, f_px)
                elif seed:
                    depth = depth + rng.normal(0, .0006, depth.shape)
                    depth[rng.random(depth.shape) < .05] = 0.
                depth = depth.astype(np.float32)
                frame = t
                if start_tag:
                    rgb_renderer.update_scene(d, camera='g1_head_rgb')
                    rgb = tagmod.simulate_image_noise(rgb_renderer.render(), tag_rng)
                    qd = d.qpos[3:7]
                    tag_truth.append([round(t, 4), float(d.qpos[0]), float(d.qpos[1]),
                                      float(np.arctan2(2 * (qd[0] * qd[3] + qd[1] * qd[2]), 1 - 2 * (qd[2] ** 2 + qd[3] ** 2)))])
                if sensor_latency:
                    # One frame (100 ms) of latency: the controller gets the previous frame with its own timestamp.
                    depth, frame, held = (held[0], held[1], (depth, frame)) if held is not None else (None, None, (depth, frame))
            joints = d.qpos[7:50].copy()
            rates = d.qvel[6:49].copy()
            gyro = d.sensor('imu-pelvis-angular-velocity').data.copy()
            accel = d.sensor('imu-pelvis-linear-acceleration').data.copy()
            if consumed is not None and depth is not None:
                consumed.append([round(t, 3), None if frame is None else round(float(frame), 3),
                                 hashlib.sha256(depth.tobytes()).hexdigest()])
            parent.send((t, joints, rates, gyro, accel, depth, frame, rgb))
            resp = parent.recv()
            tau, status = resp
            if roll_hold is not None:
                tau = roll_hold.cmd(tau, joints, rates, accel)
            if status['stage'] in ('leg2_skill', 'dest_approach') and leg_now == 1:
                leg_now = 2
            if status['stage'] in ('leg3_skill', 'stand_up') and leg_now == 2:
                leg_now = 3          # stand-up contacts belong to the return leg, so the dock verdict covers the dock only
            # Evaluator checks on the plant state at this physics step.
            ground, invalid = _score(m, d)
            pairs_now = []
            rack = _rack_contacts(m, d, pairs_now)
            if rack:
                contact_log.append([round(t, 3), status['stage'], leg_now, pairs_now[:3]])
            legs[leg_now]['rack_ms'] += int(bool(rack))
            legs[leg_now]['invalid_ms'] += int(invalid)
            legs[leg_now]['pairs'].update(rack)
            rack_pairs.update(rack)
            tilt = np.degrees(np.arccos(np.clip(sonic.rotation(d.qpos[3:7])[2, 2], -1, 1)))
            fell = bool(d.qpos[2] < .55 or tilt > 25)
            if fell and not prev_fell:
                falls += 1
                legs[leg_now]['leg_fall'] += 1
                if first_fall is None:
                    first_fall = t
            prev_fell = fell
            if i % 10 == 0:
                trace.append([round(t, 3), d.qpos[:3].round(4).tolist(), d.qpos[3:7].round(5).tolist(),
                              status['stage'], int(bool(rack))])
            if debug_truth is not None and i % 100 == 0:
                debug_truth.append([round(t, 3), round(float(d.qpos[0]), 4), round(float(d.qpos[1]), 4), round(float(d.qpos[2]), 4),
                                    round(float(np.arctan2(sonic.rotation(d.qpos[3:7])[1, 0],
                                                           sonic.rotation(d.qpos[3:7])[0, 0])), 4), status['stage']])
            if status['event']:
                snap = dict(t=round(t, 3), stage=status['stage'],
                            base=d.qpos[:3].round(4).tolist(), yaw_rad=float(np.arctan2(
                                sonic.rotation(d.qpos[3:7])[1, 0], sonic.rotation(d.qpos[3:7])[0, 0])))
                marks.setdefault(status['event'], snap)
                stage_t[status['event']] = t
            if carry_log is not None and status['stage'] == 'leg2_skill' and leg2_t0 is None:
                leg2_t0 = t
            if carry_log is not None and leg2_t0 is not None and t - leg2_t0 < 4.:
                # Diagnostic (TRIM_CARRY_LOG): plant truth for the step-back analysis only. Never sent to the controller.
                R = sonic.rotation(d.qpos[3:7])
                vb = R.T @ d.qvel[:3]
                carry_log.append(dict(t=round(t - leg2_t0, 3), stage=status['stage'], base=d.qpos[:3].round(4).tolist(),
                                      vel_body=vb.round(4).tolist(), gyro_body=d.qvel[3:6].round(4).tolist(),
                                      grav_body=(R.T @ np.array([0., 0., -1.])).round(4).tolist(),
                                      leg_q=d.qpos[7:19].round(4).tolist(), leg_tau=np.asarray(tau)[:12].round(3).tolist(),
                                      com_minus_midfeet_x=round(float(d.subtree_com[m.body('pelvis').id][0] - 0.5 * (
                                          d.xpos[m.body('left_ankle_roll_link').id][0] + d.xpos[m.body('right_ankle_roll_link').id][0])), 4)))
            d.ctrl[:] = tau
            mj.mj_step(m, d)
            if status['done'] or status['fail']:
                final = dict(t=round(t, 3), stage=status['stage'], fail=status['fail'], done=status['done'],
                             reason=status.get('reason', ''))
                break
        else:
            reason = 'time limit'
    finally:
        cam_renderer.close()
        if rgb_renderer is not None:
            rgb_renderer.close()
    parent.send(None)
    summary = parent.recv()
    parent.close()
    proc.join(timeout=10)
    if proc.is_alive():
        proc.terminate()
        raise RuntimeError('mission controller did not exit')
    if proc.exitcode not in (0, None):
        raise RuntimeError('mission controller failure')
    wall = perf_counter() - wall0
    t_s13 = stage_t.get('S13 dock ready')
    t_dest = stage_t.get('Destination dock ready')
    t_done = stage_t.get('mission done')
    fail_name = [k for k in stage_t if str(k).startswith('failed')]
    ev_names = list(stage_t)

    def leg(name, t_start, t_end, goal_xy, goal_yaw, verdict_ok, falls_n, rack_ms, inv_ms, pairs):
        if t_end is None:
            return dict(success=False, ended=False, time_s=None, dock_error=None, falls=falls_n,
                        rack_contact_ms=rack_ms, invalid_contact_ms=inv_ms, rack_contact_bodies=sorted(pairs),
                        failure=final and final.get('reason') or reason or 'not reached')
        snap = marks[name]
        err = dict(x=round(snap['base'][0] - goal_xy[0], 4), y=round(snap['base'][1] - goal_xy[1], 4),
                   yaw=round(float(wrap(snap['yaw_rad'] - goal_yaw)), 4))
        ok = bool(verdict_ok and abs(err['x']) <= TOL_XY and abs(err['y']) <= TOL_XY and abs(err['yaw']) <= TOL_YAW
                  and falls_n == 0 and rack_ms == 0 and inv_ms == 0)
        return dict(success=ok, ended=True, time_s=round(t_end - t_start, 3), dock_error=err,
                    falls=falls_n, rack_contact_ms=rack_ms, invalid_contact_ms=inv_ms,
                    rack_contact_bodies=sorted(pairs), verdict_ok=bool(verdict_ok))

    l1 = legs[1]
    l2 = legs[2]
    l3 = legs[3]
    leg1 = leg('S13 dock ready', 0., t_s13, goal_s13[:2], 0., t_s13 is not None,
               l1['leg_fall'], l1['rack_ms'], l1['invalid_ms'], l1['pairs'])
    leg2 = leg('Destination dock ready', t_s13, t_dest, goal_dest[:2], 0., t_dest is not None,
               l2['leg_fall'], l2['rack_ms'], l2['invalid_ms'], l2['pairs'])
    leg3 = leg('mission done', t_dest, t_done, START[:2], 0., t_done is not None,
               l3['leg_fall'], l3['rack_ms'], l3['invalid_ms'], l3['pairs'])
    result = dict(seed=seed, solver=solver, crouch=crouch, dest_slot=dest_slot, turn_fix=turn_fix, turn_handover=turn_handover, turn_offset=turn_offset,
                  noise_aware=bool(noise_aware),
                  crouch_code_sha256=sonic.file_sha256(Path(__file__).with_name('crouch.py')) if crouch else None,
                  legs=dict(s13_dock=leg1, dest_dock=leg2, return_to_start=leg3),
                  full_loop_s=t_done, mission_end=final, controller_reason=final and final.get('reason') or reason,
                  events=[[t, n] for t, n in summary['events']], stage_marks=stage_t,
                  controller_results=summary['results'], check_estimate=summary.get('check'),
                  falls_total=falls, first_fall_s=first_fall, rack_contact_bodies=sorted(rack_pairs),
                  sim_s=round(i * .001 + .001, 3), wall_s=round(wall, 2), rtf=round((i + 1) * .001 / wall, 3),
                  start_truth=start_truth, seed_perturbed=bool(seed),
                  trace_sha256=None, code_sha256=sonic.file_sha256(Path(__file__)),
                  fail_marks=fail_name, s13_goal=goal_s13[:3].tolist(), dest_goal=goal_dest[:3].tolist(),
                  dest_debug=summary.get('dest_debug'), debug_truth=debug_truth, settle_log=summary.get('settle_log'),
                  contact_log=contact_log[:600], contact_steps=len(contact_log),
                  dest_ready_estimate=summary.get('dest_ready_estimate') if _ESTIMATE_LOG else None,
                  dest_ready_truth=_truth_at(marks.get('Destination dock ready'), summary.get('dest_t0') or 0.) if _ESTIMATE_LOG else None)
    if sensor_on:
        # Evaluator record, written after the worker exits. The policy never received these parameters.
        # With noise off and a nonzero seed the legacy constant 0.6 mm noise and 5% dropout still apply; record that.
        legacy_noise = bool(seed) and not noise_on
        result['sensor_model'] = dict(
            depth_noise=dict(floor_m=SENSOR_FLOOR_M, disparity_px=SENSOR_DISP_PX, baseline_m=SENSOR_BASELINE_M,
                             focal_px=None if f_px is None else round(float(f_px), 3), dropout=SENSOR_DROPOUT,
                             source='Keselman et al., arXiv:1705.05548, Eq. 2 and Sec. 4.2') if noise_on else
                       (dict(model='legacy_constant', sigma_m=0.0006, dropout=0.05) if legacy_noise else None),
            head_extrinsic=extrinsic, latency_frames=1 if sensor_latency else 0,
            consumed_frames=len(consumed), consumed_file='sensor_consumed.json')
        (out / 'sensor_consumed.json').write_text(json.dumps(consumed) + '\n')
    (out / 'trace.json').write_text(json.dumps(trace) + '\n')
    if carry_log is not None:
        (out / 'carry_log.json').write_text(json.dumps(carry_log) + '\n')
    result['trace_sha256'] = sonic.file_sha256(out / 'trace.json')
    if start_tag:
        result['start_tag'] = start_tag_eval(summary.get('tag_log') or [], tag_truth, placement, tagmod.LAYOUT)
    if start_check_v2:
        result['start_check_v2'] = summary.get('start_check_v2')
    if depth_average:
        result['depth_average'] = summary.get('depth_average')
    if point_pool:
        result['point_pool'] = summary.get('point_pool')
    if turn_timeout_accept:
        result['turn_timeout_accept'] = True
    if os.environ.get('NAV3_DEST_REACQUIRE') == '1':
        result['dest_reacquire'] = True
    if summary.get('startcheck_log') is not None:   # diagnostic only; separate file, trace and result keys unchanged
        (out / 'startcheck_debug.json').write_text(json.dumps(summary['startcheck_log'], default=str) + '\n')
    (out / 'result.json').write_text(json.dumps(result, indent=2, allow_nan=False, default=str) + '\n')
    print(json.dumps({k: result[k] for k in ('seed', 'legs', 'full_loop_s', 'controller_reason', 'wall_s')},
                     default=str), flush=True)
    return result


if __name__ == '__main__':
    ap = argparse.ArgumentParser()
    ap.add_argument('--out', type=Path, required=True)
    ap.add_argument('--seed', type=int, required=True)
    ap.add_argument('--max-s', type=float, default=150.)
    ap.add_argument('--dest-slot', default=DEST_SLOT)
    ap.add_argument('--crouch', action='store_true')
    ap.add_argument('--solver', choices=['release', 'stick'], default='release')
    ap.add_argument('--turn-fix', type=float, default=None, help='phase 4: turn deadband band in rad (off by default)')
    ap.add_argument('--turn-handover', type=float, default=None, help='phase 4 variant B: move-to-settle band (off by default)')
    ap.add_argument('--turn-offset', type=float, default=None, help='phase 4 candidate: turn target offset in rad (off by default)')
    ap.add_argument('--sensor-error', action='store_true',
                    help='head depth noise, dropout and per-episode head-camera extrinsic error (off by default)')
    ap.add_argument('--sensor-error-noise', action='store_true',
                    help='sub-flag of --sensor-error: range-dependent depth noise and 5%% dropout, replacing the legacy constant noise (off by default)')
    ap.add_argument('--sensor-error-extrinsic', action='store_true',
                    help='sub-flag of --sensor-error: per-episode head-camera extrinsic error only; the legacy 0.6 mm noise and 5%% dropout still apply when seed is nonzero (off by default)')
    ap.add_argument('--sensor-latency', action='store_true', help='deliver the previous depth frame, one frame (100 ms) late (off by default)')
    ap.add_argument('--depth-average', action='store_true',
                    help='start check: when the per-frame fits give fewer than 3, one fit on the per-pixel mean depth of the window (off by default)')
    ap.add_argument('--point-pool', action='store_true',
                    help='start check: when the per-frame fits give fewer than 3, one fit on the motion-compensated points of the window (off by default)')
    ap.add_argument('--noise-aware', action='store_true',
                    help='policy plane bands follow the nominal depth-noise datasheet spec (policy-side constant; off by default)')
    ap.add_argument('--turn-timeout-accept', action='store_true',
                    help='accept a turn that ends in a move timeout when |residual| < TURN_ACCEPT_RAD (off by default)')
    ap.add_argument('--tag-board', action='store_true',
                    help='scene only: install the AprilTag board plates and the placement offset, no policy use (off by default)')
    ap.add_argument('--start-tag', action='store_true',
                    help='start check: when the depth fits give fewer than 3, use the head-RGB AprilTag board (off by default)')
    ap.add_argument('--start-check-v2', action='store_true',
                    help='start check: arbitrate a depth fit that disagrees with odometry by the rack tags; log fit counts. '
                         'Requires --tag-board, implies --start-tag (off by default)')
    a = ap.parse_args()
    run(a.out, a.seed, max_s=a.max_s, dest_slot=a.dest_slot, crouch=a.crouch, solver=a.solver, turn_fix=a.turn_fix,
        turn_handover=a.turn_handover, turn_offset=a.turn_offset, sensor_error=a.sensor_error, sensor_latency=a.sensor_latency,
        sensor_noise=a.sensor_error_noise, sensor_extrinsic=a.sensor_error_extrinsic, noise_aware=a.noise_aware,
        depth_average=a.depth_average, point_pool=a.point_pool, turn_timeout_accept=a.turn_timeout_accept,
        start_tag=a.start_tag, tag_board=a.tag_board, start_check_v2=a.start_check_v2)
