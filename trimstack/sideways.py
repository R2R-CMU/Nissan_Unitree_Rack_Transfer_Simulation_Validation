"""Sideways transit leg: flags, parameters and pure helpers (development, every flag default off).

Flags
  TRIM_TRANSIT_TEST=1    the sideways transit plan replaces the turn-walk-turn leg in the carry plan (carry.py)
  TRIM_SIDEWAYS_DIST=1   the lateral leg stops by odometry distance (coast-compensated); the timer is only a safety
  TRIM_SIDEWAYS_COAST_M  coasting distance after the command goes to zero (m, default COAST_M_DEFAULT)
  TRIM_TRANSIT_SPEEDS    comma list of leg speeds (m/s, negative = body right), each in [-0.60, -0.25]
  TRIM_INSERT_Y          odometry lateral the leg ends at (default carry INSERT_Y)

Parameters from the two recorded transit runs (transit-s9001-first-r1, transit-s7-first-r1, command -0.40 m/s, 3 s):
  realised lateral speed 0.21 m/s (9001) and 0.25 m/s (7)            -> REALISED_SPEED_M_S = 0.21 (the slower, for the safety timer)
  coasting after the command is zero: about 0.20 m (9001) and 0.04 m (7), from the handover notes; the spread is wider
  than the +-0.04 m window, so the stop uses the mean COAST_M_DEFAULT = 0.12 m and the correction leg measures the rest.
  NOT re-measured in this build: the replay was refused (see the registration); treat these as unverified inputs.
"""
import math
import os

ENV_TEST = 'TRIM_TRANSIT_TEST'
ENV_DIST = 'TRIM_SIDEWAYS_DIST'
ENV_COAST = 'TRIM_SIDEWAYS_COAST_M'
COAST_M_DEFAULT = 0.12          # mean of 0.20 and 0.04 m (spread 0.16 m, +-0.08 m)
REALISED_SPEED_M_S = 0.21       # slower of the two recorded legs (0.21 and 0.25 m/s at command 0.40)
TIMER_SAFETY = 1.5              # the timer is at least 1.5 x the expected duration
TOL_LAT_M = 0.04                # interface window after settling: correction leg above this
CORRECTION_SPEED = 0.30         # working speed; commands below about 0.25 m/s barely move the robot
CORRECTION_MAX_S = 1.5          # cap for one correction leg (safety)
CORRECTION_MAX_M = None        # optional distance cap on the error one correction leg may take (None = no distance cap; 0.20 m is the planned value)


ENV_HANDOVER = 'TRIM_SIDEWAYS_HANDOVER'
STAND_AFTER_LEG_HANDOVER_S = 0.5   # the docking controller accepts camera fits while walking (456 fits, <= 22 mm off)
STAND_AFTER_LEG_S = 2.0            # transit-test stand (no handover)
BIAS_AGREE_RAD = math.radians(1.0) # source and destination bias agree within 1 deg: the source reference is used
DEST_BIAS_SAMPLES = 5             # accepted destination fits that decide the reference (first fits of the approach)


def enabled():
    return os.environ.get(ENV_TEST, '0') == '1'


def handover_enabled():
    """Hand the leg over to the destination approach (DestApproach via _start_dest) instead of ending the carry."""
    return enabled() and os.environ.get(ENV_HANDOVER, '0') == '1'


def dist_enabled():
    return os.environ.get(ENV_DIST, '0') == '1'


def coast_m():
    v = float(os.environ.get(ENV_COAST, str(COAST_M_DEFAULT)))
    if not (0. <= v <= 0.30):
        raise ValueError('%s must be 0..0.30 m' % ENV_COAST)
    return v


def stop_y(y_stop, speed, coast):
    """Odometry y at which the command goes to zero, so that the coasting ends at y_stop.
    Negative speed (body right) moves y down: the stop comes coast metres before y_stop."""
    sign = 1. if speed > 0 else -1.
    return y_stop - sign * coast


def expected_s(y_start, y_stop, speed=REALISED_SPEED_M_S):
    """Expected duration of the leg (distance over the slower realised speed)."""
    return abs(float(y_start) - float(y_stop)) / float(speed)


def safety_timer_s(y_start, y_stop):
    """Timer used only as a safety: TIMER_SAFETY x the expected duration (never below 1 s)."""
    return max(1.0, TIMER_SAFETY * expected_s(y_start, y_stop))


def correction_needed(lat_m, target_m, tol=TOL_LAT_M):
    """True if the odometry lateral after settling is more than tol from the target (one correction leg allowed)."""
    return abs(float(lat_m) - float(target_m)) > tol


def correction_leg(lat_m, target_m, tol=TOL_LAT_M):
    """Speed and seconds of the one correction leg, or None. Positive speed = body left (toward larger y).
    The sign follows the error: lat above target means the robot must move toward smaller y (body right)."""
    err = float(lat_m) - float(target_m)
    if not correction_needed(lat_m, target_m, tol):
        return None
    speed = -CORRECTION_SPEED if err > 0 else CORRECTION_SPEED
    if CORRECTION_MAX_M is not None:
        err = max(-CORRECTION_MAX_M, min(CORRECTION_MAX_M, err))   # the leg covers at most this error
    seconds = min(CORRECTION_MAX_S, abs(err) / REALISED_SPEED_M_S)
    return speed, seconds


def choose_bias_reference(src_ref, dst_samples, tol_rad=BIAS_AGREE_RAD):
    """Bias reference for the destination approach (a yaw bias between gyro integration and rack-normal fit, rad).
    src_ref: the close-out reference from the stand before the leg (None if no fit was accepted there).
    dst_samples: accepted fit biases at the destination before the approach moves (may be empty).
    The source reference is kept only if the destination median agrees with it within tol_rad; otherwise the
    destination median is the reference. Both values are returned for the log (the first run measures the spread)."""
    dst = [float(v) for v in dst_samples if v is not None and math.isfinite(float(v))]
    dst_ref = float(sorted(dst)[len(dst) // 2]) if dst else None
    if src_ref is not None and dst_ref is not None and abs(float(src_ref) - dst_ref) <= tol_rad:
        chosen, source = float(src_ref), 'source'
    elif dst_ref is not None:
        chosen, source = dst_ref, 'destination'
    else:
        chosen, source = None, 'none'
    return dict(chosen=chosen, source=source, src=None if src_ref is None else float(src_ref), dst=dst_ref,
                n_dst=len(dst), agree=(src_ref is not None and dst_ref is not None and abs(float(src_ref) - dst_ref) <= tol_rad))


# Camera lateral (destination fit, navigation.rack_front_gap): lateral = edge_y - edge, edge_y = CAM_EDGE_Y (dest.edge_y).
# Measured on the recorded transit frames (policy-style attitude, 2026-12-23): fits accurate for true lateral below 0.70 m
# (median lateral error under 6 mm); above 0.70 m the fit sees the SOURCE rack, 1.2 m off. Guards below refuse those.
CAM_EDGE_Y = -0.15
ODO_LAT_MAX_FIT_M = 0.60    # no destination fit while the odometry lateral is above this
ALIAS_TOL_M = 0.35          # a fit differing from the odometry lateral by more than this is refused: 'other rack'
CAM_STOP_N = 3              # consecutive accepted fits before the camera lateral replaces the odometry stop
CAM_STOP_ODO_MAX_M = 0.45   # and only while the odometry lateral is below this


def camera_lateral(edge):
    return CAM_EDGE_Y - float(edge)


def fit_refusal(cam_lat, odo_lat):
    """None if the fit may be used; else the reason it is refused."""
    if odo_lat is None or not math.isfinite(float(odo_lat)):
        return 'no odometry lateral'
    if float(odo_lat) > ODO_LAT_MAX_FIT_M:
        return 'odometry lateral above %.2f m' % ODO_LAT_MAX_FIT_M
    if abs(float(cam_lat) - float(odo_lat)) > ALIAS_TOL_M:
        return 'other rack'
    return None


def stop_lateral(n_ok, odo_lat, cam_lat):
    """Lateral used for the leg stop: the camera lateral once CAM_STOP_N consecutive fits are accepted and the odometry
    lateral is below CAM_STOP_ODO_MAX_M; the odometry lateral otherwise (and as the fallback)."""
    if n_ok >= CAM_STOP_N and cam_lat is not None and float(odo_lat) < CAM_STOP_ODO_MAX_M:
        return float(cam_lat)
    return float(odo_lat)


def correction_from_camera(cam_lats, odo_lat, target_m, tol=TOL_LAT_M):
    """Correction leg from the median of the camera lateral fits in the stand (odometry if there are none)."""
    lat = float(sorted(cam_lats)[len(cam_lats) // 2]) if cam_lats else float(odo_lat)
    return correction_leg(lat, target_m, tol), lat


def parse_speeds(text):
    speeds = [float(v) for v in str(text).split(',') if v.strip()]
    if not speeds:
        raise ValueError('TRIM_TRANSIT_SPEEDS is empty')
    for v in speeds:
        if not (-0.60 <= v <= -0.25):      # below about 0.25 m/s the robot barely moves (dead zone)
            raise ValueError('TRIM_TRANSIT_SPEEDS: each speed in [-0.60, -0.25] m/s')
    return speeds
