"""Schedule for the loaded locomotion characterisation (TRIM_CHAR, development only).

Pure parsing and constants. Imported by both the policy and the evaluator; it reads no simulator state.
  turn:<rad>:<rate>        in-place yaw of <rad> (signed) at a yaw-rate cap of <rate> rad/s
  walk:<vx>:<wz>:<sec>     body twist (vx m/s forward, wz rad/s) for <sec> seconds
"""
import os

TURN_BUDGET_S = 15.0      # s: a turn not complete by then is reported as stalled
TURN_TOL_RAD = 0.03       # rad: heading error that counts as complete
TURN_HOLD_S = 0.5         # s: the heading must stay inside TURN_TOL_RAD this long
SETTLE_S = 1.0            # s: still time at the back-out target, before the segment
HOLD_S = 2.0              # s: still time after the segment, then the trial ends
BACK_TIMEOUT_S = 40.0     # s: back-out budget (a fit never reaching the target is a failure)
BACK_RANGE_M = float(os.environ.get('TRIM_CHAR_RANGE', '1.8'))   # visual range target (m); 2.0 m is not reachable (fit lost at about 1.87 m)


def parse(text):
    parts = str(text).split(':')
    if parts[0] == 'turn' and len(parts) == 3:
        ang, rate = float(parts[1]), float(parts[2])
        if not (0.05 <= abs(ang) <= 5.0 and 0.2 <= rate <= 1.0):
            raise ValueError('turn schedule out of range (|angle| 0.05..5.0 rad, rate 0.2..1.0 rad/s)')
        # Budget: the 15 s default, or 2.5x the nominal time at the rate cap for large angles (a 270 deg turn at 0.42 rad/s
        # needs about 11 s even at the cap). Existing turn schedules keep the 15 s budget.
        return dict(kind='turn', angle=ang, rate=rate, budget=max(TURN_BUDGET_S, 2.5 * abs(ang) / rate))
    if parts[0] == 'walk' and len(parts) == 4:
        vx, wz, sec = float(parts[1]), float(parts[2]), float(parts[3])
        if not (abs(vx) <= 0.4 and abs(wz) <= 0.5 and 0. < sec <= 10.):
            raise ValueError('walk schedule out of range (|vx| <= 0.4, |wz| <= 0.5, 0 < sec <= 10)')
        return dict(kind='walk', vx=vx, wz=wz, sec=sec, budget=sec)
    if parts[0] == 'hold' and len(parts) == 2:     # control: zero twist for <sec>, no motion commanded
        sec = float(parts[1])
        if not (0. < sec <= 40.):   # long hold for creep-vs-time runs (development)
            raise ValueError('hold schedule out of range (0 < sec <= 40)')
        return dict(kind='hold', sec=sec, budget=sec)
    raise ValueError('TRIM_CHAR must be turn:<rad>:<rate>, walk:<vx>:<wz>:<sec> or hold:<sec>')
