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
    if str(text).startswith('seq:'):      # stepped sequence (short-step study, development): seq:<step>/<step>..., step = st:<T> | fw:<vx>:<T> | bk:<vx>:<T> | lt:<vy>:<T>
        steps = []
        for tok in str(text)[4:].split('/'):
            f = tok.split(':')
            if f[0] == 'st' and len(f) == 2 and 0. < float(f[1]) <= 3.:
                steps.append(('st', 0., float(f[1])))
            elif f[0] == 'fw' and len(f) == 3 and 0. < float(f[1]) <= 0.60 and 0. < float(f[2]) <= 2.:
                steps.append(('fw', float(f[1]), float(f[2])))
            elif f[0] == 'bk' and len(f) == 3 and 0. < float(f[1]) <= 0.60 and 0. < float(f[2]) <= 3.:
                steps.append(('bk', -float(f[1]), float(f[2])))          # reverse walk: vx = -speed
            elif f[0] == 'lt' and len(f) == 3 and abs(float(f[1])) <= 0.60 and 0. < float(f[2]) <= 3. and float(f[1]) != 0.:
                steps.append(('lt', float(f[1]), float(f[2])))           # sideways walk: vy = signed speed (+ = body left)
            else:
                raise ValueError('seq step out of range: %s (st:<T> T<=3; fw:<vx><=0.40>:<T><=2>; bk:<vx><=0.40>:<T><=3>; lt:<vy>:<T><=3>, |vy|<=0.40)' % tok)
        if not steps or len(steps) > 12:
            raise ValueError('seq needs 1..12 steps')
        return dict(kind='seq', steps=steps, budget=sum(x[2] for x in steps))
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
    if parts[0] == 'walkl' and len(parts) == 5:    # walk with a lateral term: walkl:<vx>:<vy>:<wz>:<sec> (steering study, development)
        vx, vy, wz, sec = float(parts[1]), float(parts[2]), float(parts[3]), float(parts[4])
        if not (abs(vx) <= 0.4 and abs(vy) <= 0.3 and abs(wz) <= 0.5 and 0. < sec <= 10.):
            raise ValueError('walkl schedule out of range (|vx| <= 0.4, |vy| <= 0.3, |wz| <= 0.5, 0 < sec <= 10)')
        return dict(kind='walkl', vx=vx, vy=vy, wz=wz, sec=sec, budget=sec)
    if parts[0] == 'pre' and len(parts) == 6:     # lateral lead-in then walk: pre:<vy>:<Tpre>:<vx>:<wz>:<sec> (steering study, development)
        vy, tpre, vx, wz, sec = (float(v) for v in parts[1:])
        if not (abs(vy) <= 0.3 and 0. < tpre <= 1.0 and abs(vx) <= 0.4 and abs(wz) <= 0.5 and 0. < sec <= 10.):
            raise ValueError('pre schedule out of range (|vy| <= 0.3, 0 < Tpre <= 1, |vx| <= 0.4, |wz| <= 0.5, 0 < sec <= 10)')
        return dict(kind='pre', vy=vy, pre=tpre, vx=vx, wz=wz, sec=sec, budget=tpre + sec)
    if parts[0] == 'hold' and len(parts) == 2:     # control: zero twist for <sec>, no motion commanded
        sec = float(parts[1])
        if not (0. < sec <= 40.):   # long hold for creep-vs-time runs (development)
            raise ValueError('hold schedule out of range (0 < sec <= 40)')
        return dict(kind='hold', sec=sec, budget=sec)
    raise ValueError('TRIM_CHAR must be turn:<rad>:<rate>, walk:<vx>:<wz>:<sec> or hold:<sec>')
