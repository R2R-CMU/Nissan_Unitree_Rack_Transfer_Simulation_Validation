"""Scripted reproduction (no physics) of the 9001 close-out run at 46 to 50 s: the robot stops 8 cm short of the goal
(stop range 0.459, yaw bias 0.05), fits keep arriving, and the rest test is either quiet (no sway), jittering in
heading, or flickering between quiet and moving. Prints the close-out stage per second and the final decision.
Run: python -m trimstack.repro_settle MODE  (MODE in quiet, jitter, flicker)."""
import os, sys, json, random
import numpy as np
from unittest import mock
from trimstack import navigation as nav, carry, policy as P

MODE = sys.argv[1] if len(sys.argv) > 1 else 'quiet'
STOP_R = 0.459
rng = random.Random(7)
d = nav.DestApproach(os.environ['TRIM_ROOT'], 'S15', os.environ['TRIM_MODELS'], 0.80, 0.02)
M = carry.TransferMission
mission = object.__new__(M); mission.dest = d; mission.carry = None
with mock.patch.object(nav.Mission, '_start_dest', lambda s: None):
    M._start_dest(mission)
truth = {'r': 0.80, 'v_prev': 0.0, 'coast': 0.0, 'stopped_at': None, 'brake_r': None}
def fake_gap(m, dd, depth, last_range, bias, **kw):
    b = 0.05 + (rng.uniform(-0.015, 0.015) if MODE == 'jitter' else 0.0)
    return (truth['r'], b, -0.17, 50, {})
stages, t_end = [], 30.0
seen = None
with mock.patch.object(nav, 'rack_front_gap', fake_gap):
    k = 0
    while True:
        k += 1; t = k * 0.001
        v = float(getattr(d, '_co_speed', 0.0))
        if v > 0:
            truth['r'] -= v * 0.001
        if truth['v_prev'] > 0 and v == 0.0:
            truth['brake_r'] = truth['r']; truth['coast'] = truth['r'] - STOP_R
        if truth['coast'] > 0:
            step = min(0.012 * 0.001, truth['coast']); truth['r'] -= step; truth['coast'] -= step
        truth['v_prev'] = v
        rates = np.zeros(43); gyro = np.zeros(3)
        if MODE == 'flicker' and truth['brake_r'] is not None and (k // 150) % 2 == 1:
            rates[0] = 0.2                     # sway: quiet is False for 150 ms in every 300 ms
        s = P.Sample(t, np.zeros(43), rates, gyro, np.array([0., 0., 9.81]), None, np.zeros((4, 4)), t)
        _, _, _, reason, _ = d.tick(s)
        st = getattr(d, '_co_st', None)
        cur = st.stage if st else None
        if cur != seen:
            stages.append([round(t, 3), cur, round(truth['r'], 4)]); seen = cur
        if getattr(d, 'dock_rest', False) or reason or t >= t_end:
            break
out = dict(mode=MODE, stages=stages, final_stage=seen, dock_rest=bool(getattr(d, 'dock_rest', False)),
           reason=reason or getattr(d, 'reason', ''), t_end=round(t, 3), brake_r=truth['brake_r'], truth_range=round(truth['r'], 4))
print('RESULT ' + json.dumps(out, default=str))
