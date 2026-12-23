"""Whole-path stop check without physics (2026-12-23): the real TransferMission._start_dest sets a real DestApproach under
the close-out launch environment; the approach is then driven at 1 kHz with (a) the SENT twist read from the tick output,
(b) rack fits only on 100 ms ticks (10 Hz camera), (c) joint rates non-zero while the base moves, and (d) a plant whose
range falls with the sent forward speed and then coasts by COAST_M over about 2 s after the brake.
Run: python -m trimstack.repro_stops COAST_M [LATERAL_M]. Prints one RESULT line."""
import os, sys, json, math
import numpy as np
from unittest import mock
from trimstack import navigation as nav, carry, policy as P

COAST = float(sys.argv[1]) if len(sys.argv) > 1 else 0.084
SWAY_RUN = os.environ.get('REPRO_SWAY_RUN', '')          # recorded sway: a run folder with bus.npz and ctrl_log.json
if SWAY_RUN:
    _bus = np.load(os.path.join(SWAY_RUN, 'bus.npz'))['sensors']
    _rows = json.load(open(os.path.join(SWAY_RUN, 'ctrl_log.json')))['rows']
    _prev, _tb = 0.0, None
    for _r in _rows:
        if _r.get('stage') != 'dest_approach':
            continue
        _sp = _r.get('speed') or 0.0
        if _prev > 0.1 and _sp == 0.0:
            _tb = _r['t']                                # last brake of the recorded run (its own stop)
        _prev = _sp
    _b = int(_tb * 1000)
    _pre = _bus[_b - 1500:_b]                            # recorded walk before the brake
    _coast = _bus[_b:_b + 900]                           # recorded coast after the brake (0.9 s, camera-quiet at 0.78 to 0.88 s)
    _stand = _bus[_b + 1000:_b + 6000]                   # recorded stand from 1.0 s after the brake (looped)
COAST_TICKS = 900                                     # recorded coasts end their camera motion at 0.78 to 0.88 s
LAT_TRUE = float(sys.argv[2]) if len(sys.argv) > 2 else 0.02
d = nav.DestApproach(os.environ['TRIM_ROOT'], 'S15', os.environ['TRIM_MODELS'], 0.80, LAT_TRUE)
M = carry.TransferMission
mission = object.__new__(M); mission.dest = d; mission.carry = None
with mock.patch.object(nav.Mission, '_start_dest', lambda s: None):
    M._start_dest(mission)
truth = {'r': 0.80, 'coast_left': 0.0, 'was_moving': False, 'brake_r': None}
def fake_gap(m, dd, depth, last_range, bias, **kw):
    return (truth['r'], 0.05, -0.17, 50, {})
t_end, sent_zero_after_move, out = 30.0, None, {}
with mock.patch.object(nav, 'rack_front_gap', fake_gap):
    k = 0
    while True:
        k += 1; t = k * 0.001
        # the coast after a brake is spread over about 2 s (2000 ticks)
        moving_cmd = float(out.get('_vx', 0.0)) > 0.0
        if moving_cmd:
            truth['was_moving'] = True
            truth['r'] -= float(out['_vx']) * 0.001
        st = getattr(d, '_co_st', None)
        if truth['brake_r'] is None and st is not None and st.stage == 'braking':
            truth['brake_r'] = truth['r']; truth['coast_left'] = COAST     # the close-out's own brake, not a start transient
            truth['brake_k'] = k
        if truth['coast_left'] > 0:
            step = min(COAST / COAST_TICKS, truth['coast_left']); truth['r'] -= step; truth['coast_left'] -= step
        rates = np.zeros(43); gyro = np.zeros(3)
        if SWAY_RUN:
            if not truth['was_moving'] or truth['brake_r'] is None:
                src = _pre[(k - 1) % len(_pre)]
            elif k - truth.get('brake_k', k) < len(_coast):
                src = _coast[k - truth['brake_k']]
            else:
                src = _stand[(k - truth['brake_k'] - len(_coast)) % len(_stand)]
            rates = np.array(src[43:86], float); gyro = np.array(src[86:89], float)
        elif moving_cmd or truth['coast_left'] > 0:
            rates[0] = 0.3                              # the base is moving: not quiet
        depth = np.zeros((4, 4)) if k % 100 == 0 else None    # rack camera at 10 Hz
        s = P.Sample(t, np.zeros(43), rates, gyro, np.array([0., 0., 9.81]), None, depth, t if depth is not None else None)
        tau, _, _, reason, info = d.tick(s)
        if depth is not None:                     # the speed command is updated on camera ticks and held between them
            out = {'_vx': float(info['twist'][0]) if isinstance(info, dict) and info.get('twist') is not None else 0.0}
        if os.environ.get('REPRO_TRACE') and k % 250 == 0:
            print('TRACE', round(t, 2), getattr(d, '_co_st', None) and d._co_st.stage, d.stage, round(float(out['_vx']), 3), round(float(truth['r']), 4), (d.info or {}).get('dest_fit') if isinstance(getattr(d, 'info', None), dict) else None)
        _st = getattr(d, '_co_st', None)
        _cs = _st.stage if _st else None
        if os.environ.get('REPRO_TRACE_REST') and _st is not None and _cs == 'rest' and k % 100 == 0:
            print('REST', round(t, 2), len(_st.rest_frames), _st.rest_t0, 'range0', _st.rest_range0, 'truth', round(truth['r'], 4), 'coast_left', round(truth['coast_left'], 4))
        if _cs != truth.get('_last_stage'):
            truth.setdefault('stages', []).append([round(t, 3), _cs]); truth['_last_stage'] = _cs
        if getattr(d, 'dock_rest', False) and 'done_t' not in truth:
            truth['done_t'] = t
        if (getattr(d, 'dock_rest', False) and t - truth['done_t'] >= 2.2) or reason or t >= t_end:
            break
res = dict(settle=(getattr(d, 'info', None) or {}).get('settle'), stages=truth.get('stages'), coast=COAST, lateral_true=LAT_TRUE, brake_r=truth['brake_r'], brake_t=(truth.get('brake_k', 0) * 0.001) if truth.get('brake_k') else None, truth_range=round(truth['r'], 4),
           dock_rest=bool(getattr(d, 'dock_rest', False)), reason=reason or getattr(d, 'reason', ''), t_end=round(t, 3),
           closeout_stage=getattr(getattr(d, '_co_st', None), 'stage', None), stage=d.stage,
           stance_reached_t=(d.info or {}).get('stance_reached_t') if isinstance(getattr(d, 'info', None), dict) else None)
print('RESULT ' + json.dumps(res, default=str))
