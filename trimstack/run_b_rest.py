"""Run B, switch value TRIM_RUN_B=rest (DEVELOPMENT, default off): the rest pose only, from the live continuation.

Its own mode (carry.insert_timing_rules): the arm is never started, the run ends at takeover + TRIM_RUN_B_REST_S.
The hook starts the rest feeder (rest_feet.GateFeeder) at the feet gate, feeds it every tick with the bus row and the depth
frame on its own tick (full 540 x 960 by default; TRIM_RUN_B_DEPTH=half gives the 270 x 480 carry frame), and keeps the
result. Whatever the feeder does, the run continues standing until its end time. At the end time the hook writes one summary
line with the result: accepted / not measured / start failed / feeder error / no result (gate not reached), and the time
after the gate. Per tick from takeover to the end, the policy attitude (fused IMU quaternion, yaw in degrees, gyro) goes to
TRIM_RUN_B_STAND_LOG (npz) when that variable is set. The truth yaw is not read here (policy side only); it is taken from
the run's trajectory file in the analysis."""
import os

import numpy as np

from . import rest_feet as RF

SWITCH = 'rest'
FINAL_STATES = ('accepted', 'not_measured', 'no_leg_load', 'start_failed', 'feeder_error')
LABEL = {'no_leg_load': 'leg load gives no position at the gate', 'accepted': 'accepted', 'not_measured': 'not measured', 'start_failed': 'start failed',
         'feeder_error': 'feeder error', 'waiting_gate': 'no result (gate not reached)', 'feeding': 'no result (feeding at the end)'}


def yaw_deg(q):
    w, x, y, z = [float(v) for v in q]
    return float(np.degrees(np.arctan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))))


def make_rest_hook(cont, root, plan_follows=False, stand=None):
    """Returns the hook for Continuation.tick_hook. cont: the continuation (log, takeover t0, hold_s); root: TRIM_ROOT.
    plan_follows: True when run_b_live goes on with the record (TRIM_RUN_B=1); changes one log line only.
    stand: run_b_parts.RestStand (standstill and height from the legs at the record) or None."""
    st = {'state': 'waiting_gate', 'feeder': None, 'gate_t': None, 'q_gate': None, 'odo': None, 'last_reason': None,
          'record': None, 'summary': False, 'stand': [], 'result_t': None, 'frames': []}
    full_res = os.environ.get('TRIM_RUN_B_DEPTH', 'full') != 'half'

    def log(msg):
        if hasattr(cont, 'log'):
            cont.log('run B rest: ' + msg)

    def summary(t, t_end):
        st['summary'] = True
        rt = st['result_t']
        when = 'no result time' if rt is None else 'result at %.3f s' % rt
        after = None if (rt is None or st['gate_t'] is None) else rt - st['gate_t']
        line = 'result: %s; %s; gate at %s s, %s s after the gate; run end %.3f s' % (
            LABEL.get(st['state'], st['state']), when, '%.3f' % st['gate_t'] if st['gate_t'] is not None else 'none',
            '%.3f' % after if after is not None else 'none', t_end)
        if st['record'] is not None:
            line += '; record %s' % {k: round(float(st['record'][k]), 4) for k in ('x', 'y', 'z', 'yaw') if k in st['record']}
        fr = st['frames']
        if fr:
            shapes = sorted(set(sh for _, sh in fr))
            line += '; depth frames to the feeder: %d, shapes %s, first %.3f s, last %.3f s' % (len(fr), shapes, fr[0][0], fr[-1][0])
            dropped = getattr(st['feeder'], 'dropped', None)
            if dropped is not None:
                line += '; dropped by the feeder %s' % dict(dropped)
        else:
            line += '; depth frames to the feeder: 0'
        log(line)
        path = os.environ.get('TRIM_RUN_B_STAND_LOG')
        if path and st['stand']:
            a = np.asarray(st['stand'], float)
            try:
                np.savez(path, t=a[:, 0], imu_quat=a[:, 1:5], yaw_deg=a[:, 5], gyro=a[:, 6:9])
            except OSError as exc:
                log('stand log not written (%s): %s' % (path, exc))

    def hook(t, joints, leg_done, state, sensors):
        t0 = getattr(cont, 't0', None)
        t_end = None if t0 is None or getattr(cont, 'hold_s', None) is None else float(t0) + float(cont.hold_s)
        if sensors is not None and sensors.get('imu') is not None and not st['summary'] and t0 is not None:
            q = np.asarray(sensors['imu'], float)
            gyro = np.asarray(sensors['gyro'], float)
            st['stand'].append([float(t), q[0], q[1], q[2], q[3], yaw_deg(q), gyro[0], gyro[1], gyro[2]])
        if t_end is not None and not st['summary'] and float(t) >= t_end - 1e-9:
            summary(float(t), t_end)
        if st['state'] in FINAL_STATES:
            return
        if st['state'] == 'waiting_gate':
            if not getattr(cont, 'wrist_req_done', False) or sensors is None:
                return
            if sensors.get('imu') is None or sensors.get('odometry_xy') is None:
                note = sensors.get('odometry_note')
                if sensors.get('imu') is not None and note:
                    from .legload import is_rule
                    if is_rule(note):      # no foot stood firmly: a rule of ours. Every other reason of the leg load is an error of the program and stays start_failed
                        st.update(state='no_leg_load', start_why=str(note)); log('leg load: no position at the gate: ' + st['start_why'])
                        return
                st['start_why'] = 'attitude missing at the gate' if sensors.get('imu') is None else 'leg load: %s' % note if note else 'odometry missing at the gate'
                st.update(state='start_failed'); log('start refused: ' + st['start_why'])
                return
            odo = np.asarray(sensors['odometry_xy'], float)
            st.update(q_gate=np.asarray(sensors['imu'], float), gate_t=float(t), odo=odo)
            try:
                st['feeder'] = RF.GateFeeder(st['q_gate'], st['gate_t'], float(-odo[0]), odo, root, full_res=full_res, **({} if stand is None else {'stand': stand}))
            except (ValueError, TypeError) as exc:
                st['state'], st['start_why'] = 'start_failed', '%s: %s' % (type(exc).__name__, exc); log('start refused: ' + st['start_why']); return
            st['state'] = 'feeding'; cont.gate_open = float(t)
            if sensors.get('program_xy') is not None:
                log('position at the gate: y %.4f m from the leg load is used; the program itself has x %.4f, y %.4f m (y not used)' % (odo[1], *sensors['program_xy']))
            log('gate open at %.3f s; policy attitude at the gate (wxyz) %s; odometry_xy %s (y from the %s); b_range %.4f; depth %s; window of the edge points %s, declared bound x %.1f, y %.1f mm'
                % (float(t), np.round(st['q_gate'], 6).tolist(), np.round(odo, 4).tolist(), 'walking program' if sensors.get('program_xy') is None else 'leg load', -odo[0],
                   '540x960' if full_res else '270x480', RF.RP.EDGE_WINDOW, *(1e3 * RF.declared_bound()[k] for k in 'xy')))
            return
        # feeding
        if sensors is None:
            return
        if sensors.get('depth') is not None:
            dt = sensors.get('depth_t')
            st['frames'].append((float(t) if dt is None else float(dt), tuple(np.shape(sensors['depth']))))
        row = np.concatenate([np.asarray(joints, float), np.asarray(sensors['rates'], float),
                              np.asarray(sensors['gyro'], float), np.asarray(sensors['accel'], float), np.zeros(2)])
        try:
            out = st['feeder'].tick(float(t), row, sensors.get('depth'), sensors.get('depth_t'))
        except Exception as exc:            # a feeder error ends the rest step by name; the run stands on to its end
            st['state'] = 'feeder_error'; st['result_t'] = float(t)
            log('rest feeder error at %.3f s: %s: %s' % (float(t), type(exc).__name__, exc))
            return
        reason = st['feeder'].reason
        if reason != st['last_reason']:
            st['last_reason'] = reason
            log('feeder at %.3f s: %s' % (float(t), reason))
        if out is None:
            return
        if out == 'not measured':
            st['state'] = 'not_measured'; st['result_t'] = float(t)
            log('rest pose not measured at %.3f s: %s' % (float(t), reason))
            return
        st['state'] = 'accepted'; st['record'] = dict(out); st['result_t'] = float(out.get('t', t))
        log('rest pose accepted at %.3f s: %s' % (float(out.get('t', t)), {k: out[k] for k in ('x', 'y', 'z', 'yaw', 'sigma') if k in out}))
        if stand is not None:
            log('stand at the record: %s' % {k: out[k] for k in ('still_first', 'still_since', 'still', 'z_source', 'z_fixed', 'soles', 'heights_refused') if k in out})
        log('flow: the record goes to the plan' if plan_follows else
            'flow: the plan is not entered (rest only); the arm is not started (rest mode), standing until the run end')

    hook.state = lambda: st['state']
    hook.record = lambda: st['record']
    hook.gate_t = lambda: st['gate_t']
    hook.stand = lambda: None if stand is None else stand.log()
    hook.why = lambda: st.get('start_why', '') if st['state'] in ('start_failed', 'no_leg_load') else '' if stand is None or st['state'] != 'not_measured' or not stand.why else stand.why      # what the robot itself says about it
    hook.summary_done = lambda: st['summary']
    return hook
