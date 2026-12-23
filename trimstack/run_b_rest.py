"""Run B, switch value TRIM_RUN_B=rest (DEVELOPMENT, default off): the rest pose only, from the live continuation.

The hook starts the rest feeder (rest_feet.GateFeeder) at the feet gate (the continuation sets wrist_req_done when the gate
opens), feeds it every tick with the bus row, the depth frame on its own tick, and stops at the first accepted record or the
gate's 'not measured'. Plan steps are never entered: the flow state is 'rest_only' from the start and the hook does nothing
after the result. The arm is held by the run's arm start setting (TRIM_INSERT_ARM_T), not by this module.

Every event goes to the continuation log (cont.log) with the time, the policy's attitude at the gate (fused IMU quaternion),
the odometry used, the feeder's reason text and the record or refusal."""
import numpy as np

from . import rest_feet as RF

SWITCH = 'rest'
FEEDING_MAX_S = 4.0 + 2.0      # the gate may sample up to 4 s after the feet gate; the arm must not start before this (plus margin)


def make_rest_hook(cont, root):
    """Returns the hook for Continuation.tick_hook. cont: the continuation (for log and gate flag); root: TRIM_ROOT."""
    st = {'state': 'waiting_gate', 'feeder': None, 'gate_t': None, 'q_gate': None, 'odo': None, 'last_reason': None,
          'record': None}

    def log(msg):
        if hasattr(cont, 'log'):
            cont.log('run B rest: ' + msg)

    def hook(t, joints, leg_done, state, sensors):
        if st['state'] in ('accepted', 'not_measured', 'start_failed', 'feeder_error'):
            return
        if st['state'] == 'waiting_gate':
            if not getattr(cont, 'wrist_req_done', False) or sensors is None:
                return
            import os
            arm_t = float(os.environ.get('TRIM_INSERT_ARM_T', '2.0'))
            if arm_t < FEEDING_MAX_S:
                st.update(state='start_failed')
                log('start refused: the arm may start at %.2f s after take-over, inside the %.1f s measurement window (set TRIM_INSERT_ARM_T later)' % (arm_t, FEEDING_MAX_S))
                return
            if sensors.get('imu') is None or sensors.get('odometry_xy') is None:
                st.update(state='start_failed'); log('start refused: attitude or odometry missing at the gate')
                return
            odo = np.asarray(sensors['odometry_xy'], float)
            st.update(q_gate=np.asarray(sensors['imu'], float), gate_t=float(t), odo=odo)
            try:
                st['feeder'] = RF.GateFeeder(st['q_gate'], st['gate_t'], float(-odo[0]), odo, root)
            except (ValueError, TypeError) as exc:
                st['state'] = 'start_failed'; log('start refused: %s: %s' % (type(exc).__name__, exc)); return
            st['state'] = 'feeding'
            log('gate open at %.3f s; policy attitude at the gate (wxyz) %s; odometry_xy %s; b_range %.4f'
                % (float(t), np.round(st['q_gate'], 6).tolist(), np.round(odo, 4).tolist(), -odo[0]))
            return
        # feeding
        if sensors is None:
            return
        row = np.concatenate([np.asarray(joints, float), np.asarray(sensors['rates'], float),
                              np.asarray(sensors['gyro'], float), np.asarray(sensors['accel'], float), np.zeros(2)])
        try:
            out = st['feeder'].tick(float(t), row, sensors.get('depth'), sensors.get('depth_t'))
        except Exception as exc:            # a feeder error ends the rest step by name, never silently
            st['state'] = 'feeder_error'; log('rest feeder error at %.3f s: %s: %s' % (float(t), type(exc).__name__, exc))
            return
        reason = st['feeder'].reason
        if reason != st['last_reason']:
            st['last_reason'] = reason
            log('feeder at %.3f s: %s' % (float(t), reason))
        if out is None:
            return
        if out == 'not measured':
            st['state'] = 'not_measured'; log('rest pose not measured at %.3f s: %s' % (float(t), reason))
            return
        st['state'] = 'accepted'; st['record'] = dict(out)
        log('rest pose accepted at %.3f s: %s' % (float(out.get('t', t)), {k: out[k] for k in ('x', 'y', 'z', 'yaw', 'sigma') if k in out}))
        log('flow: the plan is not entered (rest only); arm held by the run setting')

    hook.state = lambda: st['state']
    hook.record = lambda: st['record']
    return hook
