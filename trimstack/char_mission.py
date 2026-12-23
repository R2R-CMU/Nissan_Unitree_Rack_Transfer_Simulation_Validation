"""Loaded locomotion characterisation, policy side (TRIM_CHAR, development only).

After the carry's withdrawal the policy backs straight out on its own head-depth rack-front range until it reaches
BACK_RANGE_M, settles, runs one scripted segment from the schedule, holds, and ends the trial. The commands come from
the schedule and the policy's own odometry, IMU heading and head depth. This module reads only sensor packets and
design data; the evaluation side is a separate module that the policy never loads.
"""
import itertools

import numpy as np

from .carry import TransferMission
from .char_schedule import parse, BACK_RANGE_M, SETTLE_S, HOLD_S, BACK_TIMEOUT_S, TURN_TOL_RAD, TURN_HOLD_S
import os as _os
ODO_BACK_M = float(_os.environ.get('TRIM_CHAR_ODO_M', '2.0'))   # odometry back-out distance for TRIM_CHAR_START=odo (development)
if not (0.5 <= ODO_BACK_M <= 4.0):
    raise ValueError('TRIM_CHAR_ODO_M must be 0.5..4.0 m (odometry back-out)')
if _os.environ.get('TRIM_CHAR_START', '') not in ('', 'odo'):
    raise ValueError('TRIM_CHAR_START must be unset or odo')
from .locomotion import wrap, BACK_SPEED
from .navigation import STAND_S, rack_front_gap, AISLE_HI, AISLE_MIN_GROUP_M
from . import navigation as _NAV
from .unloaded_dock import rack_front


def _step_name(step):
    if step[0] == 'st': return 'stand %.2f s' % step[2]
    if step[0] == 'lt': return 'sideways %+.2f m/s for %.2f s' % (step[1], step[2])
    if step[0] == 'bk': return 'reverse %.2f m/s for %.2f s' % (-step[1], step[2])
    return 'forward %.2f m/s for %.2f s' % (step[1], step[2])


class CharMission(TransferMission):
    """Transfer mission whose post-withdrawal stage is the characterisation segment (no destination approach)."""

    def __init__(self, root, weights, dest_slot='D01'):
        super().__init__(root, weights, dest_slot=dest_slot)
        import os
        self.char = parse(os.environ['TRIM_CHAR'])
        self.range_target = BACK_RANGE_M
        self.char_done = False
        self.char_vis = None
        self.cs = None
        self.cfail = ''
        self.pending = []

    def start(self, quat, range_true, y, range_gate, joints):
        """Same seeding as the transfer (nominal dock design data), then stand and the odometry step to the observe range."""
        self._new_skill(quat, -float(range_true), float(y), float(range_gate), 0., joints)
        back = float(range_gate) - float(range_true)
        self.plan = [('stand', STAND_S)] + ([('step_back_odo', back)] if back > .05 else [])
        self.stage = 'leg2_skill'
        return self._event('Carry leg 2 start')

    def _start_dest(self):
        """Plan exhausted: begin the visual back-out (the transfer's destination approach is not used here).
        TRIM_CHAR_STAND=1 (development, approved): no back-out; stand at the dock, then the scripted hold."""
        import os
        sk = self.skill
        if os.environ.get('TRIM_CHAR_STAND', '0') == '1':
            self.cs = dict(t0=self.ms * .001, settle_t=self.ms * .001, seg_t=None, target=None, ok_t=None, hold_t=None)
            self.stage = 'char_settle'
            self._emit_bo = True            # queued in _char_step (its pending reset would drop it here)
            return self._event('Char back-out start')
        import os
        if os.environ.get('TRIM_CHAR_START', '') == 'odo':
            # Steering-study start (development, default off): back out by policy odometry, no rack fit needed.
            self.cs = dict(t0=self.ms * .001, settle_t=None, seg_t=None, target=None, ok_t=None, hold_t=None,
                           yaw_hold=float(sk.yaw_u), odo_p0=None, odo_fwd=None)
            self.stage = 'char_back_odo'
            return self._event('Char back-out start')     # same name as the visual back-out: the evaluator keys on it
        sk._begin('vis_back', distance=99., r0=None, r=None, last_hit=None, travel=0.)
        sk.prim['yaw_hold'] = float(sk.yaw_u)
        self.cs = dict(t0=self.ms * .001, settle_t=None, seg_t=None, target=None, ok_t=None, hold_t=None)
        self.stage = 'char_back'
        return self._event('Char back-out start')

    def pop_char_visual(self):
        v, self.char_vis = self.char_vis, None
        return v

    def step(self, t, joints, rates, gyro, accel, depth, frame_s, rgb=None, walk_K=None):
        if self.stage.startswith('char'):
            # the characterisation fits read navigation.WALK_K for this tick only (same contract as Mission.step)
            prev = _NAV.WALK_K
            _NAV.WALK_K = walk_K
            try:
                return self._char_step(t, joints, rates, gyro, accel, depth)
            finally:
                _NAV.WALK_K = prev
        return super().step(t, joints, rates, gyro, accel, depth, frame_s, rgb, walk_K=walk_K)

    # ---- characterisation stage -------------------------------------------
    def _char_step(self, t, joints, rates, gyro, accel, depth):
        self.ms = int(round(t * 1000))
        self.gyro_buf = (self.gyro_buf + [np.asarray(gyro, float)])[-20:]
        self.accel_buf = (self.accel_buf + [np.asarray(accel, float)])[-20:]
        sk = self.skill
        status = dict(stage=self.stage, event=None, fail=False, done=False, reason='')
        self.pending = []
        if getattr(self, '_emit_bo', False):
            self.pending.append('Char back-out complete')
            self._emit_bo = False
        if depth is not None and self.stage in ('char_seg', 'char_hold'):
            self._char_fit(joints, depth)
        fallen = False
        if self.ms % 20 == 0 and self.ms > 0:
            *_, fallen = sk.block(joints, rates, np.asarray(self.gyro_buf, float), np.asarray(self.accel_buf, float),
                                  round(t, 6), override=self._char_twist, depth=depth)
        if fallen and not self.cfail:
            self.cfail = 'fall (sensor tilt)'
        if self.cfail:
            self.stage = 'failed'
            status.update(fail=True, reason=self.cfail, event=self._event('Char failed'))
            return np.zeros(43), status
        if self.pending:
            status['event'] = self._event(self.pending.pop(0))
        if self.char_done:
            status['done'] = True
        return self._torque(sk.job.targetq.copy(), joints, rates), status

    def _char_twist(self, heading, t):
        """Body twist for the current characterisation stage. Called by the skill block at 20 ms."""
        sk, cs, zero = self.skill, self.cs, np.zeros(3)
        if self.stage == 'char_back_odo':
            if cs['odo_p0'] is None:
                cs['odo_p0'] = np.array(sk.p[:2], float)
                cs['odo_fwd'] = np.array(sk._fwd(), float)
            travelled = -float((np.array(sk.p[:2], float) - cs['odo_p0']) @ cs['odo_fwd'])
            if travelled >= ODO_BACK_M:
                cs['settle_t'] = t
                self.stage = 'char_settle'
                self.pending.append('Char back-out complete')
                return zero
            if t - cs['t0'] > BACK_TIMEOUT_S:
                self.cfail = 'back-out odometry timeout'
                return zero
            err = wrap(cs['yaw_hold'] - sk.yaw_u)
            return np.array([-BACK_SPEED, 0., np.clip(1.2 * err, -.3, .3)])
        if self.stage == 'char_back':
            p = sk.prim
            if p is None or p.get('kind') != 'vis_back':
                self.cfail = 'back-out: rack front lost'
                return zero
            r = p.get('r')
            # Back-out log: the policy's own range and commanded speed at each block (sensor-side only).
            self.char_vis = dict(t=round(float(t), 3), in_view=r is not None, range=None if r is None else round(float(r), 4),
                                 y=None, heading=round(float(sk.yaw_u), 4), stage='back', cmd_vx=0., cmd_wz=0.)
            if r is None:
                if t - cs['t0'] > BACK_TIMEOUT_S:
                    self.cfail = 'back-out: no rack-front fit'
                return zero
            if r >= self.range_target:
                cs['settle_t'] = t
                self.stage = 'char_settle'
                self.pending.append('Char back-out complete')
                return zero
            if t - cs['t0'] > BACK_TIMEOUT_S:
                self.cfail = 'back-out timeout'
                return zero
            err = wrap(p['yaw_hold'] - sk.yaw_u)          # straight out: heading held, no lateral command
            cmd = np.array([-BACK_SPEED, 0., np.clip(1.2 * err, -.3, .3)])
            self.char_vis['cmd_vx'] = float(cmd[0])      # the twist actually returned to the network
            self.char_vis['cmd_wz'] = float(cmd[2])
            return cmd
        if self.stage == 'char_settle':
            if t - cs['settle_t'] < SETTLE_S:
                return zero
            self._begin_segment(t)
        if self.stage == 'char_seg':
            return self._seg_twist(t)
        if self.stage == 'char_hold':
            if t - cs['hold_t'] >= HOLD_S:
                self.stage = 'char_done'
                self.char_done = True
                self.pending.append('Char hold complete')
            return zero
        return zero

    def _begin_segment(self, t):
        sk, cs, spec = self.skill, self.cs, self.char
        sk._begin('char_seg')                 # not a vis_back primitive: the skill's own rack fit stays off
        cs.update(seg_t=t, ok_t=None)
        cs['target'] = float(sk.yaw_u + spec['angle']) if spec['kind'] == 'turn' else None
        self.stage = 'char_seg'
        self.pending.append('Char segment start')

    def _end_segment(self, t, ok):
        self.cs['hold_t'] = t
        self.stage = 'char_hold'
        self.pending.append('Char segment complete' if ok else 'Char segment stalled')

    def _seg_twist(self, t):
        sk, cs, spec = self.skill, self.cs, self.char
        if spec['kind'] == 'seq':
            steps = spec['steps']
            if cs.get('seq_t0') is None:
                # Integer-millisecond step ends from the segment start. The step-1 event is queued for the next
                # block: this block already carries 'Char segment start' and only one event is emitted per block.
                cs.update(seq_t0=t, seq_i=0, seq_ends=list(itertools.accumulate(round(x[2] * 1000) for x in steps)),
                          seq_queue='Char seq step 1 start: %s' % _step_name(steps[0]))
            elif cs.get('seq_queue'):
                self.pending.append(cs.pop('seq_queue'))
            el = round((t - cs['seq_t0']) * 1000)
            i = next((k for k, e in enumerate(cs['seq_ends']) if el < e), None)
            if i is None:
                self._end_segment(t, True)               # no extra event: 'Char segment complete' is the end
                return np.zeros(3)
            if i != cs['seq_i']:
                cs['seq_i'] = i
                self.pending.append('Char seq step %d start: %s' % (i + 1, _step_name(steps[i])))
            if steps[i][0] == 'st': return np.zeros(3)
            if steps[i][0] == 'lt': return np.array([0., steps[i][1], 0.])
            return np.array([steps[i][1], 0., 0.])                        # fw (positive) or bk (negative)
        if spec['kind'] == 'pre':
            el = t - cs['seg_t']
            if el >= spec['budget']:
                self._end_segment(t, True)
                return np.zeros(3)
            if el < spec['pre']:
                return np.array([0., spec['vy'], 0.])    # lateral lead-in, zero forward
            return np.array([spec['vx'], 0., spec['wz']])
        if spec['kind'] in ('walk', 'walkl', 'hold'):
            if t - cs['seg_t'] >= spec['sec']:
                self._end_segment(t, True)
                return np.zeros(3)
            if spec['kind'] == 'hold':
                return np.zeros(3)                  # control: stationary for the same time as a segment
            if spec['kind'] == 'walkl':
                return np.array([spec['vx'], spec['vy'], spec['wz']])
            return np.array([spec['vx'], 0., spec['wz']])
        err = cs['target'] - sk.yaw_u          # unwrapped heading: a turn beyond pi keeps its sign
        if abs(err) < TURN_TOL_RAD:
            if cs['ok_t'] is None:
                cs['ok_t'] = t
            if t - cs['ok_t'] >= TURN_HOLD_S:
                self._end_segment(t, True)
            return np.zeros(3)                 # inside the tolerance band: no command (no overshoot)
        cs['ok_t'] = None
        if t - cs['seg_t'] > spec['budget']:
            self._end_segment(t, False)
            return np.zeros(3)
        # Proportional yaw with the planner's minimum step (0.2 rad/s, as navigation's TURN_FIX), capped at the rate.
        mag = min(spec['rate'], max(2.0 * abs(err), 0.2))
        return np.array([0., 0., float(np.sign(err)) * mag])

    def _char_fit(self, joints, depth):
        """Policy's own visual estimate during the segment: rack-front range and aisle lateral edge (logged, never used
        to command). Head depth and encoders only."""
        sk = self.skill
        vd = sk.vd
        vd.qpos[:] = 0.
        vd.qpos[2] = sk.height
        vd.qpos[3:7] = sk.quat
        vd.qpos[7:] = joints
        hit = rack_front(self.m, vd, depth, sk.last_range, sk.last_bias, noise_spec=sk.noise_spec, K=_NAV.WALK_K)
        y = None
        if hit is not None:
            gap = rack_front_gap(self.m, vd, depth, float(hit[0]), float(hit[1]), hi=AISLE_HI,
                                 min_group_m=AISLE_MIN_GROUP_M, noise_spec=sk.noise_spec, K=_NAV.WALK_K)
            if gap is not None:
                y = float(self.src_edge - gap[2])
        self.char_vis = dict(t=round(float(self.ms * .001), 3), in_view=hit is not None,
                             range=None if hit is None else round(float(hit[0]), 4), y=None if y is None else round(y, 4),
                             heading=round(float(sk.yaw_u), 4))
