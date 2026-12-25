"""Sensor-only locomotion skill layer over the SONIC tracker (simulation development).

Inputs per 20 ms control block: 43 joint encoders, 43 joint rates, 20 pelvis gyro samples
and 20 accelerometer samples. Outputs: 43 position targets and the commanded body twist.
Primitives: walk_to, step_back, turn_in_place. Each finishes with a stop and a stance settle.

Odometry is leg kinematics on the controller's approach.xml model (encoders plus
robot kinematics) with a gyro-integrated heading. A stance ankle is held fixed in the
estimated frame until the other foot becomes the lower foot. No plant state, contacts,
part poses or evaluator files are read here. This module is not wired into approach.py.
"""
import json
import os
from pathlib import Path
from types import SimpleNamespace

import mujoco as mj
import numpy as np

from .unloaded import _model, sonic, SonicRackLocomotion
from .unloaded_dock import rack_front

SPEED = .10              # SONIC clips requested walking speed to at least 0.10 m/s.
WALK_SPEED = .20         # Characterized: 0.15 m/s forward did not progress in simulation; 0.20 walks.
BACK_SPEED = .20         # Characterized: -0.10 m/s gives no backward progress; -0.20 gives about 70 percent.
LEG_LOAD_RAW = os.environ.get('TRIM_LEG_LOAD') or '0'   # L2 leg-load odometry (lead/odofix PREREG_legload_L2): 0 off (default), 1 on, 2 refused
if LEG_LOAD_RAW not in ('0', '1', '2'):
    raise ValueError('TRIM_LEG_LOAD must be unset, 0, 1 or 2')
if LEG_LOAD_RAW == '2':
    raise RuntimeError('TRIM_LEG_LOAD=2 (leg-load odometry also in the control) is refused until the coordinator releases it')
LEG_LOAD_ON = LEG_LOAD_RAW == '1'
if LEG_LOAD_ON and os.environ.get('TRIM_DEST_ODO', '0') == '1':
    raise RuntimeError('TRIM_LEG_LOAD=1 with TRIM_DEST_ODO=1 is refused: the destination odometry updates every 1 ms tick, not every block')
if LEG_LOAD_ON:
    from .legload import LegLoad
MOVE_TIMEOUT = float(os.environ.get('TRIM_MOVE_TIMEOUT') or 2.0)   # v11 runs set 3.0 (the stop hold window is 2.1 s). Base watchdog, plus request-scaled time in _timeout. Never waits forever.
FORWARD_LEAD = .02       # Stop this far before the target while moving at SPEED.
YAW_TOL = .05            # Documented turn tolerance (rad), on the IMU-integrated heading.
TURN_KP = 1.5
TURN_KI = .8
TURN_WMAX = .42
VIS_LEAD = .03           # Visual stop lead (m).
VIS_LOST = .3            # Seconds without a rack-front fit before the step fails.
DT = .02
SETTLE_GYRO = .1
SETTLE_RATE = .2
SETTLE_HOLD = .5
SETTLE_TIMEOUT = 3.0
TILT_LIMIT = np.radians(25.)
TILT_HOLD = .1


def wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


def nav3_trace(rec):
    """dev/nav3 (env NAV3_TRACE=path): append one JSON record per call. Diagnostic only; no effect on control."""
    path = os.environ.get('NAV3_TRACE')
    if not path:
        return
    with open(path, 'a') as f:
        f.write(json.dumps(rec, default=lambda o: o.tolist() if hasattr(o, 'tolist') else float(o)) + '\n')


class LocoSkill:
    turn_wmax = None      # per-instance yaw-rate cap (experiment); None = module TURN_WMAX
    noise_spec = None      # policy-side nominal noise spec for plane bands (None = legacy fixed bands)

    left_roll = None      # the held left shoulder roll (None = off); written to SONIC's reference when TRIM_LEFT_REF_HOLD=1

    def __init__(self, root, weights, left_roll=None, shared=None):
        self.root = Path(root)
        self.left_roll = left_roll
        self.m = _model(self.root)
        self.d = mj.MjData(self.m)
        self.limbs = np.array([self.m.actuator(n).id for n in sonic.NAMES])
        if shared is not None:
            # TRIM_ONE_CONTROLLER: borrow the walker's SONIC job and network (one instance across stages).
            self.job = shared
            self.data = shared.data
            self.network = shared.network
        else:
            # Data view for the tracker; only joint and IMU state are written.
            self.data = SimpleNamespace(qpos=np.zeros(50), qvel=np.zeros(49))
            self.data.qpos[3] = 1.
            self.job = SimpleNamespace(model=self.m, data=self.data, targetq=np.zeros(43),
                                       kp=np.zeros(43), kd=np.zeros(43), leg_a=self.limbs[:12])
            self.job.targetq[self.limbs] = sonic.HOME
            from .left_rest import write_ref_roll
            write_ref_roll(self.job, self.m, left_roll)
            for i in range(43):
                n = self.m.actuator(i).name
                if i in self.job.leg_a:
                    continue
                if '_hand_' in n:
                    self.job.kp[i], self.job.kd[i] = 4.2, .052
                elif 'wrist' in n:
                    self.job.kp[i], self.job.kd[i] = 140, 3.5
                elif 'waist' in n:
                    self.job.kp[i], self.job.kd[i] = 420, 13
                else:
                    self.job.kp[i], self.job.kd[i] = 330, 9
            self.network = SonicRackLocomotion(self.job, weights)
            self.job.network = self.network
        self.feet = [self.m.body(s + '_ankle_roll_link').id for s in ('left', 'right')]
        self.soles = np.isin(self.m.geom_bodyid, self.feet) & (self.m.geom_type == mj.mjtGeom.mjGEOM_SPHERE)
        self.kin = mj.MjData(self.m)
        self.heading = 0.
        self.yaw_u = 0.       # unwrapped gyro heading, so a 180 degree turn keeps its sign
        self.quat = np.array([1., 0., 0., 0.])
        self.quat[:] = [1., 0., 0., 0.]
        self.p = np.zeros(2)
        self.height = .765
        self.stance = None
        self.anchor = None
        self.leg_load = LegLoad(self.m) if LEG_LOAD_ON else None
        self._leg_written = None
        self.t = 0.
        self.mode = 'idle'
        self.prim = None
        self.result = None
        self.fallen = False
        self.tilt_time = 0.
        self.events = []
        self.vd = mj.MjData(self.m)   # kinematic view for rack_front only
        self.arm_idx = np.array([i for i in range(43) if i not in self.job.leg_a and
                                 any(k in self.m.actuator(i).name for k in ('shoulder', 'elbow', 'wrist', '_hand_'))])
        self.last_joints = np.zeros(43)
        self.last_range = None
        self.last_bias = 0.
        self.visible_blocks = 0
        self.moving_blocks = 0

    # --- kinematics and odometry -------------------------------------------
    def _feet_relative(self, q43):
        """Ankle positions with the base at the origin in the estimated attitude."""
        k = self.kin
        k.qpos[:] = 0.
        k.qpos[3:7] = self.quat
        k.qpos[7:] = q43
        mj.mj_kinematics(self.m, k)
        feet = k.xpos[self.feet].copy()
        soles = k.geom_xpos[self.soles, 2] - self.m.geom_size[self.soles, 0]
        return feet, -soles.min()

    def _odometry(self, joints):
        """Hold the stance ankle fixed in the estimated frame; swap stance when the other ankle is lower.

        Known limit (simulation, see report): the planted ankle slides during backward
        steps, up to about 0.12 m/s p95, so this leg odometry drifts about 0.2 m over a
        0.26 m step. Do not use it alone for a stop near a rack.
        """
        if LEG_LOAD_ON and not self.leg_load.stopped and self._leg_written is not None and self.leg_load.prevF is not None:
            # The program set p from outside since its own last write (navigation writes ABSOLUTE visual positions): the leg load
            # takes the new value of each changed component (absolute, not a delta; review aff710b914db249b4 finding 2)
            changed = ~(np.abs(self.p - self._leg_written) <= 1e-12)      # a value that is not finite counts as changed: the leg load has no position then until the program writes a good one
            if np.any(changed):
                self.leg_load.p[changed] = self.p[changed]
        feet, self.height = self._feet_relative(joints)
        z = feet[:, 2]
        s = int(np.argmin(z)) if self.stance is None else self.stance
        if self.stance is not None and z[1 - s] < z[s] - .01:
            s = 1 - s
        if s == self.stance and self.anchor is not None:
            self.p = self.anchor - feet[s, :2]
        else:
            self.anchor = self.p + feet[s, :2]
            self.stance = s
        self.data.qpos[:2] = self.p
        self.data.qpos[2] = self.height
        if LEG_LOAD_ON and not self.leg_load.stopped:
            # L2 runs on the same block: last joint sample (joints), block torque = mean of the commands already returned (ring)
            if self.leg_load.prevF is None and not self.leg_load.rows:
                self.leg_load.reset(self.p)
            self.leg_load.update(self.quat, joints, self.leg_load.block_torque())
            self._leg_written = self.p.copy()     # what the program wrote in this block (outside writes are seen at the next block)

    def leg_load_position(self):
        """TRIM_LEG_LOAD=1: ([x of the program, y of the leg load], '') or (None, reason). Without a valid leg load there is no position; the program's y never takes its place."""
        why = 'no leg-load object' if self.leg_load is None else self.leg_load.unusable()
        return (None, why) if why else ([float(self.p[0]), float(self.leg_load.p[1])], '')

    def _fwd(self):
        return sonic.rotation(self.quat)[:2, 0].copy()

    # --- primitives --------------------------------------------------------
    def _begin(self, kind, **kw):
        self.prim = dict(kind=kind, p0=self.p.copy(), yaw0=self.heading, yaw_u0=self.yaw_u, t0=self.t, **kw)
        self.mode = 'moving'
        self.events.append((round(self.t, 3), kind))

    def step_back(self, distance):
        self._begin('step_back', distance=float(distance))

    def step_back_visual(self, distance, last_range):
        """Step back, stopping on head-depth rack-front distance. last_range seeds the gate."""
        self.last_range = float(last_range)
        self.last_bias = 0.
        self.hold_arms()
        self._begin('vis_back', distance=float(distance), r0=None, r=None, last_hit=None, travel=0.)

    def turn_in_place(self, angle):
        self._begin('turn', target=self.yaw_u + float(angle), I=0.)

    def hold_arms(self):
        """Hold the arms at their latest encoder readings (sensor-based, no plant pose)."""
        for i in self.arm_idx:
            self.job.targetq[i] = self.last_joints[i]
        from .left_rest import write_ref_roll     # TRIM_LEFT_REF_HOLD: the held roll is the reference, not the encoder value
        write_ref_roll(self.job, self.m, self.left_roll)

    def walk_to(self, x, y):
        """Walk to a point given in the body frame at the time of the call."""
        R = sonic.rotation(self.quat)[:2, :2]
        self._begin('walk_to', goal=self.p + R @ np.array([float(x), float(y)]))

    def _twist(self):
        p = self.prim
        if p['kind'] == 'step_back':
            travelled = -float((self.p - p['p0']) @ self._fwd())
            if travelled >= p['distance'] - FORWARD_LEAD:
                return np.zeros(3)
            return np.array([-BACK_SPEED, 0., 0.])
        if p['kind'] == 'vis_back':
            if p['r0'] is None:
                return np.zeros(3)          # waiting for the first rack-front fit; block() keeps moving
            if p['travel'] >= p['distance'] - VIS_LEAD:
                return np.zeros(3)
            return np.array([-BACK_SPEED, 0., 0.])
        if p['kind'] == 'turn':
            # PI heading control on the IMU-integrated heading. The integral removes the steady-state shortfall.
            err = p['target'] - self.yaw_u
            if abs(err) < YAW_TOL:
                return np.zeros(3)
            p['I'] = float(np.clip(p['I'] + err * DT, -.5, .5))
            wmax = TURN_WMAX if self.turn_wmax is None else self.turn_wmax
            return np.array([0., 0., np.clip(TURN_KP * err + TURN_KI * p['I'], -wmax, wmax)])
        if p['kind'] == 'walk_to':
            delta = p['goal'] - self.p
            dist = float(np.linalg.norm(delta))
            if dist < .05 + FORWARD_LEAD:
                return np.zeros(3)
            R = sonic.rotation(self.quat)[:2, :2]
            body = R.T @ delta / dist
            speed = WALK_SPEED
            return np.array([*(body * speed), 0.])
        raise ValueError(p['kind'])

    def _timeout(self):
        """Watchdog scaled to the request: 2 s plus time at the characterized speed."""
        p = self.prim
        if p['kind'] == 'turn':
            return MOVE_TIMEOUT + abs(p['target'] - p['yaw_u0']) / .25
        if p['kind'] in ('step_back', 'vis_back'):
            return MOVE_TIMEOUT + p['distance'] / .1
        return MOVE_TIMEOUT + float(np.linalg.norm(p['goal'] - p['p0'])) / .1

    def _finish(self, ok, reason):
        p = self.prim
        self.mode = 'done' if ok else 'failed'
        d = self.p - p['p0']
        fwd = self._fwd()
        self.result = dict(kind=p['kind'], ok=ok, reason=reason,
                           forward_m=float(d @ fwd), lateral_m=float(d @ np.array([-fwd[1], fwd[0]])),
                           yaw_rad=float(self.yaw_u - p['yaw_u0']),
                           duration_s=float(self.t - p['t0']))
        if 'cause' in p:
            self.result['cause'] = p['cause']         # floor cause of the continuation rule (TRIM_TRANSIT_CONTINUE); absent otherwise
            self.result['cause_t'] = p['cause_t']     # seconds from the start of the leg to the floor stop (before the settle)
        if p['kind'] == 'vis_back':
            self.result['visual_travel_m'] = float(p['travel'])
            self.result['visible_fraction_moving'] = float(self.visible_blocks / max(1, self.moving_blocks))
        self.prim = None

    # --- control loop ------------------------------------------------------
    def block(self, joints, rates, gyro, accel, t_end, override=None, depth=None):
        """One 20 ms control block. gyro and accel are (20, 3) pelvis IMU samples at 1 kHz.

        override, if given, is called as override(heading_rad, t) and returns a body twist.
        It is used only by the characterization harness, never by a primitive.
        Returns (targetq, twist, heading_rad, mode, fallen).
        """
        for w in gyro:
            mj.mju_quatIntegrate(self.quat, w, .001)
        prev = self.heading
        self.heading = float(np.arctan2(sonic.rotation(self.quat)[1, 0], sonic.rotation(self.quat)[0, 0]))
        self.yaw_u += wrap(self.heading - prev)
        self.t = t_end
        self.data.qpos[3:7] = self.quat
        self.data.qpos[7:] = joints
        self.data.qvel[6:] = rates
        self.data.qvel[3:6] = gyro[-1]
        self.last_joints = np.asarray(joints, float)
        self._odometry(joints)
        # Sensor-only tilt check from the accelerometer (gravity reaction in the pelvis frame).
        # The first block of a run can carry no IMU samples; skip the check when |a| is near zero.
        a = accel.mean(axis=0)
        tilt = np.arccos(np.clip(a[2] / max(np.linalg.norm(a), 1e-6), -1, 1))
        if np.linalg.norm(a) > 1.:
            self.tilt_time = self.tilt_time + DT if tilt > TILT_LIMIT else 0.
        fallen = self.tilt_time >= TILT_HOLD
        if depth is not None and self.prim is not None and self.prim['kind'] == 'vis_back':
            self._visual(joints, depth)
        twist = np.zeros(3)
        if override is not None:
            twist = np.asarray(override(self.heading, self.t), float)
            self.network.command(twist)
            return self.job.targetq.copy(), twist.copy(), self.heading, 'raw', fallen
        if fallen and self.mode in ('moving', 'settling'):
            self._finish(False, 'tilt above limit')
        elif self.mode == 'moving' and self.t - self.prim['t0'] > self._timeout():
            self._finish(False, 'move timeout')
        elif self.mode == 'moving':
            twist = self._twist()
            if os.environ.get('NAV3_TRACE') and self.prim['kind'] in ('turn', 'walk_to', 'step_back', 'walk_hold'):
                nav3_trace(dict(src='move', t=round(float(self.t), 3), kind=self.prim['kind'], elapsed=round(float(self.t - self.prim['t0']), 3),
                                timeout=float(self._timeout()), yaw_u=float(self.yaw_u),
                                target=self.prim.get('target'), err=None if self.prim.get('target') is None else float(self.prim['target'] - self.yaw_u),
                                twist=twist, gyro_z=float(self.gyro_buf[-1][2]) if getattr(self, 'gyro_buf', None) else None))
            waiting = self.prim['kind'] == 'vis_back' and self.prim['r0'] is None
            if not np.any(twist) and not waiting:
                self.mode = 'settling'
                self.prim.update(settle_t=self.t, hold=0., I=0.)   # reset integral: no windup into settle
        elif self.mode == 'settling':
            if self.prim['kind'] == 'turn':
                # Keep heading control during settle: the planner keeps turning after zero twist.
                err = self.prim['target'] - self.yaw_u
                ok_heading = abs(err) < YAW_TOL
                if ok_heading:
                    twist = np.zeros(3)
                else:
                    self.prim['I'] = float(np.clip(self.prim['I'] + err * DT, -.5, .5))
                    # Final approach: the planner ignores small yaw commands, so use a minimum step.
                    step = np.sign(err) * max(abs(TURN_KP * err + TURN_KI * self.prim['I']), .2)
                    wmax = TURN_WMAX if self.turn_wmax is None else self.turn_wmax
                    twist = np.array([0., 0., np.clip(step, -wmax, wmax)])
            else:
                ok_heading = True
            # Turns settle on heading only: the gait keeps the pelvis gyro above the stance threshold.
            still = ok_heading if self.prim['kind'] == 'turn' else self._stop_check(gyro, rates)
            self.prim['hold'] = self.prim['hold'] + .02 if still else 0.
            if self.prim['hold'] >= SETTLE_HOLD:
                self._finish(True, 'settled')
            elif self.t - self.prim['settle_t'] > self._settle_timeout():
                self._finish(False, 'settle timeout')
        self.network.command(twist)
        return self.job.targetq.copy(), twist.copy(), self.heading, self.mode, fallen

    def _visual(self, joints, depth):
        """Rack-front fit from the head depth via the existing unloaded_dock.rack_front."""
        p = self.prim
        self.vd.qpos[:] = 0.
        self.vd.qpos[2] = self.height
        self.vd.qpos[3:7] = self.quat
        self.vd.qpos[7:] = joints
        tr = {} if os.environ.get('NAV3_TRACE') else None      # dev/nav3 diagnostic only: no effect on the fit
        hit = rack_front(self.m, self.vd, depth, self.last_range, self.last_bias, noise_spec=self.noise_spec, trace=tr)
        if tr is not None:
            nav3_trace(dict(src='vis_back', t=round(float(self.t), 3), mode=self.mode, kind=p['kind'],
                            distance_target=p.get('distance'), travel=p.get('travel'), r0=p.get('r0'), r=p.get('r'),
                            range_in=float(self.last_range), bias_in=float(self.last_bias),
                            fit=None if hit is None else [float(hit[0]), float(hit[1]), float(hit[2]), int(hit[3])],
                            rack_front=tr))
        if self.mode == 'moving':
            self.moving_blocks += 1
        if hit is None:
            if p['last_hit'] is None:
                p['last_hit'] = self.t
            if self.mode == 'moving' and p['r0'] is not None and self.t - p['last_hit'] > VIS_LOST:
                self._finish(False, 'rack front lost')
            return
        distance, bias = hit[0], hit[1]
        # Reject a fit that jumps: about 2 cm per 100 ms is the largest real step change.
        if p['r'] is not None and abs(distance - p['r']) > .06:
            return
        self.last_range, self.last_bias = float(distance), float(bias)
        if self.mode == 'moving':
            self.visible_blocks += 1
        if p['r0'] is None:
            p['r0'] = float(distance)
        p['r'] = float(distance)
        p['travel'] = float(distance - p['r0'])
        p['last_hit'] = self.t

    def _settle_timeout(self):
        return SETTLE_TIMEOUT

    def _stop_check(self, gyro, rates):
        return bool(np.linalg.norm(gyro[-1]) < SETTLE_GYRO and np.max(np.abs(rates[:12])) < SETTLE_RATE)
