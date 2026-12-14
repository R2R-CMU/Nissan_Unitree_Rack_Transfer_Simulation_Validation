"""Sensor-only locomotion skill layer over the SONIC tracker (simulation development).

Inputs per 20 ms control block: 43 joint encoders, 43 joint rates, 20 pelvis gyro samples
and 20 accelerometer samples. Outputs: 43 position targets and the commanded body twist.
Primitives: walk_to, step_back, turn_in_place. Each finishes with a stop and a stance settle.

Odometry is leg kinematics on the controller's approach.xml model (encoders plus
robot kinematics) with a gyro-integrated heading. A stance ankle is held fixed in the
estimated frame until the other foot becomes the lower foot. No plant state, contacts,
part poses or evaluator files are read here. This module is not wired into approach.py.
"""
from pathlib import Path
from types import SimpleNamespace

import mujoco as mj
import numpy as np

from .unloaded import _model, sonic, SonicRackLocomotion

SPEED = .10              # SONIC clips requested walking speed to at least 0.10 m/s.
WALK_SPEED = .20         # Characterized: 0.15 m/s forward did not progress in simulation; 0.20 walks.
BACK_SPEED = .20         # Characterized: -0.10 m/s gives no backward progress; -0.20 gives about 70 percent.
MOVE_TIMEOUT = 2.0       # Base watchdog, plus request-scaled time in _timeout. Never waits forever.
FORWARD_LEAD = .02       # Stop this far before the target while moving at SPEED.
YAW_TOL = .03
SETTLE_GYRO = .1
SETTLE_RATE = .2
SETTLE_HOLD = .5
SETTLE_TIMEOUT = 3.0
TILT_LIMIT = np.radians(25.)
TILT_HOLD = .1


def wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


class LocoSkill:
    def __init__(self, root, weights):
        self.root = Path(root)
        self.m = _model(self.root)
        self.d = mj.MjData(self.m)
        self.limbs = np.array([self.m.actuator(n).id for n in sonic.NAMES])
        # Data view for the tracker; only joint and IMU state are written.
        self.data = SimpleNamespace(qpos=np.zeros(50), qvel=np.zeros(49))
        self.data.qpos[3] = 1.
        self.job = SimpleNamespace(model=self.m, data=self.data, targetq=np.zeros(43),
                                   kp=np.zeros(43), kd=np.zeros(43), leg_a=self.limbs[:12])
        self.job.targetq[self.limbs] = sonic.HOME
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
        self.t = 0.
        self.mode = 'idle'
        self.prim = None
        self.result = None
        self.fallen = False
        self.tilt_time = 0.
        self.events = []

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

    def _fwd(self):
        return sonic.rotation(self.quat)[:2, 0].copy()

    # --- primitives --------------------------------------------------------
    def _begin(self, kind, **kw):
        self.prim = dict(kind=kind, p0=self.p.copy(), yaw0=self.heading, yaw_u0=self.yaw_u, t0=self.t, **kw)
        self.mode = 'moving'
        self.events.append((round(self.t, 3), kind))

    def step_back(self, distance):
        self._begin('step_back', distance=float(distance))

    def turn_in_place(self, angle):
        self._begin('turn', target=self.yaw_u + float(angle))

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
        if p['kind'] == 'turn':
            err = p['target'] - self.yaw_u
            if abs(err) < YAW_TOL:
                return np.zeros(3)
            return np.array([0., 0., np.clip(1.1 * err, -.42, .42)])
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
        if p['kind'] == 'step_back':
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
        self.prim = None

    # --- control loop ------------------------------------------------------
    def block(self, joints, rates, gyro, accel, t_end, override=None):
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
        self._odometry(joints)
        # Sensor-only tilt check from the accelerometer (gravity reaction in the pelvis frame).
        a = accel.mean(axis=0)
        tilt = np.arccos(np.clip(a[2] / max(np.linalg.norm(a), 1e-6), -1, 1))
        self.tilt_time = self.tilt_time + .02 if tilt > TILT_LIMIT else 0.
        fallen = self.tilt_time >= TILT_HOLD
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
            if not np.any(twist):
                self.mode = 'settling'
                self.prim.update(settle_t=self.t, hold=0.)
        elif self.mode == 'settling':
            self.prim['hold'] = self.prim['hold'] + .02 if self._stop_check(gyro, rates) else 0.
            if self.prim['hold'] >= SETTLE_HOLD:
                self._finish(True, 'settled')
            elif self.t - self.prim['settle_t'] > SETTLE_TIMEOUT:
                self._finish(False, 'settle timeout')
        self.network.command(twist)
        return self.job.targetq.copy(), twist.copy(), self.heading, self.mode, fallen

    def _stop_check(self, gyro, rates):
        return bool(np.linalg.norm(gyro[-1]) < SETTLE_GYRO and np.max(np.abs(rates[:12])) < SETTLE_RATE)
