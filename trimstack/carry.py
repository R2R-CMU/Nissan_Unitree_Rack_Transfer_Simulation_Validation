"""Policy-side transfer after a verified hold (simulation development only).

Starts when the Pick reaches 'visual lift confirmation required' and keeps the part in the right hand:
  1. The right arm and hand keep the Pick's own final targets and gains (gravity feedforward from the hold,
     PD on encoders and rates). The navigation skill's arm holding is not used for these joints.
  2. The legs and waist come from the SONIC skill of the navigation mission, seeded from the nominal source dock
     (design data) and the integrated pelvis IMU. Leg 2 runs: step back, turn -90, walk to the destination y,
     turn +90, destination approach to D01 on head depth.
  3. At the destination dock the controller reports 'docked with part' and stops. Insertion is not part of this file.

Inputs: joint encoders, joint rates, pelvis gyro and accelerometer, head depth (540x960, decimated 2x to the
navigation resolution), and the design data. Never simulator truth.
"""
import numpy as np

from .motion import observe_qpos
from .navigation import Mission as NavMission, STEP_BACK_LEG1_M, STAND_S, HALF_PI

HOLD_REASON = 'visual lift confirmation required'
ARM_WORDS = ('shoulder', 'elbow', 'wrist', '_hand_')


class TransferMission(NavMission):
    """Navigation mission that starts at leg 2 from a supplied dock state and stops at the destination dock."""

    def __init__(self, root, weights, dest_slot='D01'):
        super().__init__(root, weights, dest_slot=dest_slot)
        self.stage = 'idle'

    def start(self, quat, range_true, y, range_gate, joints):
        """range_true seeds the odometry x (-range). range_gate seeds the head-depth fit. The fit is acquired from
        about 0.5 m (ACQUIRE_RANGES), and the pick dock sits at 0.35 m, so the robot first steps back on odometry to
        the observe range (design data), where the visual step back starts. The S13 leg 2 starts there too."""
        self._new_skill(quat, -float(range_true), float(y), float(range_gate), 0., joints)
        back = float(range_gate) - float(range_true)
        # Leg 2 without the S13 arm ramp: the arm and hand are held by the carry controller, not by ('arms',).
        self.plan = [('stand', STAND_S)] + ([('step_back_odo', back)] if back > .05 else []) + \
                    [('vis_back', STEP_BACK_LEG1_M), ('turn', -HALF_PI),
                     ('walk_to_y', self.goal_dest[1], -HALF_PI), ('turn', HALF_PI)]
        self.stage = 'leg2_skill'
        return self._event('Carry leg 2 start')

    def _dest_done(self, joints):
        # The destination dock ends the transfer. Leg 3 (return) is not part of this phase.
        self.stage = 'docked'
        return self._event('Destination dock ready')


def held_indices(m):
    """Actuator (motor) indices held by the Pick law: the right shoulder, elbow, wrist and hand, and the waist.
    The waist carries the held arm. Navigation's own waist target is zero and would move the part out of the hold."""
    out = []
    for i in range(m.nu):
        name = m.joint(m.actuator_trnid[i, 0]).name
        if ('right' in name and any(w in name for w in ARM_WORDS)) or 'waist' in name:
            out.append(i)
    return np.array(out, int)


class Carry:
    """Owns the post-hold ticks. The Pick object is finished and only supplies its final targets and gains."""

    def __init__(self, nav, pick, imu, root, slot, t_hold):
        self.nav = nav
        self.pick = pick
        self.imu = np.asarray(imu, float).copy()
        self.ticks = 0
        self.root = root
        self.idx = held_indices(pick.arm.m)
        self.t_hold = float(t_hold)
        self.started = False
        self.done = False
        self.reason = ''
        self.events = []
        self.slot = slot
        self.dock_est = None

    def _hold_torque(self, joints, rates):
        a = self.pick.arm
        sensed = np.asarray(joints, float)[a.order]
        qd = np.asarray(rates, float)[a.order]
        cmd = self.pick.ff + a.kp*(self.pick.target - sensed) - a.kd*qd
        return np.clip(cmd, -a.limit, a.limit)

    def start(self, obs):
        """Seed leg 2 from the nominal source dock and the integrated pelvis attitude. Design data only."""
        # The engine starts the pick, and the policy takes its nominal, from observe_qpos (policy imports it as dock_qpos).
        base = observe_qpos(self.root, self.slot)
        rng = -float(base[0])
        self.nav.start(self.imu.copy(), rng, float(base[1]), rng, obs.joints)
        self.started = True

    def tick(self, obs):
        if not self.started:
            self.start(obs)
        # The navigation clock is the engine clock. Its 20 ms control blocks then land on the 100 ms depth frames
        # (ms % 20 == 0). A relative clock starting at the hold end misaligned them and the visual fit never ran.
        depth = None if obs.depth is None else np.ascontiguousarray(obs.depth[::2, ::2])
        frame = None if depth is None else obs.frame_s
        tau, status = self.nav.step(obs.t, obs.joints, obs.rates, obs.gyro, obs.accel, depth, frame, None)
        tau = np.array(tau, float)
        tau[self.idx] = self._hold_torque(obs.joints, obs.rates)[self.idx]
        packet = None
        if status.get('event'):
            self.events.append([round(obs.t - self.t_hold, 3), status['event']])
            packet = {'carry': dict(t=round(obs.t, 4), event=status['event'])}
        reason = ''
        if self.nav.stage == 'docked':
            reason = 'docked with part'
        elif status.get('fail'):
            reason = 'carry failed: ' + str(status.get('reason', ''))
        if reason:
            self.done = True
            self.reason = reason
            self.dock_est = dict(odometry_xy=[round(float(v), 4) for v in self.nav.skill.p],
                                 heading_rad=round(float(self.nav.skill.heading), 4),
                                 stage=self.nav.stage, events=self.events)
            packet = dict(packet or {}, carry_end=self.dock_est)
        self.ticks += 1
        phase = 'Carry hold' if self.ticks == 1 else 'Carry walk'
        return tau, phase, float(self.pick.grip_effort), reason, packet
