"""Opt-in crouch and stand-up around an unloaded destination dock (dev/dest-dock). Simulation only.

Selected only when the mission is started with crouch=True. The default DestApproach path is unchanged.

Crouch: the walk leaves the robot at the walking pelvis height. A crouch observe stance is lower (for example base z
0.7416 at D07 or 0.6217 at D17). crouch_path solves leg joint targets with ONE set of ankle anchors (the measured
ankle poses at the start of the transition), while the pelvis descends in n waypoints. The path then runs through
Approach's quasi-static ramp. Arms and waist keep their current angles. _Arm.bank checks self/rack collision and
lateral support before the ramp starts.

Stand-up: after the dock, the same path runs in reverse, from the dock stance back to the walking height, with the
anchors held at the dock feet. The stand-up ramp runs without depth, so Approach's stance-height checks do not apply.
Completion is judged from encoder-FK pelvis height and IMU/rates only.

Inputs are encoder-derived estimated pose and design/FK stance heights. No ground-truth state is used.
"""
import dataclasses

import numpy as np
import mujoco as mj

from .motion import Unreachable, _rvec
from .navigation import DestApproach
from sim_kitting.fullstack import sonic

MAX_IK_ITERS = 300
POS_TOL = 2e-4            # m, per ankle
ROT_TOL = 2e-3            # rad, per ankle
STEP_CLIP = .05           # rad per IK step, per joint
LIMIT_MARGIN = .012       # rad, kept from each leg joint limit (as _Arm.solve)
LEG_DOFS = slice(6, 18)   # free-joint dofs 0..5, then the 12 leg joints
LEG_Q = np.arange(7, 19)  # qpos entries of the 12 leg joints
STAND_SETTLE_S = 2.2      # ramp ends near 1.83 s; settle checks start here (as Approach)
STAND_TIMEOUT_S = 3.6
STAND_HEIGHT_TOL = .02    # m: stand-up completes only at the walking height (encoder-FK), not merely when still


def ankle_anchors(arm, q):
    """World pose (position, rotation) of both ankle roll links at q. Computed once per transition."""
    m, d = arm.m, arm.d
    d.qpos[:] = q
    mj.mj_kinematics(m, d)
    return [(d.xpos[b].copy(), d.xmat[b].reshape(3, 3).copy()) for b in arm.feet]


def crouch_legs(arm, q, z_goal, anchors):
    """Leg joint angles that hold both ankles at `anchors` with the pelvis at z_goal (damped least squares)."""
    m, d = arm.m, arm.d
    qq = q.copy()
    qq[2] = float(z_goal)
    lo = m.jnt_range[1:13, 0] + LIMIT_MARGIN
    hi = m.jnt_range[1:13, 1] - LIMIT_MARGIN
    for _ in range(MAX_IK_ITERS):
        d.qpos[:] = qq
        mj.mj_kinematics(m, d)
        mj.mj_comPos(m, d)
        r, J = [], []
        for b, (p0, R0) in zip(arm.feet, anchors):
            jp = np.zeros((3, m.nv))
            jr = np.zeros((3, m.nv))
            mj.mj_jacBody(m, d, jp, jr, b)
            R = d.xmat[b].reshape(3, 3)
            r.append(p0 - d.xpos[b])
            r.append(_rvec(R0 @ R.T))
            J.append(jp[:, LEG_DOFS])
            J.append(jr[:, LEG_DOFS])
        r = np.concatenate(r)
        J = np.vstack(J)
        if np.abs(r[[0, 1, 2, 6, 7, 8]]).max() < POS_TOL and np.abs(r[[3, 4, 5, 9, 10, 11]]).max() < ROT_TOL:
            return qq
        try:
            dq = J.T @ np.linalg.solve(J @ J.T + 1e-6 * np.eye(12), r)
        except np.linalg.LinAlgError as exc:
            raise Unreachable('crouch IK singular: ' + str(exc))
        dq = np.clip(dq, -STEP_CLIP, STEP_CLIP)
        qq[LEG_Q] = np.clip(qq[LEG_Q] + dq, lo, hi)
    raise Unreachable('crouch IK did not converge to z=%.4f' % z_goal)


def crouch_path(arm, q, z_goal, n=45, anchors=None):
    """n waypoints from q to height z_goal. All waypoints share one set of ankle anchors (from q)."""
    if anchors is None:
        anchors = ankle_anchors(arm, q)
    path, seed = [], q
    for z in np.linspace(q[2], z_goal, n):
        seed = crouch_legs(arm, seed, z, anchors)
        path.append(seed)
    return np.array(path)


class CrouchDestApproach(DestApproach):
    """DestApproach whose transition lowers the pelvis to the observe stance, and which can stand back up."""

    def __init__(self, *a, **kw):
        super().__init__(*a, **kw)
        self.walk_z = None
        self.standing = False
        self.stood = False

    def _begin_transition(self):
        q = self._estimated_pose()
        err = q[:2] - self.goal[:2]
        yaw = sonic.rotation(q[3:7])
        if abs(err[0]) > .075 or abs(err[1]) > .075 or abs(np.arctan2(yaw[1, 0], yaw[0, 0])) > .16:
            self.reason = 'Stopped outside the approach corridor'
            return
        try:
            path = crouch_path(self.arm, q, self.goal[2])
            self.bank = self.arm.bank(path)
        except Unreachable as exc:
            self.reason = 'Crouch transition blocked: ' + str(exc)
            return
        self.walk_z = float(q[2])            # the walking height of the estimated pose before the crouch
        self.nom = path[-1].copy()
        self.ramp = self.t
        self.stage = 'Unloaded crouch: legs lower to observe stance'

    def begin_stand_up(self):
        """Start the reverse path from the current (dock) stance to the walking height. Returns False if blocked."""
        q = self._estimated_pose()
        try:
            path = crouch_path(self.arm, q, self.walk_z)
            self.bank = self.arm.bank(path)
        except Unreachable as exc:
            self.reason = 'Stand-up blocked: ' + str(exc)
            return False
        self.standing = True
        # Start the blend at full weight: Approach blends from the SONIC torque over .25 s after ramp, which would
        # drive the legs to the frozen walking targets. Setting ramp .25 s earlier gives w = 1 and u = 0 at once.
        self.ramp = self.t - .25
        self.stand_t0 = self.t
        self.stage = 'Unloaded crouch: stand up to walking height'
        return True

    def tick(self, obs):
        if not self.standing:
            return super().tick(obs)
        # Stand-up: Approach's ramp without depth, so no stance checks run. Settle is judged from IMU and encoders.
        out = super().tick(dataclasses.replace(obs, depth=None))
        tau, stage, effort, reason, info = out
        ell = self.t - self.stand_t0
        if not self.reason and not self.stood:
            if ell >= STAND_TIMEOUT_S:
                self.reason = 'Could not stand up'
            elif (ell >= STAND_SETTLE_S and np.linalg.norm(obs.gyro) < .1 and np.max(np.abs(obs.rates[:12])) < .2
                  and abs(self._estimated_pose()[2] - self.walk_z) < STAND_HEIGHT_TOL):   # encoder-FK pelvis height
                self.stood = True
                self.imu = self._estimated_pose()[3:7].copy()   # heading for the return leg, as Approach sets at ready
                self.stage = 'Unloaded crouch: standing'
        return tau, self.stage, effort, self.reason, info
