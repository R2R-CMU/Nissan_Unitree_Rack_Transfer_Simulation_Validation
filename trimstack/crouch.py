"""Opt-in crouch from a walk to a low destination observe stance (dev/dest-dock). Simulation only.

Selected only when the mission is started with crouch=True. The default DestApproach path is unchanged.

The walk leaves the robot standing at the walking pelvis height. A crouch observe stance is lower (for example
base z 0.7416 at D07 or 0.6217 at D17). This module solves leg joint targets that keep both measured ankle
poses fixed in the estimated frame while the pelvis descends to the stance height. The path is then handled by
Approach's existing quasi-static ramp. Arms and waist keep their current angles. The check is Approach's own:
_Arm.ff rejects self or rack collision and support-limit violations before the ramp starts.

Inputs are encoder-derived estimated pose and the nominal stance height from design/FK. No ground-truth state is
used. The stance height is the observe_qpos design value, never a measured pose.
"""
import numpy as np
import mujoco as mj

from .motion import Unreachable, _rvec
from .navigation import DestApproach
from sim_kitting.fullstack import sonic

MAX_IK_ITERS = 300
POS_TOL = 2e-4      # m, per ankle
ROT_TOL = 2e-3      # rad, per ankle
LEG_DOFS = slice(6, 18)   # free-joint dofs 0..5, then the 12 leg joints


def crouch_path(arm, q, z_goal, n=45):
    """n waypoints from q to the crouch stance; each waypoint holds both ankles (warm-started IK)."""
    path, seed = [], q
    for z in np.linspace(q[2], z_goal, n):
        seed = crouch_legs(arm, seed, z)
        path.append(seed)
    return np.array(path)


def crouch_legs(arm, q, z_goal):
    """Leg joint angles with both ankles held at their poses in q and the pelvis at z_goal.

    Damped least squares on the 12 leg dofs. Raises Unreachable when the feet cannot be held or a joint limit
    stops the solve. Returns the full 50-entry qpos with only the leg joints changed.
    """
    m, d = arm.m, arm.d
    d.qpos[:] = q
    mj.mj_kinematics(m, d)
    mj.mj_comPos(m, d)
    tgt = [(d.xpos[b].copy(), d.xmat[b].reshape(3, 3).copy()) for b in arm.feet]
    qq = q.copy()
    qq[2] = float(z_goal)
    leg_q = np.arange(7, 19)            # qpos entries of the 12 leg joints (joints 1..12)
    lo, hi = m.jnt_range[1:13, 0], m.jnt_range[1:13, 1]
    for _ in range(MAX_IK_ITERS):
        d.qpos[:] = qq
        mj.mj_kinematics(m, d)
        mj.mj_comPos(m, d)      # body Jacobians need the subtree COM
        r, J = [], []
        for b, (p0, R0) in zip(arm.feet, tgt):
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
        dq = np.clip(dq, -.05, .05)          # bounded step, as _Arm.solve
        qq[leg_q] = np.clip(qq[leg_q] + dq, lo, hi)
    raise Unreachable('crouch IK did not converge to z=%.4f' % z_goal)


class CrouchDestApproach(DestApproach):
    """DestApproach whose transition lowers the pelvis to the observe stance instead of holding the legs."""

    def _begin_transition(self):
        q = self._estimated_pose()
        err = q[:2] - self.goal[:2]
        yaw = sonic.rotation(q[3:7])
        if abs(err[0]) > .075 or abs(err[1]) > .075 or abs(np.arctan2(yaw[1, 0], yaw[0, 0])) > .16:
            self.reason = 'Stopped outside the approach corridor'
            return
        try:
            path = crouch_path(self.arm, q, self.goal[2])
            nom = path[-1].copy()
            self.bank = self.arm.bank(path)
        except Unreachable as exc:
            self.reason = 'Crouch transition blocked: ' + str(exc)
            return
        self.nom = nom.copy()
        self.ramp = self.t
        self.stage = 'Unloaded crouch: legs lower to observe stance'
