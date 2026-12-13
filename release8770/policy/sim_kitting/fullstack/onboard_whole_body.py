"""Locally continuous reach over the G1 waist and right arm.

The arm-only solver was asked for hand poses it cannot reach from the docked
stance on the upper and lower shelves, and answered with joint-limit branch
changes of several radians in one tick. This solver uses robot FK only. It adds
the three waist motors, stays inside a per-tick trust region around the
previous command, and returns the waist to neutral in the task null space.
"""
import mujoco
import numpy as np

WAIST = ('waist_yaw_joint', 'waist_roll_joint', 'waist_pitch_joint')
# Commanded reach contribution, well inside the motor ranges (+-2.6, +-.52, +-.52 rad).
WAIST_RANGE = np.array([[-.60, .60], [-.25, .25], [-.35, .45]])
# Largest command change in one 20 ms tick: waist 1.25 rad/s, arm 4 rad/s.
STEP = np.r_[np.full(3, .025), np.full(7, .08)]
# Joint-space cost. The torso carries the camera and shifts balance, so it moves last.
COST = np.r_[6., 10., 6., np.ones(7)]
DAMPING = 2e-3
POSTURE = .15
ITERATIONS = 14
# Task error used in one linearized step. Larger errors are approached, not solved, in a tick.
ERROR_CLAMP = (.05, .35)
JOINT_MARGIN = .03
# Steps that stay within half a millimetre of the pose are always accepted, so the
# null-space waist return is not frozen by second-order error.
ACCEPT_FLOOR = .0005
# With an empty hand away from the rack pockets, a stalled local solve may re-posture through joint space.
FREE_SPACE = ('walk_to_source', 'return_to_aisle')
POSTURES = np.array([[-.8, -.85, .65, .0, -.65, .45, .40], [.2, -.25, .0, 1.0, .0, .0, .0]])
# (stock-armreset-gb) Largest command change in one 20 ms tick while the empty arm returns to its start
# posture between parts: waist 0.75 rad/s, arm 1.5 rad/s.
RESET_STEP = np.r_[np.full(3, .015), np.full(7, .03)]


class WholeBodyReach:
    def __init__(self, policy):
        m = policy.model
        self.policy = policy
        self.waist_a = np.array([m.actuator(n).id for n in WAIST])
        self.q = np.r_[policy.qadr[self.waist_a], policy.arm_q]
        self.d = np.r_[policy.vadr[self.waist_a], policy.arm_d]
        self.limits = np.vstack((WAIST_RANGE, policy.limits))
        self.waist_joint = np.array([m.joint(n).range for n in WAIST])
        # Waist motion that gaze behaviours added to the previous motor command.
        self.look = np.zeros(3)
        self.calls = 0
        self.bounded = 0
        self.escapes = 0
        self.held = 0
        self.short = 0
        self.peak_torso = np.zeros(3)
        self.reposture = None
        self.peak_waist = np.zeros(3)
        policy._ik = self.ik

    def ik(self, xyz, yaw, seed_q=None):
        p = self.policy
        p.kin.qpos[:] = p.data.qpos
        arm = p.data.qpos[p.arm_q] if seed_q is None else seed_q
        seed = np.r_[p.targetq[self.waist_a], arm]
        target = yaw if np.ndim(yaw) else np.array([[np.cos(yaw), -np.sin(yaw), 0.],
                                                    [np.sin(yaw), np.cos(yaw), 0.], [0., 0., 1.]])
        if getattr(p, 'arm_reset_active', False) and p.phase in FREE_SPACE:
            # (stock-armreset-gb, -gc) The task policy asks for the start posture: waist neutral, arm as at the start
            # of the run. This solver otherwise continues locally from wherever the last placement left the
            # arm, so from the second part of an order the same hand poses are reached in other joint
            # configurations than a single transfer uses (elbow anywhere from -38 to +120 degrees at the grasp
            # in registered orders, against -20 on the first part). Move there through joint space at a
            # bounded rate. The task policy asks only on ticks when the finger encoders read open and the
            # rack map puts the pelvis at least 0.65 m from both racks.
            moved = np.r_[np.zeros(3), p.stowed_arm]-seed
            if np.abs(moved).max() < .02:
                p.arm_reset_active = p.arm_reset_pending = False
                if p.clock-p.arm_reset_from > .1:
                    p.events.append(dict(t=round(p.clock, 3), event='arm_reset_done',
                                         seconds=round(p.clock-p.arm_reset_from, 2)))
            else:
                q = seed+moved/max(1., np.max(np.abs(moved)/RESET_STEP))
                self.reposture = None
                self.calls += 1
                self.peak_waist = np.maximum(self.peak_waist, np.abs(q[:3]))
                self.peak_torso = np.maximum(self.peak_torso, np.abs(q[:3]+self.look))
                p.targetq[self.waist_a] = q[:3]
                return q[3:]
        goal = self.reposture
        if goal is not None and (p.phase not in FREE_SPACE or np.linalg.norm(xyz-goal[1]) > .03 or
                                 np.abs(goal[0]-seed).max() < .02):
            goal = self.reposture = None
        if goal is None:
            q, bounded, residual = self._solve(xyz, target, seed, STEP, ITERATIONS)
            self.short += residual > 1.
            if not bounded and residual > 1. and p.phase in FREE_SPACE:
                # Converged short of the pose with room left in the trust region.
                # Commit to a full solution found from a standard posture.
                for posture in POSTURES:
                    full, _, miss = self._solve(xyz, target, np.r_[np.zeros(3), posture], np.full(10, np.inf), 60)
                    if miss < 1. and (goal is None or np.abs(full-seed).max() < np.abs(goal[0]-seed).max()):
                        goal = self.reposture = (full, np.array(xyz, float))
        if goal is not None:
            moved = goal[0]-seed
            q = seed+moved/max(1., np.max(np.abs(moved)/STEP))
            self.escapes += 1
            bounded = True
        self.calls += 1
        self.bounded += bounded
        self.peak_waist = np.maximum(self.peak_waist, np.abs(q[:3]))
        self.peak_torso = np.maximum(self.peak_torso, np.abs(q[:3]+self.look))
        p.targetq[self.waist_a] = q[:3]
        return q[3:]

    def _solve(self, xyz, target, seed, step, iterations):
        """Return joints, whether the trust region bound the step, and the pose miss (1 = 15 mm or 8 deg)."""
        p = self.policy
        m, k = p.model, p.kin
        offset = np.r_[self.look, np.zeros(7)]
        # The torso reaches q + look. Keep that sum inside the motor range.
        limits = self.limits.copy()
        limits[:3, 0] = np.maximum(WAIST_RANGE[:, 0], self.waist_joint[:, 0]+JOINT_MARGIN-self.look)
        limits[:3, 1] = np.minimum(WAIST_RANGE[:, 1], self.waist_joint[:, 1]-JOINT_MARGIN-self.look)
        limits[:3, 1] = np.maximum(limits[:3, 1], limits[:3, 0])
        # While the hand swings out of the camera's line of sight the arm moves alone: the
        # reach solver leaves its waist contribution where it is.
        frozen = bool(p.phase == 'withdraw' and getattr(p, 'rack_relative_release', False) and
                      getattr(p, 'clear_view_withdrawal', False) and p.stage_age > 1.6 and np.isfinite(step).all())
        q = np.clip(seed, limits[:, 0], limits[:, 1]) if np.isfinite(step).all() else seed.copy()
        q = seed+np.clip(q-seed, -step, step) if np.isfinite(step).all() else q
        bounded = False
        start = self._miss(xyz, target, seed, offset)
        jpos = np.empty((3, m.nv))
        jrot = np.empty_like(jpos)
        identity = np.eye(len(q))
        inverse_cost = 1/COST
        for _ in range(iterations):
            k.qpos[self.q] = q+offset
            mujoco.mj_kinematics(m, k)
            mujoco.mj_comPos(m, k)
            rot = k.site_xmat[p.tool_id].reshape(3, 3)
            delta = xyz-k.site_xpos[p.tool_id]
            omega = np.cross(rot.T, target.T).sum(axis=0)*.5
            mujoco.mj_jacSite(m, k, jpos, jrot, p.tool_id)
            jac = np.vstack((jpos[:, self.d], .24*jrot[:, self.d]))
            reach, turn = np.linalg.norm(delta), np.linalg.norm(omega)
            err = np.r_[delta*min(1., ERROR_CLAMP[0]/max(reach, 1e-9)), .24*omega*min(1., ERROR_CLAMP[1]/max(turn, 1e-9))]
            free = np.ones(len(q), bool)
            if frozen:
                free[:3] = False
            for _ in range(3):
                active = jac*free
                weighted = active*inverse_cost
                inverse = weighted.T@np.linalg.inv(active@weighted.T+DAMPING*np.eye(6))
                rest = np.zeros(len(q))
                rest[:3] = -POSTURE*q[:3]
                dq = inverse@err+(identity-inverse@active)@(rest*free)
                dq[~free] = 0.
                blocked = free & (((q <= limits[:, 0]+.003) & (dq < 0)) | ((q >= limits[:, 1]-.003) & (dq > 0)))
                if not blocked.any():
                    break
                free &= ~blocked
            if np.linalg.norm(delta) < .0006 and np.linalg.norm(omega) < .01 and np.max(np.abs(dq)) < .002:
                break
            q = np.clip(q+dq, limits[:, 0]+.002, limits[:, 1]-.002)
            if frozen:
                q[:3] = seed[:3]
            moved = q-seed
            ratio = np.max(np.abs(moved)/step)
            if ratio > 1.:
                q = seed+moved/ratio
                bounded = True
                break
        miss = self._miss(xyz, target, q, offset)
        if np.isfinite(step).all():
            # Never trade a closer hand for a farther one. An unreachable pose
            # then holds the nearest posture instead of hunting around it.
            for _ in range(3):
                if miss[0] <= max(start[0], ACCEPT_FLOOR)+1e-5:
                    break
                q = seed+.5*(q-seed)
                miss = self._miss(xyz, target, q, offset)
            else:
                if miss[0] > max(start[0], ACCEPT_FLOOR)+1e-5:
                    q = np.clip(seed, limits[:, 0], limits[:, 1])
                    miss = self._miss(xyz, target, q, offset)
                    self.held += 1
        return q, bounded, miss[1]

    def _miss(self, xyz, target, q, offset):
        """Weighted task error, and the pose miss in units of 15 mm or 8 deg."""
        p = self.policy
        k = p.kin
        k.qpos[self.q] = q+offset
        mujoco.mj_kinematics(p.model, k)
        rot = k.site_xmat[p.tool_id].reshape(3, 3)
        distance = np.linalg.norm(xyz-k.site_xpos[p.tool_id])
        angle = np.arccos(np.clip((np.trace(rot.T@target)-1)*.5, -1., 1.))
        return float(np.hypot(distance, .24*angle)), max(distance/.015, angle/np.deg2rad(8.))

    def watch_output(self):
        """Install last, so every later waist addition is known to the next solve."""
        p = self.policy
        inner = p.update

        def update(sample, frames):
            out = inner(sample, frames)
            self.look = out[self.waist_a]-p.unmodified_output[self.waist_a]
            return out
        p.update = update

    def evidence(self):
        return dict(joints=list(WAIST)+['right arm (7)'], calls=self.calls, trust_region_ticks=int(self.bounded), free_space_reposture_ticks=self.escapes, held_nearest_posture_ticks=self.held, ticks_short_of_pose=int(self.short),
                    peak_torso_with_gaze_rad=[round(float(v), 3) for v in self.peak_torso],
                    step_limit_rad_per_tick=dict(waist=.025, arm=.08),
                    peak_waist_command_rad=[round(float(v), 3) for v in self.peak_waist])


def enable_whole_body_reach(policy):
    return WholeBodyReach(policy)
