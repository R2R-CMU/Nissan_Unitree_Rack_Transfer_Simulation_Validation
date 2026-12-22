"""Base-motion compensation for the insert and release segments (TRIM_PLACE_BASE_COMP, default off).

While the arm is placing the part, the pelvis (base) may still yaw, creep or shift. The planned arm path is in the world
frame as it was planned at the plan-time base. This module keeps the wrist (the hand body) at its planned world pose by
solving a small damped least-squares correction on the right arm and waist joints, given the base estimate.

Policy sensors only: the base estimate is built from the pelvis IMU attitude (gyro-integrated), the leg odometry position
change, and the joint encoders. The MuJoCo base pose (truth) is never read here. A leak test in test_base_comp.py checks this.

Units: positions in metres, angles in radians, joint targets in actuator order (43) as in insert_bench.Bench.run.
"""
import os

import mujoco as mj
import numpy as np

ENABLED = os.environ.get('TRIM_PLACE_BASE_COMP', '0') == '1'   # default off
HAND_BODY = 'right_wrist_yaw_link'                              # the wrist frame the planned path is expressed in
POS_BOUND_M = 0.015                                             # required correction above this is clipped and recorded
ROT_BOUND_RAD = np.radians(2.0)
# DEVELOPMENT (bench --base-comp-wide): bounds for the arm-extension tilt (about 5-7 deg of pelvis pitch)
WIDE_POS_BOUND_M = 0.030
WIDE_ROT_BOUND_RAD = np.radians(6.0)
MAX_STEP_RAD = 0.02                                             # per IK iteration, per joint
MAX_TOTAL_RAD = 0.15                                            # per joint, relative to the planned posture
ITERS = 30
LAMBDA = 1e-3


def correction_joints(m):
    """Actuator indices of the joints the correction may use: the right shoulder, elbow and wrist (no hand) and the waist."""
    out = []
    for a in range(m.nu):
        name = m.joint(m.actuator_trnid[a, 0]).name
        if 'waist' in name:
            out.append(a)
        elif 'right' in name and any(w in name for w in ('shoulder', 'elbow', 'wrist')) and '_hand_' not in name:
            out.append(a)
    return np.array(out, int)


def base_pose(odo_now, odo_plan, quat_now):
    """Sensor-only base estimate in the plan frame. Position = the leg-odometry change since plan time (world frame, assumed
    aligned with the plan frame), z fixed at 0 for both plan and now (only the relative pose enters the correction),
    attitude = the pelvis IMU quaternion (wxyz, gyro-integrated)."""
    pos = np.array([odo_now[0] - odo_plan[0], odo_now[1] - odo_plan[1], 0.], float)
    q = np.asarray(quat_now, float)
    q = q / np.linalg.norm(q)
    return np.r_[pos, q]


class BaseComp:
    """Per-run compensation state. Built once per bench; capture() at plan time; delta() every tick (recomputed every
    `every` ticks and held in between)."""

    def __init__(self, m, every=20, pos_bound=POS_BOUND_M, rot_bound=ROT_BOUND_RAD):
        self.m = m
        self.every = int(every)
        self.pos_bound, self.rot_bound = float(pos_bound), float(rot_bound)
        self.acts = correction_joints(m)
        self.qidx = np.array([m.jnt_qposadr[m.actuator_trnid[a, 0]] - 7 for a in self.acts], int)   # index into the 43 joint vector
        self.dadr = np.array([m.jnt_dofadr[m.actuator_trnid[a, 0]] for a in self.acts], int)
        self.body = m.body(HAND_BODY).id
        self.scratch = mj.MjData(m)
        self.plan = None          # dict(base=7, odo=(x,y), q=43 actuator-order planned posture at plan time)
        self.delta_now = np.zeros(m.nu)
        self.log = []             # clipped corrections, one row per second at most: [t, pos_mm, rot_deg, clipped, reason]
        self._last_log_t = None
        self.jlo = m.jnt_range[m.actuator_trnid[self.acts, 0], 0].copy()    # joint limits (the IK is clamped to them)
        self.jhi = m.jnt_range[m.actuator_trnid[self.acts, 0], 1].copy()

    def capture(self, t, quat_plan, odo_plan):
        """Record the plan-time pelvis attitude (IMU) and leg-odometry position. Call when the segments are planned."""
        self.plan = dict(t=float(t), base=base_pose(odo_plan, odo_plan, quat_plan), odo=np.asarray(odo_plan, float)[:2].copy())
        self.delta_now = np.zeros(self.m.nu)

    def _fk(self, base, qpos_joint):
        d = self.scratch
        d.qpos[:7] = base
        d.qpos[7:] = qpos_joint
        mj.mj_kinematics(self.m, d)
        return d.xpos[self.body].copy(), d.xmat[self.body].reshape(3, 3).copy()

    def solve(self, base_now, planned_qpos):
        """Correction for the planned arm posture (qpos order, 43 values) so that the hand pose at base_now equals the hand
        pose the planned posture had at the plan-time base. Returns (dq over correction joints, info dict)."""
        base_plan = self.plan['base']
        p_tgt, R_tgt = self._fk(base_plan, planned_qpos)
        q = np.array(planned_qpos, float)
        p_cur, R_cur = self._fk(base_now, q)
        e_pos = p_tgt - p_cur
        e_rot = _rotvec(R_tgt @ R_cur.T)
        req_pos, req_rot = float(np.linalg.norm(e_pos)), float(np.linalg.norm(e_rot))
        clipped = req_pos > self.pos_bound or req_rot > self.rot_bound
        if req_pos > self.pos_bound:
            e_pos = e_pos * (self.pos_bound / req_pos)
        if req_rot > self.rot_bound:
            e_rot = e_rot * (self.rot_bound / req_rot)
        # the IK target is the bounded error applied to the current pose
        p_goal = p_cur + e_pos
        R_goal = _rotmat(e_rot) @ R_cur
        d = self.scratch
        q0 = q.copy()
        for _ in range(ITERS):
            d.qpos[:7] = base_now
            d.qpos[7:] = q
            mj.mj_kinematics(self.m, d)
            mj.mj_comPos(self.m, d)
            jp = np.zeros((3, self.m.nv))
            jr = np.zeros((3, self.m.nv))
            mj.mj_jacBody(self.m, d, jp, jr, self.body)
            cols = self.dadr
            Jp, Jr = jp[:, cols], jr[:, cols]
            p_c = d.xpos[self.body].copy()
            R_c = d.xmat[self.body].reshape(3, 3).copy()
            err = np.r_[p_goal - p_c, _rotvec(R_goal @ R_c.T)]
            if np.linalg.norm(err) < 1e-7:
                break
            J = np.vstack([Jp, Jr])
            dq = J.T @ np.linalg.solve(J @ J.T + LAMBDA * np.eye(6), err)
            dq = np.clip(dq, -MAX_STEP_RAD, MAX_STEP_RAD)
            q[self.qidx] = q[self.qidx] + dq
            total = q[self.qidx] - q0[self.qidx]
            q[self.qidx] = q0[self.qidx] + np.clip(total, -MAX_TOTAL_RAD, MAX_TOTAL_RAD)
            q[self.qidx] = np.clip(q[self.qidx], self.jlo, self.jhi)     # joint limits
        dq_out = q[self.qidx] - q0[self.qidx]
        info = dict(req_pos_mm=round(1e3 * req_pos, 3), req_rot_deg=round(float(np.degrees(req_rot)), 3), clipped=bool(clipped),
                    reason=None if not clipped else 'required correction exceeds 15 mm or 2 deg; applied at the bound')
        return dq_out, info

    def delta(self, t, i_tick, quat_now, odo_now, planned_qpos_actuator, order):
        """Actuator-order 43 target offsets for the current tick, from the sensor base estimate (IMU quaternion and leg
        odometry). Recomputed every `every` ticks and held in between."""
        if self.plan is None:
            return np.zeros(self.m.nu)
        if i_tick % self.every == 0:
            base_now = base_pose(odo_now, self.plan['odo'], quat_now)
            return self.delta_pose(t, i_tick, base_now, planned_qpos_actuator, order, _held=True)
        return self.delta_now

    def capture_pose(self, t, base7):
        """DEVELOPMENT (39bu, --planted-base): reference base pose from an estimator (7 values: xyz, wxyz), taken at the
        moment the stage starts. The position is the estimator's own frame, so only relative poses enter the solve."""
        self.plan = dict(t=float(t), base=np.asarray(base7, float).copy(), odo=np.zeros(2))
        self.delta_now = np.zeros(self.m.nu)

    def delta_pose(self, t, i_tick, base_now, planned_qpos_actuator, order, _held=False):
        """As delta(), with the current base pose given (7 values) instead of the IMU and leg odometry."""
        if self.plan is None:
            return np.zeros(self.m.nu)
        if _held or i_tick % self.every == 0:
            # planned actuator-order targets -> joint order (actuator a sits at joint index order[a] = qpos index - 7)
            q43 = np.zeros(self.m.nq - 7)
            for a in range(self.m.nu):
                q43[order[a]] = planned_qpos_actuator[a]
            dq, info = self.solve(base_now, q43)
            out = np.zeros(self.m.nu)
            for k, a in enumerate(self.acts):
                out[a] = dq[k]
            self.delta_now = out
            if info['clipped'] and (self._last_log_t is None or float(t) - self._last_log_t >= 1.0):
                self.log.append([round(float(t), 3), info['req_pos_mm'], info['req_rot_deg'], True, info['reason']])
                self._last_log_t = float(t)
        return self.delta_now


def _rotvec(R):
    from scipy.spatial.transform import Rotation
    return Rotation.from_matrix(R).as_rotvec()


def _rotmat(rv):
    from scipy.spatial.transform import Rotation
    return Rotation.from_rotvec(rv).as_matrix()
