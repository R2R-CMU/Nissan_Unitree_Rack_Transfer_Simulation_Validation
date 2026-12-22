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


STANDOFF_RAMP_S = 3.0          # NOTES 39by: stand-off ramps in over 3 s (<= 100 mm / 3 s = 33 mm/s, below the 50 mm/s freeze)
FREEZE_DEPART_MM = 15.0                                         # DEVELOPMENT (NOTES 39bv amend. 2, --base-comp-guard): hand departure from hold start
FREEZE_SPEED_MM_S = 50.0                                        # DEVELOPMENT (NOTES 39bv): trailing 0.5 s mean of the predicted hand speed
GUARD_WINDOW_S = 0.5


def latch_waist_columns(out, acts, m, latch):
    """DEVELOPMENT (REPLAN_NOTES amend. 10a): a copy of the actuator-order offset with the waist entries of the correction
    joints replaced by the latched values (constant from the switch on); non-waist entries are unchanged."""
    out = np.array(out, float, copy=True)
    latch = np.asarray(latch, float)
    for a in np.asarray(acts, int):
        if 'waist' in m.joint(m.actuator_trnid[a, 0]).name:
            out[a] = latch[a]
    return out


def correction_joints(m, use_waist=True):
    """Actuator indices of the joints the correction may use: the right shoulder, elbow and wrist (no hand) and, if
    use_waist, the waist (NOTES 39bv, --base-comp-no-waist removes it)."""
    out = []
    for a in range(m.nu):
        name = m.joint(m.actuator_trnid[a, 0]).name
        if 'waist' in name:
            if use_waist:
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

    def __init__(self, m, every=20, pos_bound=POS_BOUND_M, rot_bound=ROT_BOUND_RAD, use_waist=True, lead_tau=0.0,
                 waist_lp_tau=None, standoff=None):
        """NOTES 39bw (default off): lead_tau > 0 adds a feed-forward lead of the offset rate (seconds) to the command (lag
        fix); waist_lp_tau > 0 takes the waist offset as a first-order low-pass of the full solve and re-solves the arm with
        the waist pinned (variant W; the arm takes the remainder)."""
        self.m = m
        self.every = int(every)
        self.lead_tau = float(lead_tau)
        self.waist_lp_tau = None if waist_lp_tau is None else float(waist_lp_tau)
        self._lead_prev = None
        self._lead_t = None
        self._last_lead_log_t = None
        self._wlp = None
        self.delta_raw = np.zeros(self.m.nu)
        self._arm = None
        self.waist_frozen = False        # DEVELOPMENT (amend. 10, R3/10a): arm-only correction (waist latched) from set_arm_only() on
        self.waist_latch = np.zeros(self.m.nu)
        self.cap_joint_log = []          # DEVELOPMENT (amend. 10): per-joint cap record (binding joint, requested, applied)
        if self.waist_lp_tau is not None:
            if not use_waist:
                raise ValueError('waist_lp_tau needs the waist in the correction')
            self._arm = BaseComp(m, every=every, pos_bound=pos_bound, rot_bound=rot_bound, use_waist=False, standoff=standoff)
        self.pos_bound, self.rot_bound = float(pos_bound), float(rot_bound)
        self.use_waist = bool(use_waist)
        # the clip reason is built from the bound in use (39bv: it was fixed at 15 mm and 2 deg for every bound)
        self.reason = 'required correction exceeds %g mm or %g deg; applied at the bound' % (1e3 * self.pos_bound,
                                                                                            float(np.degrees(self.rot_bound)))
        self.cap_log = []         # joint-cap hits, one row per second at most: [t, residual_mm, reason]
        self.freeze = None        # latched guard freeze: dict(t, reason, value); None while the correction runs
        self.guard_rows = []      # guard evaluations: [t, clear_mm (logged only), departure_mm, hand_speed_mm_s]
        # DEVELOPMENT (NOTES 39by, default off): stand-off offset (m, plan frame) added to the planned hand target
        self.standoff = np.zeros(3) if standoff is None else np.asarray(standoff, float).reshape(3).copy()
        self.plan_frame = None     # plan-base pose (7) the stand-off is given in (set by the bench)
        self._t_solve = None
        self._guard_hist = []     # (t, predicted hand position) for the trailing hand speed
        self._guard_ref = None    # predicted hand position at the first guard evaluation (hold start)
        self._last_cap_t = None
        self.acts = correction_joints(m, use_waist)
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
        self._reset_39bw_state()

    def _clip_total(self, out, q43):
        """Clip the total offset of each correction joint to the joint cap MAX_TOTAL_RAD and to the joint limits."""
        out = np.array(out, float)
        clipped = False
        for k, a in enumerate(self.acts):
            v = float(np.clip(out[a], -MAX_TOTAL_RAD, MAX_TOTAL_RAD))
            tgt = float(np.clip(q43[self.qidx[k]] + v, self.jlo[k], self.jhi[k]))
            v2 = tgt - q43[self.qidx[k]]
            clipped = clipped or abs(v2 - out[a]) > 1e-12
            out[a] = v2
        return out, clipped

    def _waist_lp_step(self, t, base_now, q43, out, order):
        """DEVELOPMENT (NOTES 39bw, W): the waist offset is a first-order low-pass (tau = waist_lp_tau) of the full solve's
        waist offset; the arm is re-solved with the waist pinned at that low-passed offset (the arm takes the remainder)."""
        wcols = [k for k, a in enumerate(self.acts) if 'waist' in self.m.joint(self.m.actuator_trnid[a, 0]).name]
        w_full = np.array([out[self.acts[k]] for k in wcols])
        if self._wlp is None:
            self._wlp = w_full.copy()
            self._wlp_t = t
        else:
            dt = max(t - self._wlp_t, 1e-6); self._wlp_t = t
            a_ = dt / (self.waist_lp_tau + dt)
            self._wlp = self._wlp + a_ * (w_full - self._wlp)
        q_pin = np.array(q43, float)
        for j, k in enumerate(wcols):
            q_pin[self.qidx[k]] += self._wlp[j]
        self._arm.plan = self.plan
        self._arm.plan_frame = self.plan_frame
        self._arm._t_solve = self._t_solve
        dqa, info = self._arm.solve(base_now, q43, q_start=q_pin)
        self._arm_info = info
        new = np.zeros(self.m.nu)
        for k, a in enumerate(self._arm.acts):
            new[a] = dqa[k]
        for j, k in enumerate(wcols):
            new[self.acts[k]] = self._wlp[j]
        return new

    def _fk(self, base, qpos_joint):
        d = self.scratch
        d.qpos[:7] = base
        d.qpos[7:] = qpos_joint
        mj.mj_kinematics(self.m, d)
        return d.xpos[self.body].copy(), d.xmat[self.body].reshape(3, 3).copy()

    def solve(self, base_now, planned_qpos, q_start=None):
        """Correction for the planned arm posture (qpos order, 43 values) so that the hand pose at base_now equals the hand
        pose the planned posture had at the plan-time base. q_start (NOTES 39bw, W) is the posture the iteration starts from
        (the waist pinned at its low-passed value); the target and the bound always come from planned_qpos. Returns
        (dq over correction joints relative to planned_qpos, info dict)."""
        base_plan = self.plan['base']
        p_tgt, R_tgt = self._fk(base_plan, planned_qpos)
        p_tgt = p_tgt + self.standoff_cap(self._t_solve)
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
        q = np.array(q_start if q_start is not None else planned_qpos, float)
        q0 = np.array(planned_qpos, float)
        cap_hit = False
        pre_total = np.zeros(len(self.qidx))         # DEVELOPMENT (amend. 10): the unclipped total of the iteration that hit the cap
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
            if self.waist_frozen:
                # DEVELOPMENT (amend. 10b): arm-only solve. The waist columns are masked, so the waist stays at its latched value
                # and the arm takes up the whole base error (the old solve shared it and the waist part was overwritten).
                J = J.copy()
                J[:, self._waist_k] = 0.0
            dq = J.T @ np.linalg.solve(J @ J.T + LAMBDA * np.eye(6), err)
            dq = np.clip(dq, -MAX_STEP_RAD, MAX_STEP_RAD)
            q[self.qidx] = q[self.qidx] + dq
            total = q[self.qidx] - q0[self.qidx]
            if bool(np.any(np.abs(total) > MAX_TOTAL_RAD)):
                pre_total = np.array(total, float, copy=True)
            cap_hit = cap_hit or bool(np.any(np.abs(total) > MAX_TOTAL_RAD))
            q[self.qidx] = q0[self.qidx] + np.clip(total, -MAX_TOTAL_RAD, MAX_TOTAL_RAD)
            q[self.qidx] = np.clip(q[self.qidx], self.jlo, self.jhi)     # joint limits
        dq_out = q[self.qidx] - q0[self.qidx]
        # residual of the solved posture against the target (what the joint cap and the joint limits left over)
        d.qpos[:7] = base_now
        d.qpos[7:] = q
        mj.mj_kinematics(self.m, d)
        p_f = d.xpos[self.body].copy(); R_f = d.xmat[self.body].reshape(3, 3).copy()
        resid_mm = 1e3 * float(np.linalg.norm(p_goal - p_f))
        info = dict(req_pos_mm=round(1e3 * req_pos, 3), req_rot_deg=round(float(np.degrees(req_rot)), 3), clipped=bool(clipped),
                    reason=None if not clipped else self.reason, cap_hit=bool(cap_hit), resid_mm=round(resid_mm, 3),
                    pre_cap_total=[round(float(v), 5) for v in pre_total])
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

    def set_arm_only(self):
        """DEVELOPMENT (amend. 10a): at the switch the waist entries of the correction are LATCHED at their current values
        (constant from then on); only the arm entries stay active. The latch is the correction in use at the switch
        (capture_pose resets it to zero, so at the settle capture the latch is zero)."""
        self.waist_latch = np.zeros(self.m.nu)
        if self.acts is not None:
            self.waist_latch = np.asarray(self.delta_now, float).copy()
        self._waist_k = np.array([k for k, a in enumerate(self.acts)
                                  if 'waist' in self.m.joint(self.m.actuator_trnid[a, 0]).name], int)
        self.waist_frozen = True

    def standoff_factor(self, t):
        """DEVELOPMENT (NOTES 39by): ramp of the stand-off from the capture time (0 before, 1 after STANDOFF_RAMP_S)."""
        if t is None or self.plan is None:
            return 1.0
        return float(np.clip((float(t) - float(self.plan['t'])) / STANDOFF_RAMP_S, 0.0, 1.0))

    def standoff_plan(self, t):
        """Stand-off at time t in the plan frame (metres)."""
        return self.standoff * self.standoff_factor(t)

    def standoff_cap(self, t):
        """Stand-off at time t in the capture (estimator) frame: v_cap = R_cap R_plan^T s, so that a hand at H_plan + s in the
        plan frame (guard mapping plan_T inv(cap)) is the hand at H_cap + v_cap in the capture frame."""
        s = self.standoff_plan(t)
        if not np.any(s):
            return np.zeros(3)
        if self.plan_frame is None or self.plan is None:
            raise ValueError('a stand-off needs the plan frame (NOTES 39by)')
        from scipy.spatial.transform import Rotation as _Rot
        def rot(p7):
            q = np.asarray(p7, float)[3:7]
            return _Rot.from_quat([q[1], q[2], q[3], q[0]]).as_matrix()
        return rot(self.plan['base']) @ rot(self.plan_frame).T @ s

    def planned_hand(self, base_plan, planned_qpos, t=None):
        """DEVELOPMENT (NOTES 39by): planned hand position in the plan frame, stand-off (ramped) included, for the guard."""
        return self._fk(np.asarray(base_plan, float), np.asarray(planned_qpos, float))[0] + self.standoff_plan(t)

    def guard_update(self, t, clear_mm, hand_pos, plan_hand_pos=None):
        """DEVELOPMENT (NOTES 39bv amendment 2, --base-comp-guard). One guard evaluation per call. clear_mm (predicted
        absolute part-rack clearance) is LOGGED ONLY: its base is 74 to 96 mm from truth in the 39bv records. The freeze uses
        the change: the policy-side hand estimate (hand_pos, FK of the predicted base and the sensed joints) departing from
        its first value (hold start) by more than FREEZE_DEPART_MM, or the trailing 0.5 s mean speed above FREEZE_SPEED_MM_S.
        The freeze is latched; the last delta is held. Returns the trailing speed (mm/s), None until the window is filled."""
        t = float(t)
        hp = np.asarray(hand_pos, float).copy()
        if plan_hand_pos is None:
            if self._guard_ref is None:
                self._guard_ref = hp
            depart_mm = 1e3 * float(np.linalg.norm(hp - self._guard_ref))
        else:
            # DEVELOPMENT (NOTES 39by, rehearsal): re-referenced to the planned hand pose at this tick; the departure and the
            # speed are those of the tracking error (hand minus planned hand)
            hp = hp - np.asarray(plan_hand_pos, float)
            depart_mm = 1e3 * float(np.linalg.norm(hp))
        self._guard_hist.append((t, hp))
        while self._guard_hist and t - self._guard_hist[0][0] > GUARD_WINDOW_S + 1e-9:
            self._guard_hist.pop(0)
        speed = None
        if len(self._guard_hist) >= 2 and t - self._guard_hist[0][0] >= GUARD_WINDOW_S - 1e-9:
            t0, p0 = self._guard_hist[0]
            speed = 1e3 * float(np.linalg.norm(hp - p0)) / max(t - t0, 1e-9)
        self.guard_rows.append([round(t, 3), None if clear_mm is None else round(float(clear_mm), 2), round(depart_mm, 2),
                                None if speed is None else round(speed, 2)])
        if self.freeze is None:
            if depart_mm > FREEZE_DEPART_MM:
                self.freeze = dict(t=round(t, 3), reason='predicted hand departure %.1f mm above %g mm' % (depart_mm, FREEZE_DEPART_MM),
                                   value=round(depart_mm, 2))
            elif speed is not None and speed > FREEZE_SPEED_MM_S:
                self.freeze = dict(t=round(t, 3), reason='predicted hand speed %.1f mm/s above %g mm/s' % (speed, FREEZE_SPEED_MM_S),
                                   value=round(float(speed), 2))
        return speed

    def _reset_39bw_state(self):
        """A new capture starts the lead and the low-pass from nothing (NOTES 39bw review finding 6)."""
        self.delta_raw = np.zeros(self.m.nu)
        self._lead_prev = None
        self._lead_t = None
        self._wlp = None

    def capture_pose(self, t, base7):
        """DEVELOPMENT (39bu, --planted-base): reference base pose from an estimator (7 values: xyz, wxyz), taken at the
        moment the stage starts. The position is the estimator's own frame, so only relative poses enter the solve."""
        self.plan = dict(t=float(t), base=np.asarray(base7, float).copy(), odo=np.zeros(2))
        self.delta_now = np.zeros(self.m.nu)
        self._reset_39bw_state()

    def delta_pose(self, t, i_tick, base_now, planned_qpos_actuator, order, _held=False):
        """As delta(), with the current base pose given (7 values) instead of the IMU and leg odometry."""
        if self.plan is None:
            return np.zeros(self.m.nu)
        if self.freeze is not None:
            # latched: the last solve's offset without the lead is held (NOTES 39bv, 39bw); arm-only (amend. 10) keeps the waist at zero
            self.delta_now = latch_waist_columns(self.delta_raw, self.acts, self.m, self.waist_latch) if self.waist_frozen else self.delta_raw.copy()
            return self.delta_now
        if _held or i_tick % self.every == 0:
            # planned actuator-order targets -> joint order (actuator a sits at joint index order[a] = qpos index - 7)
            q43 = np.zeros(self.m.nq - 7)
            for a in range(self.m.nu):
                q43[order[a]] = planned_qpos_actuator[a]
            self._t_solve = float(t)
            dq, info = self.solve(base_now, q43)
            out = np.zeros(self.m.nu)
            for k, a in enumerate(self.acts):
                out[a] = dq[k]
            if self._arm is not None:
                full_info = info
                out = self._waist_lp_step(float(t), base_now, q43, out, order)
                # the hand residual and the reason come from the arm solve that sets the final command (NOTES 39bw review)
                info = dict(self._arm_info, req_pos_mm=full_info['req_pos_mm'], req_rot_deg=full_info['req_rot_deg'],
                            clipped=bool(full_info['clipped'] or self._arm_info['clipped']),
                            reason=self._arm_info['reason'] if self._arm_info['clipped'] else full_info['reason'],
                            cap_hit=bool(full_info['cap_hit'] or self._arm_info['cap_hit']))
            self.delta_raw = out.copy()
            if self.lead_tau > 0.0:
                # feed-forward lead of the offset rate (NOTES 39bw, LF); no feedback term, so no loop gain to stabilise
                if self._lead_prev is not None and float(t) > self._lead_t:
                    out = self.delta_raw + self.lead_tau * (self.delta_raw - self._lead_prev) / (float(t) - self._lead_t)
                self._lead_prev = self.delta_raw.copy()
                self._lead_t = float(t)
                # the total offset, lead included, stays within the joint cap and the joint limits (clipped rows are logged)
                out, lead_clip = self._clip_total(out, q43)
                if lead_clip and (self._last_lead_log_t is None or float(t) - self._last_lead_log_t >= 1.0):
                    self.cap_log.append([round(float(t), 3), None, 'lead term clipped at the joint cap or limit'])
                    self._last_lead_log_t = float(t)
            if self.waist_frozen:
                out = latch_waist_columns(out, self.acts, self.m, self.waist_latch)
            self.delta_now = out
            if info['cap_hit'] and info.get('pre_cap_total') is not None and len(info['pre_cap_total']) == len(self.acts):
                # DEVELOPMENT (amend. 10): the binding joint is the one whose unclipped total exceeds the cap most; requested is
                # the unclipped total of that joint, applied is the value after the cap. Every 0.1 s.
                pre = np.asarray(info['pre_cap_total'], float)
                k = int(np.argmax(np.abs(pre) - MAX_TOTAL_RAD))
                a_bind = int(self.acts[k])
                if self.cap_joint_log == [] or float(t) - self.cap_joint_log[-1][0] >= 0.1:
                    self.cap_joint_log.append([round(float(t), 3), self.m.joint(self.m.actuator_trnid[a_bind, 0]).name,
                                               round(float(pre[k]), 4), round(float(np.clip(pre[k], -MAX_TOTAL_RAD, MAX_TOTAL_RAD)), 4)])
            if info['clipped'] and (self._last_log_t is None or float(t) - self._last_log_t >= 1.0):
                self.log.append([round(float(t), 3), info['req_pos_mm'], info['req_rot_deg'], True, info['reason']])
                self._last_log_t = float(t)
            if info['cap_hit'] and (self._last_cap_t is None or float(t) - self._last_cap_t >= 1.0):
                self.cap_log.append([round(float(t), 3), info['resid_mm'],
                                     'joint cap %g rad binds; applied at the cap' % MAX_TOTAL_RAD])
                self._last_cap_t = float(t)
        return self.delta_now


def _rotvec(R):
    from scipy.spatial.transform import Rotation
    return Rotation.from_matrix(R).as_rotvec()


def _rotmat(rv):
    from scipy.spatial.transform import Rotation
    return Rotation.from_rotvec(rv).as_matrix()
