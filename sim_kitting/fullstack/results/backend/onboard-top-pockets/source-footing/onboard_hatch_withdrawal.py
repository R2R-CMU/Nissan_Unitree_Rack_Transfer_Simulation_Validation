"""A bounded, rack-aligned withdrawal while the hatch is inside the source pocket."""
import numpy as np

from ..physics.industrial_cell import MOUTH_X


class HatchWithdrawal:
    def __init__(self, policy, grip):
        self.policy, self.grip = policy, grip
        self.original = policy._run_task_policy
        self.start = None
        self.notes = []
        self.handoff = None
        self.last_gait = np.zeros(3)
        self.leg_original = policy._leg
        self.read_nav_original = policy._read_navigation_pose
        policy._leg = self.leg
        policy._read_navigation_pose = self.read_nav
        self.last_station = None

    def read_nav(self):
        p = self.policy
        self.read_nav_original()
        if self.handoff is None:
            return
        station = p.nav.active_station
        if station != self.last_station:
            # A new rack gives the same stance different map coordinates.
            p.previous_xy = p.pose_estimate[:2].copy()
            p.filtered_v[:] = 0.
            p.velocity_integral[:] = 0.
            self.last_station = station

    def leg(self, requested):
        p = self.policy
        speed = np.asarray(requested).copy()
        if self.in_transition():
            # Preserve the last actual command at grasp inspection/carry entry.
            # SONIC receives a ramp while the seven arm joints fold for transport.
            delta = np.array([.32, .32, .40]) * .02
            speed = self.last_gait + np.clip(speed - self.last_gait, -delta, delta)
        self.last_gait = speed.copy()
        return self.leg_original(speed)

    def in_transition(self):
        p = self.policy
        return (self.handoff is not None and p.phase in ('inspect_load', 'carry')
                and p.clock - self.handoff < 2.5)

    def run(self):
        p, grip = self.policy, self.grip
        if p.phase != 'extract' or not grip.enabled() or grip.stock is None:
            self.start = None
            if self.in_transition():
                prior = p.targetq[p.arm_a].copy()
                result = self.original()
                # Limit the commanded joint motion while settling the workpiece.
                maximum_step = .020 * np.array([.95,.95,.95,1.05,1.20,1.20,1.20])
                p.targetq[p.arm_a] = prior + np.clip(p.targetq[p.arm_a] - prior,
                                                     -maximum_step, maximum_step)
                return result
            if p.phase not in ('inspect_load','carry'):
                self.handoff = None
            return self.original()
        if grip.fresh is not None:
            frame, grip.fresh = grip.fresh, None
            grip.measure(frame)
        if grip.rack is None or p.clock - grip.rack_t > .9:
            p._leg(np.zeros(3))
            if p.stage_age > 6.0:
                p._fail('source_withdrawal_view_lost')
            return
        offset, R = grip.rack
        palm = R @ p.data.site_xpos[p.tool_id] + offset
        pelvis = R @ p.data.body('pelvis').xpos + offset
        torso_R = R @ p.data.body('pelvis').xmat.reshape(3,3)
        q = p.data.qpos[p.qadr[p.fing_a]]
        if self.start is None:
            self.start = palm.copy()
            self.base = pelvis.copy()
            self.axis = R @ p.data.site_xmat[p.tool_id].reshape(3,3)
            self.last_base = pelvis[:2].copy()
            self.base_velocity = np.zeros(2)
            self.walk = np.zeros(3)
            self.speed, self.travel = 0., 0.
            self.aperture = q.copy()
            self.last_clock = p.clock - .02
            self.clear = False
            self.notes.append((round(p.clock,3),'start',round(float(palm[0]),3)))
        dt = np.clip(p.clock - self.last_clock, .005, .05)
        self.last_clock = p.clock
        moved = self.start[0] - palm[0]
        envelope = .108  # deepest molded rib and allowance for the in-hand offset
        if not self.clear and palm[0] + envelope < MOUTH_X:
            self.clear = True
            self.notes.append((round(p.clock,3),'cleared_lip',round(float(moved),3)))
        goal = self.start - np.array([self.travel, 0., 0.])
        lag = np.max(np.abs(palm - goal))
        # A Dex3 encoder departing its loaded aperture slows the pull. Encoder
        # agreement never certifies the load or permits release on its own.
        slipping = np.max(np.abs(q - self.aperture)) > .20
        vmax = .19 if self.clear else .080
        limit = .4 if self.clear else .16
        if lag > .036 or slipping:
            vmax = min(vmax, .025)
        # Brake into the final pose, as well as when the aperture changes.
        remaining = max(0., .29 - self.travel)
        vmax = min(vmax, np.sqrt(2 * limit * remaining))
        self.speed += np.clip(vmax-self.speed, -limit*dt, limit*dt)
        self.travel = min(.29, self.travel + self.speed*dt)
        goal[0] = self.start[0] - self.travel
        # The first centimeters come from the arm. Feet ease back as the elbow
        # folds, then finish backing out after the part is clear of the shelf.
        shift = min(.26, max(0., self.travel-.045) * (.72 if not self.clear else 1.))
        base_goal = self.base[:2] - np.array([shift, 0.])
        v = np.clip((pelvis[:2]-self.last_base)/dt, -.8, .8)
        self.base_velocity = .85*self.base_velocity + .15*v
        self.last_base = pelvis[:2].copy()
        base_cmd = torso_R[:2,:2].T @ (2.4*(base_goal-pelvis[:2]) - .65*self.base_velocity)
        heading = np.arctan2(torso_R[1,0],torso_R[0,0])
        desired = np.clip(np.r_[base_cmd, -1.4*heading],[-.20,-.12,-.16],[.12,.12,.16])
        # Direct changes of base twist previously excited the gait while holding stock.
        self.walk += np.clip(desired-self.walk,-.50*dt,.50*dt)
        p.cmd = self.walk.copy()
        p._leg(p.cmd)
        seed = p.targetq[p.arm_a]
        solution = grip.ik_original(R.T @ (goal - offset), R.T @ self.axis, seed)
        p.targetq[p.arm_a] = seed + np.clip(solution-seed,-.10,.10)
        p.targetq[p.fing_a] = p.closure*p.hand_shut
        measured_clear = self.clear and palm[0] + envelope < MOUTH_X - .025 and moved > .225
        if measured_clear and p.camera_frames:
            part = p._inspect_held()
            if p._is_extracted(part):
                p.deferred_lift = False
                p.seen_lift = p.clock
                p.events.append(dict(t=round(p.clock,3), event='camera_confirmed_grasp_outside_source'))
                self.handoff = p.clock
                self.last_station = p.nav.active_station
                self.notes.append((round(p.clock,3),'measured_withdrawal',round(float(moved),3)))
                p._goto('carry')
                return
        if self.clear and moved > .255 and self.travel >= .27:
            self.handoff = p.clock
            self.last_station = p.nav.active_station
            self.notes.append((round(p.clock,3),'withdrawn',round(float(moved),3)))
            p._goto('carry')
        elif p.stage_age > 6.0:
            p._fail('source_withdrawal_incomplete')


def enable_hatch_withdrawal(policy, grip):
    withdrawal = HatchWithdrawal(policy, grip)
    policy._run_task_policy = withdrawal.run
    return withdrawal
