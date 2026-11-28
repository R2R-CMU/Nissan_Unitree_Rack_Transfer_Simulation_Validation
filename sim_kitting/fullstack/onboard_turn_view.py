"""Bring a turned workpiece into the head camera while holding its wrist orientation."""
import numpy as np
from .physics import smooth


class TurnInspection:
    def __init__(self):
        self.count = 0

    def begin(self, policy):
        if self.count >= 1 or not policy._bilateral():
            return False
        palm = policy.data.site("grasp_center")
        cam = policy.data.cam("g1_head_rgb")
        self.start = palm.xpos.copy()
        self.orientation = palm.xmat.reshape(3,3).copy()
        depth = np.clip(-(cam.xmat.reshape(3,3).T @ (self.start - cam.xpos))[2], .36, .45)
        # Keep the right hand slightly right of the optical axis, away from the chest.
        desired = cam.xpos + cam.xmat.reshape(3,3) @ [0.07, -0.005, -depth]
        delta = desired - self.start
        self.end = self.start + delta * min(1., .19 / max(1e-6, np.linalg.norm(delta)))
        self.last_exposure = -1.
        self.count += 1
        policy._goto("present_turned_part")
        return True

    def tick(self, policy):
        policy.cmd = policy.nav.command("target", policy.target_slot, goal_offset_x=-.295)
        policy._read_navigation_pose()
        policy._leg(policy.cmd)
        alpha = smooth(min(policy.stage_age / 1.2, 1.))
        target = (1.-alpha)*self.start + alpha*self.end
        policy.target_hand = policy._in_map(target)
        policy.targetq[policy.arm_a] = policy._ik(target, self.orientation, policy.targetq[policy.arm_a])
        policy.targetq[policy.fing_a] = policy.hand_shut
        if policy.stage_age > .32 and policy.camera_frames:
            observed = policy._inspect_held()
            if observed is not None and policy.part_exposure is not None and policy.part_exposure > self.last_exposure:
                self.last_exposure = policy.part_exposure
                degrees = policy._placement_from_observation(observed)
                if degrees <= 15:
                    policy.events.append(dict(t=round(policy.clock,3), event="visual_turn_confirmation", error_deg=round(degrees,2)))
                    policy._goto("preinsert")
                    return
                if policy.stage_age > 1.15:
                    policy.turn_attempts += 1
                    policy._goto("orient_payload")
                    return
        if policy.stage_age > 2.5:
            policy._fail("turn_inspection_unavailable")
