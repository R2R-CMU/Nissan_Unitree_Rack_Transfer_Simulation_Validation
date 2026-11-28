"""Keep the Dex3 thumb outside the front edge as a hatch settles on the top shelf."""
import numpy as np
from .compact_cell import world


class TopPocket:
    def __init__(self, policy):
        self.policy = policy
        self.next_phase = policy._goto
        self.previous_update = policy.update
        self.gaze = np.zeros(2)
        self.gaze_motors = [policy.model.actuator('waist_' + axis + '_joint').id for axis in ('yaw', 'pitch')]
        self.wrist_setback = .036
        self.notes = []
        self.adjusted = False

    def active(self):
        p = self.policy
        return p.target_slot < 5 and p.part_type == 'upper_hatch_finisher'

    def transition(self, phase):
        p = self.policy
        if phase == 'aisle_ready':
            self.adjusted = False
        if self.active() and phase == 'preinsert' and not self.adjusted:
            # Let the farther end settle on the shelf while the thumb remains
            # on the aisle side of its steel lip. The requested pocket stays fixed.
            self.adjusted = True
            p.place[0] -= self.wrist_setback
        if self.active() and phase == 'open' and p.phase == 'lower':
            actual = p._in_map(p.data.site_xpos[p.tool_id])
            residual = actual - (p.place + [0., 0., .003])
            if abs(residual[2]) > .018 or np.linalg.norm(residual[:2]) > .043:
                if p.stage_age < 3.0:
                    return
                self.notes.append(dict(t=p.clock, reason='wrist_above_top_seat', residual_mm=(1000*residual).tolist()))
                p._fail('top_pocket_wrist_not_seated')
                return
        self.next_phase(phase)

    def update(self, sample, frames):
        p = self.policy
        result = self.previous_update(sample,frames)
        if self.active() and p.phase == 'verify_placement':
            # Turn the existing waist toward the released part. The head camera
            # is rigidly mounted, so its observed viewing error drives the motors.
            cam = p.data.cam('g1_head_rgb')
            offset = cam.xmat.reshape(3,3).T @ (world('target',p.dest) - cam.xpos)
            x, y, z = offset
            adjust = np.array([-np.arctan2(x,-z),-np.arctan2(y,-z)])
            target = np.clip(self.gaze+adjust,[-.52,-.34],[.52,.34])
            self.gaze += np.clip(target-self.gaze,-.012,.012)
        else:
            self.gaze -= np.clip(self.gaze,-.012,.012)
        result[self.gaze_motors] += self.gaze
        return result


def enable_top_pocket(policy):
    controller = TopPocket(policy)
    policy._goto = controller.transition
    policy.update = controller.update
    return controller
