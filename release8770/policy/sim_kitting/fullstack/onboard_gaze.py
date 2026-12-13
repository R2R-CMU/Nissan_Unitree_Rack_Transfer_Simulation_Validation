"""Turn the torso-mounted head camera toward a held load before the controller inspects it.

The head camera is fixed to the torso. At the docked carry pose and at the
source inspection pose the right hand sits near the lower-right image corner,
so a securely held part was cropped by the frame and the load check stopped
the order. This servo uses robot FK only: it yaws and pitches the waist until
the grasp centre lies near the image centre. The reach solver compensates the
arm, so the hand holds its commanded pose while the camera turns.
"""
import numpy as np

from .compact_cell import world

AXES = ('waist_yaw_joint', 'waist_pitch_joint')
LIMIT = np.array([[-.55, .55], [-.45, .30]])
RATE = np.array([.016, .010])      # rad per 20 ms tick
GAIN = .35
DEADBAND = np.deg2rad(2.5)
# Aim slightly beyond the palm, where the gripped trim extends.
AIM_IN_TOOL = np.array([.03, 0., 0.])


class HeldLoadGaze:
    def __init__(self, policy):
        m = policy.model
        self.policy = policy
        self.axes = np.array([m.actuator(n).id for n in AXES])
        self.offset = np.zeros(2)
        self.active_ticks = 0
        self.held_ticks = 0
        self.placement_ticks = 0
        self.peak = np.zeros(2)
        self.inner = policy.update
        policy.update = self.update

    def wanted(self):
        p = self.policy
        if p.status != 'running' and not p.pending_optics:
            return False
        if p.phase == 'inspect_load':
            return True
        waiting = any(key[2] == 'load_observation_missing' for key in p.pending_optics)
        # Start on the final approach leg. When the docked check passed within a few ticks the
        # torso had not centred on the hand, and the gaze was then frozen there through the turn.
        final_leg = (len(p.nav.route) == 1 and p.stage_age > 2. and
                     np.linalg.norm(np.asarray(p.nav.route[0])-p.nav.pose[:2]) < .35)
        return p.phase == 'carry' and (p.nav.at_goal or waiting or final_leg)

    def placed(self):
        """Look at the pocket where the released part should be, from the rack map and work order."""
        p = self.policy
        if p.status != 'running' or (p.target_slot < 5 and p.part_type == 'upper_hatch_finisher'
                                     and not {'wrist', 'rack'} & set(getattr(p, 'cameras', ()))):
            return False    # without a wrist camera the top-row hatch has its own waist inspection
        return p.phase == 'verify_placement' or (p.phase == 'withdraw' and p.stage_age > 1.)

    def update(self, sample, frames):
        p = self.policy
        out = self.inner(sample, frames)
        step = -self.offset
        if getattr(p, 'torso_scale', 1.) < .999:
            # The torso is being held upright for walking: do not integrate an offset that cannot act.
            step = np.zeros(2)
        elif p.phase == 'orient_payload' and p.status == 'running':
            # The wrist turn is a joint-space move planned with the torso where
            # it is now. Hold the gaze so the hand stays in view and on plan.
            step = np.zeros(2)
            self.held_ticks += 1
        elif self.wanted() or self.placed():
            camera = p.data.cam('g1_head_rgb')
            tool = p.data.site('grasp_center')
            if self.placed():
                aim = world('target', p.dest)
                self.placement_ticks += 1
            else:
                aim = tool.xpos+tool.xmat.reshape(3, 3)@AIM_IN_TOOL
            x, y, z = camera.xmat.reshape(3, 3).T@(aim-camera.xpos)
            if z < -.05:
                right, up = np.arctan2(x, -z), np.arctan2(y, -z)
                # Positive waist yaw turns left; positive waist pitch leans forward and looks down.
                error = np.array([-right, -up])
                error[np.abs(error) < DEADBAND] = 0.
                step = GAIN*error
            self.active_ticks += 1
        self.offset = np.clip(self.offset+np.clip(step, -RATE, RATE), LIMIT[:, 0], LIMIT[:, 1])
        self.peak = np.maximum(self.peak, np.abs(self.offset))
        out[self.axes] += self.offset
        return out

    def evidence(self):
        return dict(joints=list(AXES), active_ticks=self.active_ticks, held_through_turn_ticks=self.held_ticks, placement_gaze_ticks=self.placement_ticks,
                    peak_offset_rad=[round(float(v), 3) for v in self.peak],
                    inputs='joint encoders and calibrated head-camera mount only')


def enable_held_load_gaze(policy):
    return HeldLoadGaze(policy)
