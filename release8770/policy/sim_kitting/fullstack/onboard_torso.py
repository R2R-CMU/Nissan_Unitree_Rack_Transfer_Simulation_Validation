"""Keep the torso upright while the robot walks between racks.

The walker is Unitree's legs-only recurrent controller. Identification runs with scripted walk requests
(mechanism/README.md, 2026-12-01) show it follows requests within a few cm/s when the torso is upright, with the
arm either in the carry pose or out to the side. With the torso turned 30 degrees and pitched 15 degrees back (as
when watching a held part or looking up at a shelf) it drifts backwards at 0.27 m/s under a zero request and gives
0.03 m/s for a 0.2 m/s forward request; with the torso leaning 25 degrees forward it drifts forwards.

So while the robot is asked to move in a walking phase, every waist target is scaled toward zero; it is restored
when the request is small (docked, or standing to look). Phases with the hand at a rack are untouched.
"""
import numpy as np

WALKING = ('localize', 'walk_to_source', 'carry', 'return_to_aisle', 'abandon_part', 'hold_for_localization')
RATE = .03          # change of the scale per 20 ms tick: fully out or in within 0.7 s
MOVING = (.08, .10)  # planar m/s, yaw rad/s
POCKET = ('enter', 'reach', 'close', 'lift', 'insert', 'lower', 'open', 'withdraw', 'abandon_part')


class UprightWhileWalking:
    def __init__(self, policy):
        self.p = policy
        self.inner = policy.update
        self.waist = np.array([policy.model.actuator(n).id for n in
                               ('waist_yaw_joint', 'waist_roll_joint', 'waist_pitch_joint')])
        self.scale = 1.
        self.ticks = 0
        self.hold_from_pocket = False
        self.request = np.zeros(3)
        self.visit = None
        self.arrived = False
        self.ready_ticks = 0
        policy.look_ready = True
        self.leg_inner = policy._leg
        policy._leg = self.leg
        policy.torso_scale = 1.
        policy.update = self.update

    def leg(self, cmd):
        self.request = np.asarray(cmd, float).copy()
        return self.leg_inner(cmd)

    def update(self, sample, frames):
        out = self.inner(sample, frames)
        p = self.p
        cmd = np.asarray(getattr(p, 'cmd', np.zeros(3)), float)
        moving = np.linalg.norm(cmd[:2]) > MOVING[0] or abs(cmd[2]) > MOVING[1]
        # (stock-upright5-et) While the robot stands waiting to see the signs again the torso is also brought
        # upright: it stops the stepping walker drifting, and the head camera faces the rack signs.
        # (stock-arrive2-ex, after review) The waist is left where it is while the hand is in a pocket: backing
        # out after giving a part up there, and a wait for the signs entered from a hand-at-rack phase. The arm
        # joints are held without re-solving in both, so straightening the torso would sweep the hand sideways.
        if p.phase != 'hold_for_localization':
            self.hold_from_pocket = p.phase in POCKET
        in_pocket = (p.phase == 'abandon_part' and getattr(p, 'abandon_inside', False)) or \
                    (p.phase == 'hold_for_localization' and self.hold_from_pocket)
        # (stock-srclook-fa) Standing at the source rack to look for the part, the torso must be where the look
        # stance put it: with it held upright the head camera's view ended below the top source row, and 29 of 80
        # top-row pillar and back-door pickups in registered orders ended "part not seen at the source" (0 of 46
        # in the cohorts that restore the torso there). While the walker is actually asked to stand still in
        # walk_to_source - as it is during the wait for a camera observation - or an observation of this order
        # is pending, the torso is restored.
        # (stock-dockreq-fg) The same rule now covers carry. The stock-docklook-fb latch is withdrawn (review,
        # 2026-12-02): it read the previous phase's docked flag on the tick the phase changed, so from the second
        # part of an order the torso stayed posed for the whole walk, and holding the torso posed at the dock
        # while waiting 1.2 s let the robot wander 60-110 mm off it. This is the rule of stock-upright3-er, which
        # ran in registered orders with no top-row source part missed (0 of 19): the torso is upright while the
        # walker is really asked to travel and restored when the request falls below the thresholds at a dock.
        if p.phase in ('walk_to_source', 'carry'):
            real = self.request
            # A docked robot is still asked for up to 0.23 rad/s of heading trim; that is not travel.
            moving = np.linalg.norm(real[:2]) > MOVING[0] or abs(real[2]) > .25
        looking = any(k[0] == p.order_index for k in getattr(p, 'pending_optics', {}))
        # (stock-docklook-fb) Once the robot has docked at a rack in walk_to_source or carry, the torso belongs to
        # the look: the source look stance, and the held-part gaze that turns the waist until the hand is in the
        # head camera's view before the part is inspected and turned. With the earlier rule the navigator's
        # trimming request kept the torso upright at the dock (largest waist angle about 1 degree when the held
        # part was inspected, against 10-29 degrees without the upright rule) and the gaze never acted. The torso
        # is restored from the first docked tick of the visit and stays restored until the phase changes.
        visit = (p.order_index, p.retries, p.phase)
        if visit != self.visit:
            self.visit, self.arrived = visit, False
        # (latch withdrawn; see above)
        goal = 0. if (not in_pocket and not looking and ((p.phase in WALKING and moving) or p.phase == 'hold_for_localization')) else 1.
        self.scale += float(np.clip(goal-self.scale, -RATE, RATE))
        p.torso_scale = self.scale    # the held-load gaze does not integrate while this is below 1
        # The controller waits for this before it inspects a part at a dock: the torso fully restored for 1.2 s
        # (the gaze needs about a second to centre the hand in the image).
        self.ready_ticks = self.ready_ticks+1 if self.scale >= .999 else 0
        p.look_ready = True    # gate withdrawn with the latch; kept as an attribute for physics.py
        if self.scale < 1.:
            out = out.copy()
            out[self.waist] *= self.scale
            self.ticks += 1
        return out

    def evidence(self):
        return dict(phases=WALKING, ticks_scaled=self.ticks)


def enable_upright_walking(policy):
    return UprightWhileWalking(policy)
