"""Track closure while carrying a door finisher and tighten the grip at its destination."""
import numpy as np


class DoorGrip:
    carrying = ('carry','orient_payload','preinsert','insert','lower')

    def __init__(self, policy):
        self.policy = policy
        self.inner = policy._run_task_policy
        self.reset()

    def reset(self):
        self.order = None
        self.last_loaded = None
        self.unloaded = 0
        self.boost_start = None
        self.notes = []

    def run(self):
        p = self.policy
        if p.part_type != 'back_door_finisher':
            return self.inner()
        if self.order != p.order_index:
            self.order = p.order_index
            self.last_loaded = None
            self.unloaded = 0
            self.boost_start = None
        if p.phase not in self.carrying or p.closure < .99:
            self.unloaded = 0
            # At intentional opening the normal motor gains take over.
            p.kp[p.fing_a] = 4.2
            p.kd[p.fing_a] = .052
            return self.inner()
        if p.seen_lift is None:
            return self.inner()
        if self.boost_start is None and p.phase == 'preinsert':
            self.boost_start = p.clock
            self.notes.append(dict(t=round(p.clock,3),event='destination_grip_ramp'))
        if self.boost_start is not None:
            u = np.clip((p.clock-self.boost_start)/.70,0,1)
            factor = 1. + .5*u*u*(3.-2.*u)
            p.kp[p.fing_a] = 4.2*factor
            p.kd[p.fing_a] = .052*np.sqrt(factor)

        # Compare the actual seven encoders to the fully closed finger template.
        # Opposition previously evidenced by the thumb and another digit must
        # disappear from *all* seven axes before we declare the load uncertain.
        enc = p.data.qpos[p.qadr[p.fing_a]]
        residual = abs(p.hand_shut-enc)
        if max(residual[:3]) > .040 and max(residual[3:]) > .040:
            self.last_loaded = p.clock
        self.unloaded = self.unloaded+1 if self.last_loaded is not None and np.max(residual)<.025 else 0
        if self.unloaded >= 3:
            self.notes.append(dict(t=round(p.clock,3),event='closed_hand_unloaded',last_opposed_s=round(self.last_loaded,3),
                                   residual_rad=np.round(residual,4).tolist()))
            p.events.append(dict(t=round(p.clock,3),event='closed_hand_unloaded'))
            return p._fail('load_lost_from_hand_encoders')
        return self.inner()


def enable_door_grip(policy):
    grip = DoorGrip(policy)
    policy._run_task_policy = grip.run
    return grip
