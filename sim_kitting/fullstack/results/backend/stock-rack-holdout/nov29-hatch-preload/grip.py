"""Extra closing travel for a seated Dex3 grasp, from joint encoders alone."""
import numpy as np


class HatchPreload:
    def __init__(self, policy):
        self.p = policy
        self.original = policy.update
        self.axes = policy.fing_a[[1, 3, 5]]
        joints = policy.model.actuator_trnid[self.axes, 0]
        self.limits = policy.model.jnt_range[joints]
        self.direction = np.array([-1., 1., 1.])
        self.key = None
        self.active = False
        self.held_since = None
        self.extra = np.zeros(3)
        self.last_clock = None
        self.peak = 0.
        self.armed_t = None

    def update(self, sample, frames):
        p = self.p
        original = self.original(sample, frames)
        key = (p.order_index, p.retries)
        if key != self.key or p.phase.startswith('retry'):
            self.key = key
            self.active = False
            self.held_since = None
            self.extra[:] = 0.
        dt = .02 if self.last_clock is None else float(np.clip(sample.time-self.last_clock, 0., .04))
        self.last_clock = sample.time
        if p.part_type != 'upper_hatch_finisher':
            return original
        reference = p.hand_shut[[1, 3, 5]]
        lag = (p.closure*reference - sample.position[self.axes])*self.direction
        if p.phase == 'close' and p.closure >= .92 and not self.active:
            if lag[0] > .032 and max(lag[1:]) > .032:
                if self.held_since is None:
                    self.held_since = sample.time
                elif sample.time-self.held_since >= .12:
                    self.active = True
                    self.armed_t = float(sample.time)
                    p.events.append(dict(t=round(self.armed_t,3),event='hatch_pinch_preload'))
            else:
                self.held_since = None
        if not self.active or p.closure <= 0.:
            return original
        # At this grip stiffness 0.14 rad adds no more than 0.88 Nm of commanded bias.
        desired = np.clip(np.array([.23,.16,.16]) - lag, 0., .14)
        self.extra += np.clip(desired-self.extra, -.30*dt, .30*dt)
        output = original.copy()
        output[self.axes] = np.clip(original[self.axes] + self.direction*self.extra*p.closure,
                                    self.limits[:,0], self.limits[:,1])
        self.peak = max(self.peak,float(np.max(np.abs(output[self.axes]-original[self.axes]))))
        return output
