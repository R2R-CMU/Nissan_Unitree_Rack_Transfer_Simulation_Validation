"""Smooth a loaded right-arm motor target while approaching the receiving shelf."""
import numpy as np


class LoadedArmRate:
    def __init__(self, policy):
        self.policy = policy
        self.original = policy.update
        self.positions = None
        self.velocity = np.zeros(len(policy.arm_a))
        self.stamp = None
        self.stats = {"active_ticks": 0, "requested_peak_rad_s": 0., "commanded_peak_rad_s": 0.}

    def update(self, sample, frames):
        p = self.policy
        previous_phase = p.phase
        command = self.original(sample, frames)
        requested = command[p.arm_a].copy()
        dt = 0 if self.stamp is None else sample.time - self.stamp
        self.stamp = sample.time
        if (p.part_type != 'back_door_finisher' or self.positions is None or not 0 < dt < .05
                or previous_phase not in ('preinsert', 'insert', 'lower')
                or p.phase not in ('preinsert', 'insert', 'lower')):
            self.positions = requested
            self.velocity.fill(0.)
            return command
        velocity_request = (requested - self.positions) / dt
        next_velocity = np.clip(velocity_request, -1.5, 1.5)
        self.velocity += np.clip(next_velocity - self.velocity, -8.*dt, 8.*dt)
        next_position = np.clip(self.positions + dt * self.velocity, *p.limits.T)
        self.stats['active_ticks'] += 1
        self.stats['requested_peak_rad_s'] = max(self.stats['requested_peak_rad_s'], float(np.abs(velocity_request).max()))
        self.stats['commanded_peak_rad_s'] = max(self.stats['commanded_peak_rad_s'], float(np.abs((next_position-self.positions)/dt).max()))
        self.positions = next_position
        result = command.copy()
        result[p.arm_a] = next_position
        return result


def enable(policy):
    limiter = LoadedArmRate(policy)
    policy.update = limiter.update
    return limiter
