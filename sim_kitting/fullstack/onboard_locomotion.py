"""Bound loaded G1 turns using its pelvis gyro and surveyed-rack odometry."""
from collections import Counter

import numpy as np

from .compact_cell import YAW, cell, world
from .navigation import wrap, yaw_rotation
from .sonic_transfer import AisleSonic


class GuardedAisleSonic(AisleSonic):
    """Use the precision gait to turn. Let SONIC translate in the aligned aisle."""

    def __init__(self, job, directory):
        self.mode_name = 'idle'
        self.ticks_by_mode = Counter()
        self.previous_world = None
        self.world_velocity = np.zeros(2)
        self.preceding_twist = np.zeros(3)
        self.aligned_since = None
        self.docking = False
        super().__init__(job, directory)

    def use_tracker(self, twist, covered, remaining):
        return self.mode_name == 'traverse' and super().use_tracker(twist, covered, remaining)

    def _mode(self, name):
        if self.mode_name != name:
            self.job.events.append(dict(t=round(self.job.clock,3), event='loaded_aisle_'+name))
            self.mode_name = name

    def command(self, twist):
        job = self.job
        if job.phase != 'carry' or job.nav.active_station != 'target':
            self.previous_world = None
            self.world_velocity.fill(0.)
            self.preceding_twist.fill(0.)
            self.aligned_since = None
            self.docking = False
            self.mode_name = 'idle'
            return super().command(twist)

        position = job.nav.pose[:2]
        heading = job.nav.pose[2]
        if self.previous_world is not None:
            interval = job.clock-self.previous_world[0]
            if interval > 1e-6:
                measured = (position-self.previous_world[1])/interval
                alpha = 1-np.exp(-interval/.15)
                self.world_velocity += alpha*(measured-self.world_velocity)
        self.previous_world = (job.clock,position.copy())
        speed = np.linalg.norm(self.world_velocity)
        body_velocity = yaw_rotation(heading)[:2,:2].T@self.world_velocity
        angular_rate = job.data.qvel[5]  # The policy copy holds a pelvis gyro sample.
        target = cell('target',job.target_slot)
        target[0] = -.27
        target[1] += job.target_dock_lateral
        remaining = np.linalg.norm(world('target',target)[:2]-position)
        error = wrap(YAW['target']-heading)
        # Begin blending back before entering the final row. The existing gait
        # takes 0.8s to hand off and the walking robot still carries momentum.
        if remaining < .46 + .8*speed + speed**2/(2*1.4):
            self.docking = True
        if self.mode_name == 'idle' or (abs(error)>.48 and self.mode_name!='pivot'):
            self._mode('pivot')
            self.aligned_since = None
        if self.mode_name == 'pivot':
            if abs(error)<.20 and abs(angular_rate)<.50 and speed<.30:
                if self.aligned_since is None:
                    self.aligned_since = job.clock
            else:
                self.aligned_since = None
            if self.aligned_since is not None and job.clock-self.aligned_since>=.20:
                self._mode('dock' if self.docking else 'traverse')

        if self.mode_name == 'pivot':
            job.velocity_integral.fill(0.)
            desired = np.r_[np.clip(-.42*body_velocity,-.10,.10),
                            np.clip(.95*error-.16*angular_rate,-.32,.32)]
        else:
            self._mode('dock' if self.docking else 'traverse')
            desired = np.asarray(twist).copy()
            cap = .24 if self.docking else .28
            desired[:2] *= min(1.,cap/max(1e-8,np.linalg.norm(desired[:2])))
            desired[2] = np.clip(.95*error-.16*angular_rate,-.30,.30)
        # Limit the change at each 50 Hz motor update, including the first
        # translation after rotation settles.
        self.preceding_twist += np.clip(desired-self.preceding_twist,
                                        [-.018,-.018,-.027],[.018,.018,.027])
        self.ticks_by_mode[self.mode_name] += 1
        return super().command(self.preceding_twist)

    def stats(self):
        return dict(mode=self.mode_name, ticks=dict(self.ticks_by_mode), sonic_updates=self.full_sonic_updates)
