"""Evaluate NVIDIA's object-carrying mode and a heading command from the rack map."""

import numpy as np

from .sonic_rack import SonicRackLocomotion


class PayloadSonic(SonicRackLocomotion):
    def __init__(self, job, directory):
        super().__init__(job, directory)
        self.loaded_mode_updates = 0
        self.turn_in_place_updates = 0

    def motion_request(self, twist, speed, yaw):
        mode, magnitude, heading = super().motion_request(twist, speed, yaw)
        job = self.job
        if job.nav is None or not hasattr(job.nav, "control_pose"):
            return mode, magnitude, heading
        # The published V2 planner uses an absolute facing direction separate
        # from movement direction. A stationary translational goal may still
        # require several physical steps to turn squarely to the second rack.
        error = np.arctan2(
            np.sin(job.nav.control_yaw_world - job.nav.pose[2]),
            np.cos(job.nav.control_yaw_world - job.nav.pose[2]),
        )
        heading = yaw + np.clip(error, -0.46, 0.46)
        if abs(error) > 0.20 and mode == 0:
            mode = 1
            magnitude = 0.0
            self.turn_in_place_updates += 1
        if mode and job.phase == "carry" and job.proved and speed > 0.12:
            mode = 21  # Official V2 OBJECT_CARRYING motion style.
            magnitude = min(speed, 0.32)
            self.loaded_mode_updates += 1
        return mode, magnitude, heading
