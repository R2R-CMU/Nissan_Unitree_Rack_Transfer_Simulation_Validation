"""Test a gait handoff in the open aisle while reserving precision docking for Unitree."""

import numpy as np

from ..locomotion.aisle import KD, KP
from . import sonic
from .sonic_rack import SonicRackLocomotion


class AisleSonic(SonicRackLocomotion):
    """Blend two physical leg controllers using observed aisle position, never root state writes."""

    def __init__(self, job, directory):
        self.unitree_commands = job._leg
        self.weight = 0.0
        self.full_sonic_updates = 0
        self.loaded_sonic_bilateral_samples = 0
        self.first_sonic_position = None
        self.sonic_distance = 0.0
        super().__init__(job, directory)
        job.kp[job.leg_a], job.kd[job.leg_a] = KP, KD

    def use_tracker(self, twist, covered, remaining):
        return self.job.phase == "carry" and covered > 0.12 and remaining > 0.55

    def command(self, twist):
        job = self.job
        self.unitree_commands(twist)
        local_targets = job.targetq[job.leg_a].copy()
        if hasattr(job.nav, "control_pose"):
            from .compact_cell import cell, world

            order = job.orders[job.order_index]
            docks = []
            for station in ("source", "target"):
                clearance = cell(station, order[station]).copy()
                clearance[0] = -0.27
                clearance[1] += 0.145
                docks.append(world(station, clearance)[:2])
            position = job.nav.pose[:2]
            covered = np.linalg.norm(position - docks[0])
            remaining = np.linalg.norm(position - docks[1])
            progress = float(
                np.dot(position - docks[0], docks[1] - docks[0])
                / np.linalg.norm(docks[1] - docks[0])
            )
        else:
            position = job.pose_estimate[:2]
            y = position[1]
            remaining = job.target_y + 0.145 - y
            covered = y - (job.source_y + 0.145)
            progress = float(y)
        use_sonic = self.use_tracker(twist, covered, remaining)
        previous = self.weight
        self.weight = float(
            np.clip(self.weight + (0.025 if use_sonic else -0.025), 0, 1)
        )
        if self.weight > 0:
            if previous == 0:
                self.reference = None
                self.tracker.history.clear()
                self.tracker.action.fill(0.0)
            super().command(twist)
            policy_targets = job.targetq[job.leg_a].copy()
            job.targetq[job.leg_a] = (
                1 - self.weight
            ) * local_targets + self.weight * policy_targets
            if self.weight >= 0.999:
                self.full_sonic_updates += 1
                self.loaded_sonic_bilateral_samples += int(job._bilateral())
                if self.first_sonic_position is None:
                    self.first_sonic_position = progress
                self.sonic_distance = max(
                    self.sonic_distance, abs(progress - self.first_sonic_position)
                )
        job.kp[job.leg_a] = (1 - self.weight) * KP + self.weight * sonic.KP[:12]
        job.kd[job.leg_a] = (1 - self.weight) * KD + self.weight * sonic.KD[:12]
