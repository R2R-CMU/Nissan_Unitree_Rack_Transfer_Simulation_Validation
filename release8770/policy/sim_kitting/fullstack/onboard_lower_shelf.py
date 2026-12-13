"""Onboard pickup geometry for parts supplied flat on the lowest shelf."""
import numpy as np

from .compact_cell import cell
from .nissan_parts import NISSAN_PARTS

LOW_SHELF_APPROACH = frozenset(
    ("reach_pre", "enter", "reach", "close", "lift", "extract", "retry_open")
)
LOW_SHELF_REMEASURE = frozenset(("reach_pre", "enter", "reach"))


class LowerShelfInspection:
    def __init__(self):
        self.pitch = 0.0

    def constrain_supported_height(self, policy, observation):
        """Use a surveyed shelf only after the camera has found the requested part."""
        if observation is None or policy.source_slot // 5 != 2:
            return observation
        z = cell("source", policy.source_slot)[2] + NISSAN_PARTS[policy.part_type]["half"][2]
        # The supply recipe says the moulding rests flat. A tilted or raised item
        # needs its full visual estimate instead of the nominal support height.
        normal_z = policy.measured_pick_rotation[2, 2]
        if abs(observation["xyz"][2] - z) <= 0.030 and normal_z >= np.cos(np.deg2rad(25)):
            observation["xyz"][2] = z
            policy.initial_object[2] = z
        return observation

    def should_remeasure(self, policy):
        return policy.source_slot // 5 == 2 and policy.phase in LOW_SHELF_REMEASURE

    def additional_pitch(self, slot, phase):
        # Rotate the torso/arm together during entry to keep the target in the
        # fixed camera and within arm reach. Ramp over 0.34 s at 50 Hz.
        target = 0.17 if slot // 5 == 2 and phase in LOW_SHELF_APPROACH else 0.0
        self.pitch += np.clip(target - self.pitch, -0.01, 0.01)
        return self.pitch
