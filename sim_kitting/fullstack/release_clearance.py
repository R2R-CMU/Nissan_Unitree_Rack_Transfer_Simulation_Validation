"""Move the open right hand clear of an upright B-pillar before backing out."""

import numpy as np

from .physics import smooth


def enable_pillar_clearance(job, finger_clearance=False):
    """Keep the loaded hand still while opening and exit above the molded flange."""
    from .pocket_clearance import PocketClearance
    guard = PocketClearance(job.model) if finger_clearance else None
    normal_move = job._move_hand

    def move_hand(point, duration):
        if job.part_type != "lh_upper_b_pillar" or job.phase not in ("open", "withdraw"):
            return normal_move(point, duration)

        # The middle finger wraps behind the flange. Immediate rearward motion
        # can hook it even after all distal pads physically lose contact.
        if job.phase == "open":
            t = smooth(np.clip((job.stage_age - 0.50) / 0.43, 0.0, 1.0))
            desired = job.hand_start + t * np.array([0.0, 0.032, 0.037])
            return guard.adjust(job, desired) if guard and t > 0 else desired

        withdraw = smooth(np.clip(job.stage_age / 2.6, 0.0, 1.0))
        end = job.place + np.array([-0.29, 0.038, 0.058])
        desired = (1.0 - withdraw) * job.hand_start + withdraw * end
        return guard.adjust(job, desired) if guard else desired

    job._move_hand = move_hand
