"""Guide the Dex3 clear of the hatch's inside rib as it opens."""
import numpy as np


def enable_hatch_lateral_release(policy):
    original = policy._move_hand

    def move_hand(goal, duration):
        point = original(goal, duration)
        if policy.phase == "open" and policy.part_type == "upper_hatch_finisher":
            # Keep the pinch centred while the thumb disengages. Then slide
            # across the rack pocket before the extended middle finger meets
            # the rib. The existing withdrawal starts from the measured palm.
            progress = float(np.clip((policy.stage_age - .15) / .28, 0., 1.))
            point = point.copy()
            point[1] += .040 * progress**2 * (3. - 2. * progress)
        return point

    policy._move_hand = move_hand
