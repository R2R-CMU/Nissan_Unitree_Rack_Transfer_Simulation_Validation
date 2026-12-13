"""Fixed, replaceable source trays for the two upper back-door pockets."""

import copy

import numpy as np

from ..physics.scene import nums
from .compact_cell import cell, slot_name


def install_upper_door_trays(root):
    """Keep the shell supported and leave the front of the pickup flange free."""
    rack = root.find(".//body[@name='source_cart']")
    for index in (0, 3):
        prefix = slot_name("source", index)
        deck = rack.find(f"geom[@name='{prefix}_shelf']")
        original_center = np.fromstring(deck.get("pos"), sep=" ")
        original_half = np.fromstring(deck.get("size"), sep=" ")
        front, rear = original_center[0] + original_half[0] * np.array([-1.0, 1.0])
        _, y, shelf_z = cell("source", index)
        cutback = 0.392
        clear_half_width = 0.127
        deck.set("pos", nums([(cutback + rear) / 2, y, original_center[2]]))
        deck.set(
            "size", nums([(rear - cutback) / 2, original_half[1], original_half[2]])
        )
        for sign, side in ((-1, "left"), (1, "right")):
            # The two remaining side strips and the rear deck form one U tray.
            wing = copy.deepcopy(deck)
            wing.set("name", f"{prefix}_shelf_wing_{side}")
            wing.set(
                "pos",
                nums(
                    [
                        (front + cutback) / 2,
                        y + sign * (original_half[1] + clear_half_width) / 2,
                        original_center[2],
                    ]
                ),
            )
            wing.set(
                "size",
                nums(
                    [
                        (cutback - front) / 2,
                        (original_half[1] - clear_half_width) / 2,
                        original_half[2],
                    ]
                ),
            )
            rack.append(wing)
            # Shallow side guides behind the hand limit lateral drift of the
            # flat trim. They open toward the aisle and never capture the part.
            guide = copy.deepcopy(deck)
            guide.set("name", f"{prefix}_dunnage_shell_guide_{side}")
            guide.set("pos", nums([0.475, y + sign * 0.078, shelf_z + 0.011]))
            guide.set("size", nums([0.055, 0.006, 0.011]))
            guide.set("rgba", ".24 .26 .25 1")
            rack.append(guide)
