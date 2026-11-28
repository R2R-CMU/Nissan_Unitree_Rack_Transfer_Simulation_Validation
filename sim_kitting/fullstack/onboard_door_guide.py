"""Removable V-guide insert and load inspection for the back-door finisher."""

import math
import xml.etree.ElementTree as ET

from ..physics.scene import nums
from .compact_cell import cell, slot_name
from .onboard_seating import SeatingPolicy
from .onboard_withdrawal import WithdrawalInspection


def install_door_guides(xml, pocket_families):
    root = ET.fromstring(xml)
    cart = root.find(".//body[@name='target_cart']")
    angle = math.radians(55)
    height = .042 * math.cos(angle)
    width = .042 * math.sin(angle)
    for slot, family in pocket_families.items():
        if family != "back_door_finisher":
            continue
        _, y, z = cell("target", slot)
        for i, side in enumerate((-1, 1)):
            name = f"{slot_name('target',slot)}_dunnage{i}"
            guide = cart.find(f"geom[@name='{name}']")
            if guide is None or guide.get('type') != 'box':
                raise ValueError(f"Expected two physical trim guides in {slot_name('target',slot)}")
            guide.set('pos', nums([.465, y-.038+side*(.012+width), z+height+.003]))
            guide.set('euler', nums([-side*angle, 0, 0]))
            guide.set('size', nums([.066, .003, .042]))
            guide.set('friction', '.20 .007 .001')
    return ET.tostring(root, encoding="unicode")


class DoorInspectionPolicy(SeatingPolicy):
    def _select(self):
        super()._select()
        self.withdrawal = WithdrawalInspection()

    def _run_task_policy(self):
        if self.part_type == "back_door_finisher":
            if self.phase == "extract" and self.deferred_lift:
                self.withdrawal.observe(self)
            if self.phase == "carry" and self.camera_frames:
                self._inspect_held()
        super()._run_task_policy()

    def _goto(self, phase):
        if (phase == "carry" and self.part_type == "back_door_finisher" and
                self.deferred_lift and self.withdrawal.still_held(self)):
            self.deferred_lift = False
            self.seen_lift = self.clock
            self.events.append(dict(t=round(self.clock,3), event="camera_confirmed_during_withdrawal",
                                    image_s=round(self.withdrawal.confirmed_at,3)))
        super()._goto(phase)
