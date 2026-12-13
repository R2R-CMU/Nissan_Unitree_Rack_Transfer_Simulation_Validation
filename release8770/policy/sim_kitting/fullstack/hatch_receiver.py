"""Experimental removable insert for the curved end of the upper hatch finisher."""

from xml.etree import ElementTree as ET

from ..physics.scene import nums
from .compact_cell import cell, slot_name
from .compact_trials import GuidedPocketTrial


class WideHatchReceiverTrial(GuidedPocketTrial):
    def __init__(self, *args, **kwargs):
        super().__init__(*args, nose_pocket=True, **kwargs)

    def _make_scene(self, *args):
        root = ET.fromstring(super()._make_scene(*args))
        for slot, family in self.pocket_part_types.items():
            if family != "upper_hatch_finisher":
                continue
            prefix = slot_name("target", slot)
            _, center, floor = cell("target", slot)
            for side in (-1, 1):
                cheek = root.find(f".//geom[@name='{prefix}_dunnage_cheek{side}']")
                cheek.set("pos", nums([0.491, center - 0.039 + side * 0.035, floor + 0.055]))
                cheek.set("euler", nums([-side * 0.52, 0.0, 0.0]))
                cheek.set("size", ".052 .004 .031")
                foot = root.find(f".//geom[@name='{prefix}_dunnage_foot{side}']")
                foot.set("size", ".038 .012 .004")
        return ET.tostring(root, encoding="unicode")

    def summary(self):
        report = super().summary()
        report["hatch_receiver"] = "wide, low nose cradle with extended bottom supports"
        return report
