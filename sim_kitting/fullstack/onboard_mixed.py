"""Run the three demonstrated part skills in one persistent rack-to-rack workcell."""
import xml.etree.ElementTree as ET

from .onboard_door_guide import DoorInspectionPolicy, install_door_guides
from .onboard_fixture import clear_hatch_flange
from .onboard_flush import COLOUR_MARK, FlushSerialVision
from .onboard_recovery import InspectionPolicy
from .onboard_seating import SeatingPolicy
from .onboard_vision import OnboardVision, prepare_onboard_scene


HATCH = 'upper_hatch_finisher'
DOOR = 'back_door_finisher'
PILLAR = 'lh_upper_b_pillar'


def prepare_mixed_scene(xml, stock, pocket_families):
    if len(stock) != 15 or set(pocket_families) != set(range(15)):
        raise ValueError('The cart needs an assigned fixture at every destination.')
    xml = clear_hatch_flange(xml, pocket_families)
    xml = install_door_guides(xml, pocket_families)
    root = ET.fromstring(xml)
    for number, family in enumerate(stock, 1):
        if family == HATCH:
            continue
        body = root.find(f".//body[@name='part_{number:02d}']")
        for geom in body.findall('geom'):
            if COLOUR_MARK.fullmatch(geom.get('name', '')):
                if any(float(geom.get(attr, '0')) != 0 for attr in ('mass', 'contype', 'conaffinity')):
                    raise ValueError('The optical marker affects workpiece dynamics.')
                body.remove(geom)
    return prepare_onboard_scene(ET.tostring(root, encoding='unicode'), stock, door_front=True)


class MixedShipmentPolicy(DoorInspectionPolicy):
    posture_families = frozenset((DOOR,))
    rack_relative_pillar_release = False

    def _select(self):
        super()._select()
        if self.part_type not in (PILLAR, HATCH, DOOR):
            raise ValueError(f'Unexpected work order family {self.part_type!r}.')
        self.vision = OnboardVision() if self.part_type == HATCH else FlushSerialVision()
        if self.part_type == DOOR:
            self.vision.serial_reader.door_front = True
        # All orders share one odometer, navigator and body. The only change at
        # handover is the skill specified by the serialised work order.
        if hasattr(self, 'pose_waist') and self.part_type != DOOR:
            self.pose_waist[:] = 0.
            self.targetq[self.waist_act] = 0.

    def _ik(self, xyz, rotation, seed_q=None):
        if self.part_type == DOOR:
            return super()._ik(xyz, rotation, seed_q)
        return InspectionPolicy._ik(self, xyz, rotation, seed_q)

    def _check_lift(self):
        # Both the G/L and the door-finisher variants use the standard
        # inspection at lift for their respective workpieces.
        return InspectionPolicy._check_lift(self)

    def _goto(self, phase):
        if self.part_type == DOOR:
            return super()._goto(phase)
        return InspectionPolicy._goto(self, phase)

    def _view(self, around, prior):
        if self.rack_relative_pillar_release and self.part_type == PILLAR and self.phase in ('withdraw', 'verify_placement'):
            return SeatingPolicy._view(self, around, prior)
        if self.part_type == DOOR:
            return super()._view(around, prior)
        return InspectionPolicy._view(self, around, prior)

    def update(self, sample, frames):
        if self.part_type == DOOR:
            return super().update(sample, frames)
        return InspectionPolicy.update(self, sample, frames)
