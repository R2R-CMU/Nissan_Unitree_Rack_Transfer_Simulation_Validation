"""Isolated trial of a removable padded ledge beside the hatch's curved web."""

from xml.etree import ElementTree as ET

from sim_kitting.fullstack.compact_cell import cell, slot_name
from sim_kitting.fullstack.compact_trials import GuidedPocketTrial
from sim_kitting.physics.scene import nums


class OutboardWebGuide(GuidedPocketTrial):
    def __init__(self, *args, **kwargs):
        kwargs['nose_pocket'] = True
        super().__init__(*args, **kwargs)

    def _make_scene(self, *args):
        root = ET.fromstring(super()._make_scene(*args))
        cart = root.find(".//body[@name='target_cart']")
        for slot, family in self.pocket_part_types.items():
            if family != 'upper_hatch_finisher':
                continue
            _, center, floor = cell('target', slot)
            prefix = slot_name('target', slot) + '_dunnage_'
            # A shallow landing surface meets the curved body while the pickup
            # flange is still in the hand. Two tabs mount it to the pocket wall.
            surfaces = (
                ('web_ledge', .439, -.082, .034, .006),
                ('web_mount_front', .408, -.098, .003, .011),
                ('web_mount_rear', .470, -.098, .003, .011),
            )
            for name, depth, offset, half_depth, half_width in surfaces:
                ET.SubElement(
                    cart, 'geom', name=prefix+name, type='box',
                    pos=nums((depth, center+offset, floor+.086)),
                    size=nums((half_depth, half_width, .004)),
                    friction='.42 .007 .001', solref='.016 1',
                    contype='8', conaffinity='23', rgba='.29 .28 .27 1', group='0',
                )
        return ET.tostring(root, encoding='unicode')

    def summary(self):
        result = super().summary()
        result['hatch_web_guide'] = '68 mm padded ledge on two cantilever tabs, alongside the existing fitted rear nose cradle'
        return result
