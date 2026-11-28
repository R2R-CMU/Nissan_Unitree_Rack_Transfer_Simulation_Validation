"""Flush serial labels for a workcell with plain, unmodified collision geometry."""

import re
import xml.etree.ElementTree as ET

import numpy as np

from .onboard_vision import OnboardVision, prepare_onboard_scene

COLOUR_MARK = re.compile(
    r"part_\d+_(?:datum_post\d+|inspection_\d+|boss_dot\d+|mark-?\d+)"
)


def prepare_flush_scene(xml, stock):
    """Remove the nonphysical optical props while preserving the part and its contacts."""
    if stock is None:
        raise ValueError(
            "Flush serial sensing requires a labelled work-order manifest."
        )
    root = ET.fromstring(xml)
    for body in root.findall(".//body"):
        for geom in body.findall("geom"):
            if COLOUR_MARK.fullmatch(geom.get("name", "")):
                if any(
                    float(geom.get(v, "0")) != 0
                    for v in ("contype", "conaffinity", "mass")
                ):
                    raise ValueError(
                        "A workpiece marker contributes to physical contact or mass."
                    )
                body.remove(geom)
    return prepare_onboard_scene(ET.tostring(root, encoding="unicode"), stock)


class FlushSerialVision(OnboardVision):
    """Accept only the work-order serial on a face whose corners were decoded from pixels."""

    def __init__(self, metric_depth=False):
        super().__init__()
        if metric_depth:
            from .onboard_rgbd_serial import DepthSerialReader
            self.serial_reader = DepthSerialReader()
        else:
            from .onboard_labels import PrintedPartReader
            self.serial_reader = PrintedPartReader()
        self.requested_unit = None

    def locate_part(
        self,
        frame,
        camera_xyz,
        camera_rotation,
        family,
        around,
        prior_rotation,
        unit=None,
    ):
        self.last_part_method = None
        self.requested_unit = unit
        self.last_marker_pixels = 0
        if unit is None:
            return None
        found = self.serial_reader.locate(
            frame, camera_xyz, camera_rotation, family, unit, around, prior_rotation
        )
        if found is not None:
            self.last_part_method = "flush serial"
        return found

    def reacquire_in_hand(
        self, frame, camera_xyz, camera_rotation, family, hand_center, prior_rotation
    ):
        found = self.locate_part(
            frame,
            camera_xyz,
            camera_rotation,
            family,
            hand_center,
            prior_rotation,
            self.requested_unit,
        )
        if found is None or np.linalg.norm(found[0] - hand_center) > 0.08:
            return None
        return found
