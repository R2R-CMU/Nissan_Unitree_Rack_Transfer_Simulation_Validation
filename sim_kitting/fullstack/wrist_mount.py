"""Calibrated top-mounted wrist RGB-D camera, 12 g case and 3 g bracket."""
import xml.etree.ElementTree as ET
import numpy as np
from ..physics.scene import GRASP_SITE, nums


def install_wrist_camera(xml, *, forward_mount=False, housing=True, hide_housing=False):
    root = ET.fromstring(xml)
    body = root.find(".//body[@name='right_wrist_yaw_link']")
    cam = body.find("camera[@name='grasp_face_depth']")
    offset = np.array(
        [-0.060, 0.015, 0.095] if forward_mount else [-0.110, -0.040, 0.065]
    )
    location = np.array(GRASP_SITE) + offset
    forward = np.array([-0.020, 0.0, 0.0]) - offset
    forward /= np.linalg.norm(forward)
    side = np.cross(forward, [0.0, 0.0, 1.0])
    side /= np.linalg.norm(side)
    cam.set("pos", nums(location))
    cam.set("xyaxes", nums([*side, *np.cross(side, forward)]))
    if housing:
        # A 12 g prototype camera plus a short 3 g bracket. The pinhole sits
        # in front of the casing, with collision masks inherited from the wrist.
        faces = next(
            g for g in body.findall("geom") if int(g.get("contype", "0")) > 0
        )
        props = {k: faces.get(k) for k in ("contype", "conaffinity")}
        ET.SubElement(
            body,
            "geom",
            name="right_wrist_depth_camera_case",
            type="box",
            pos=nums(location - 0.012 * forward),
            xyaxes=cam.get("xyaxes"),
            size=".016 .010 .009",
            mass=".012",
            group="4" if hide_housing else "1",
            rgba=".18 .2 .21 1",
            **props,
        )
        ET.SubElement(
            body,
            "geom",
            name="right_wrist_depth_camera_bracket",
            type="capsule",
            fromto=nums([0.022, 0.014, 0.024, *(location - 0.012 * forward)]),
            size=".0035",
            mass=".003",
            group="4" if hide_housing else "1",
            rgba=".35 .37 .38 1",
            **props,
        )
    return ET.tostring(root, encoding="unicode")

