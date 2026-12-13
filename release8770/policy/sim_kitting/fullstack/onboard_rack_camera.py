"""Fixed RGB-D cameras inside the destination rack, one per pocket, for the release check.

Each camera sits in the rear upper corner of its own pocket: 245 mm behind the seat point (35 mm in front of
the back wall), 85 mm to one side, just under the pocket ceiling, looking forward and down at the seat.
Nothing is added in the aisle, at the mouth or along the insertion path.

How the mount was chosen (scripts in the study's mechanism folder):
- swept.py: over 39 recorded transfers on the 250 mm rack the right arm, hand and held part (as bounding
  spheres) reach at most 150-210 mm behind the seat point at heights above 0.16 m.
- mountscan.py: from this mount the controller's own part locator measures a seated part of every family to
  0.4-0.5 mm and 0.0-0.1 degrees (3.5 mm and 3.8 degrees for a part resting 15 degrees off).
- A first mount at the front of the ceiling (stock-rackcam2-dk) was struck by the wrist on every insertion.

The camera pose is the rack drawing; no robot pose estimate enters the measurement. The housing is a
42 x 42 x 23 mm collision box behind the lens. Not modelled: its cable, lens distortion, noise, latency, and
any mounting error (the installed pose equals the drawing exactly).
"""
import xml.etree.ElementTree as ET

import numpy as np

from ..physics.industrial_cell import MOUTH_X
from ..physics.scene import RACK_X
from .compact_cell import YAW, cell, world
from .physics import rz

WIDTH, HEIGHT = 1280, 720
VERTICAL_FOV_DEG = 58.
DEPTH_RANGE = (.05, .90)
HOUSING = (.021, .021, .0115)
# Target-rack frame offsets from the pocket's shelf point: x into the rack, y lateral, z up.
MOUNT = (np.array([.245, .085, .222]), np.array([.03, 0., .04]))
# The rule compares the part with the hand's encoder position, which lives in the robot's odometry frame.
# Allow for the measured base error between that frame and the rack (14-22 mm).
HAND_FRAME_MARGIN = .025


def name(slot):
    return f'rack_view_d{slot+1:02d}'


def pose(slot, family):
    """Camera position and rotation in the surveyed world frame (+x right, +y up, -z forward)."""
    mount, aim = MOUNT
    pocket = cell('target', slot)
    eye, look = pocket+mount, pocket+aim
    forward = (look-eye)/np.linalg.norm(look-eye)
    right = np.cross(forward, [0., 0., 1.])
    right /= np.linalg.norm(right)
    up = np.cross(right, forward)
    return world('target', eye), rz(YAW['target'])@np.column_stack((right, up, -forward))


def install(xml, pocket_families):
    root = ET.fromstring(xml)
    worldbody = root.find('worldbody')
    names = []
    for slot, family in sorted(pocket_families.items()):
        eye, rotation = pose(slot, family)
        axes = ' '.join(f'{v:.6f}' for v in np.r_[rotation[:, 0], rotation[:, 1]])
        ET.SubElement(worldbody, 'camera', name=name(slot), mode='fixed', pos=' '.join(f'{v:.6f}' for v in eye),
                      xyaxes=axes, fovy=str(VERTICAL_FOV_DEG))
        body = eye+rotation[:, 2]*(HOUSING[2]+.001)
        ET.SubElement(worldbody, 'geom', name=name(slot)+'_housing', type='box',
                      pos=' '.join(f'{v:.6f}' for v in body), xyaxes=axes, size=' '.join(str(v) for v in HOUSING),
                      rgba='.08 .08 .09 1', contype='8', conaffinity='23', group='0')
        names.append(name(slot))
    visual = root.find('visual')
    if visual is None:
        visual = ET.SubElement(root, 'visual')
    glob = visual.find('global')
    if glob is None:
        glob = ET.SubElement(visual, 'global')
    glob.set('offwidth', str(max(WIDTH, int(glob.get('offwidth', '0')))))
    glob.set('offheight', str(max(HEIGHT, int(glob.get('offheight', '0')))))
    return ET.tostring(root, encoding='unicode'), names
