"""Scene variants that add sensors without touching the release.

build(root, out, world_cams, body_cams) makes a directory that links every release entry
except g1_free.xml and approach.xml, and writes those two MJCF files with extra camera
elements. Robot and part meshes are reached through the links, so meshdir='.' still works.

A world camera is fixed to the rack or the world. A body camera is fixed to a named body
(for example right_wrist_yaw_link). Camera axes follow MuJoCo: the camera looks along -z,
x is right and y is up. Pass look-at targets in world frame for world cameras and
body-local offsets with explicit axes for body cameras.
"""
from pathlib import Path
import os
import xml.etree.ElementTree as ET

import numpy as np

MJCF_FILES = ('g1_free.xml', 'approach.xml')


def look_at_axes(pos, target, up=(0., 0., 1.)):
    """MuJoCo xyaxes (x right, y up) for a camera at pos looking at target."""
    pos, target = np.asarray(pos, float), np.asarray(target, float)
    forward = target - pos
    forward /= np.linalg.norm(forward)
    right = np.cross(forward, np.asarray(up, float))
    right /= np.linalg.norm(right)
    cam_up = np.cross(right, forward)
    return ' '.join(f'{v:.6f}' for v in np.r_[right, cam_up])


def _camera_element(name, pos, xyaxes, fovy):
    el = ET.Element('camera', name=name, mode='fixed', fovy=str(fovy),
                    pos=' '.join(f'{v:.6f}' for v in pos), xyaxes=xyaxes)
    return el


def build(root, out, world_cams=(), body_cams=(), fovy=42.):
    """world_cams: (name, pos, target). body_cams: (name, body, pos_local, xyaxes)."""
    root, out = Path(root).resolve(), Path(out)
    out.mkdir(parents=True, exist_ok=True)
    for entry in root.iterdir():
        if entry.name in MJCF_FILES or entry.name.startswith('.'):
            continue
        link = out / entry.name
        if not link.exists():
            os.symlink(entry, link)
    for name in MJCF_FILES:
        text = (root / name).read_text()
        tree = ET.fromstring(text)
        world = tree.find('worldbody')
        for cname, pos, target in world_cams:
            world.append(_camera_element(cname, pos, look_at_axes(pos, target), fovy))
        for cname, body, pos_local, xyaxes in body_cams:
            found = [b for b in world.iter('body') if b.get('name') == body]
            if len(found) != 1:
                raise ValueError(f'body {body} not found exactly once in {name}')
            found[0].append(_camera_element(cname, pos_local, xyaxes, fovy))
        (out / name).write_text(ET.tostring(tree, encoding='unicode'))
    return out
