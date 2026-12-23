"""Design inputs and physical sensor schema for the simulation controller.
The worker receives a stripped design tree. This is a data boundary, not an OS sandbox.
"""
from pathlib import Path
import math
import shutil
import xml.etree.ElementTree as ET

import numpy as np

from .job import read, save


def fields(record, keys):
    return {name: record[name] for name in keys.split()}


def public_job(order, library):
    """Drop offline placements, simulator contacts and trial metadata before IPC."""
    job = fields(order, 'source destination part')
    if job['part'] != library['part_id']:
        raise ValueError('Order and CAD library disagree')
    lib = fields(library, 'count part_id')
    keys = ('id T_part_hand open close approach_m quality validated '
            'closure_allowance_rad sampled_rack_lower_mm sort_score bench_full cluster')
    lib['candidates'] = [{k: c[k] for k in keys.split() if k in c}
                         for c in library['candidates']]
    return job, lib


def design_tree(root, target, all_racks=False):
    """Export static robot/rack geometry, nominal poses and CAD. Never export reset poses.
    all_racks=True (transfer only) also exports the destination rack, whose nominal slot poses the carry needs."""
    root, target = Path(root).resolve(), Path(target)
    target.mkdir(parents=True, exist_ok=True)
    if any(target.iterdir()):
        raise ValueError('Empty design directory required')
    scene = read(root/'scene.json')
    racks = [{'slots': [fields(s, 'id pos size row floor_m mode part')
                        for s in rack['slots']]} for rack in scene['racks'][:(None if all_racks else 1)]]
    parts = [dict(fields(p, 'id visual size_m com_m mass_kg inertia_kg_m2'), collision=list(p.get('collision', [])))   # CAD inertia (S0-16)
             for p in scene['parts']]      # CAD design info only: no placements, poses or randomisation
    save(target/'scene.json', dict(racks=racks, parts=parts))
    slots = [fields(s, 'id qpos_at_target arm_rad') for s in read(root/'reach.json')['slots']]
    save(target/'reach.json', dict(slots=slots))
    xml = ET.parse(root/'approach.xml')
    if any(e.get('name','').startswith('part') for e in xml.iter('body')) or xml.findall('.//include'):
        raise ValueError('Expected empty-cell kinematics')
    for name, folder in ([(p['visual'], 'parts') for p in parts] +
                         [(c, 'parts') for p in parts for c in p['collision']] +
                         [(e.get('file'), 'robot') for e in xml.iter() if e.get('file')]):
        path = Path(name)
        if (path.is_absolute() or '..' in path.parts or
                not (root/path).resolve().is_relative_to(root/folder) or
                path.suffix.lower() not in {'.stl','.obj'}):
            raise ValueError('Unexpected design reference')
        (target/path).parent.mkdir(parents=True, exist_ok=True)
        shutil.copyfile(root/path, target/path)
    shutil.copyfile(root/'approach.xml', target/'approach.xml')
    return target


# Image streams the policy may receive (Amendment 4 adds the last one).
#   head rgb+depth : one observation at the registration tick and the exit frame.
#   hold depth     : depth-only frames from the configured in-hand camera every 100 ticks
#                    while the policy is in 'hold for visual check'. Information only; the
#                    command never depends on them. Recorded as hold/*.npz and replayed.
IMAGE_STREAMS = ('head rgb+depth', 'hold depth (head or wrist_cam, depth only)', 'dock wrist depth (inhand_dock, one frame)')


def validate(sample, previous=None):
    from .policy import Sample
    if type(sample) is not Sample:
        raise ValueError('Unexpected control message')
    if type(sample.t) is not float or not math.isfinite(sample.t) or sample.t < 0:
        raise ValueError('Invalid sensor timestamp')
    if previous is not None and not (0 < sample.t - previous <= .0100001):
        raise ValueError('Invalid sensor clock')
    for name, size in [('joints',43), ('rates',43), ('gyro',3), ('accel',3)]:
        a = getattr(sample, name)
        if (type(a) is not np.ndarray or a.shape != (size,) or a.dtype != np.float64
                or not np.isfinite(a).all()):
            raise ValueError('Invalid ' + name)
    if sample.tactile is not None:
        a = sample.tactile
        if (type(a) is not np.ndarray or a.shape != (2,) or a.dtype != np.float64
                or not np.isfinite(a).all() or (a < 0).any() or (a > 500).any()):
            raise ValueError('Invalid tactile pads')
    # Dock wrist channel (inhand_dock, opt-in): None on every other run; one 540x960 float32 frame at most 0.150 s old.
    if sample.wrist_depth is None:
        if sample.wrist_frame_s is not None:
            raise ValueError('Wrist frame time without an image')
    else:
        a = sample.wrist_depth
        if (type(a) is not np.ndarray or a.shape != (540,960) or a.dtype != np.float32
                or not np.isfinite(a).all() or (a < 0).any()):
            raise ValueError('Invalid wrist depth')
        if (type(sample.wrist_frame_s) is not float or not math.isfinite(sample.wrist_frame_s)
                or sample.wrist_frame_s < 0 or not 0 <= sample.t - sample.wrist_frame_s <= .150):
            raise ValueError('Missing, stale or future wrist frame')
    if sample.rgb is None and sample.depth is None:
        if sample.frame_s is not None:
            raise ValueError('Frame time without an image')
        return
    if (type(sample.frame_s) is not float or not math.isfinite(sample.frame_s)
            or sample.frame_s < 0 or not 0 <= sample.t - sample.frame_s <= .150):
        raise ValueError('Missing, stale or future camera frame')
    for a, shape, dtype in [(sample.rgb, (540,960,3), np.uint8),
                            (sample.depth, (540,960), np.float32)]:
        if a is not None and (type(a) is not np.ndarray or a.shape != shape or a.dtype != dtype):
            raise ValueError('Invalid camera channel')
    if sample.depth is not None and (not np.isfinite(sample.depth).all() or (sample.depth < 0).any()):
        raise ValueError('Invalid depth')
