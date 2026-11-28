"""Measure trim relative to a surveyed receiver before opening the fingers."""
from collections import deque
from itertools import product

import cv2
import numpy as np

from .compact_cell import YAW, local, world
from .onboard_tracked_serial import SQUARE, TrackedSerial, project
from .onboard_vision import OPTICAL_FROM_GL, OnboardVision
from .physics import rz

INTERIOR = np.float32(list(product([.2, .35, .5, .65, .8], repeat=2)))


def _rigid(source, target):
    a, b = source.mean(0), target.mean(0)
    u, _, vt = np.linalg.svd((source-a).T @ (target-b))
    rotation = vt.T @ u.T
    if np.linalg.det(rotation) < 0:
        vt[-1] *= -1
        rotation = vt.T @ u.T
    return b - rotation @ a, rotation


def depth_survey(frame, surveyed, detector):
    """Estimate camera pose from the actual 3D positions of visible rack-tag pixels."""
    if frame.depth is None:
        return None
    corners, ids, _ = detector.detectMarkers(frame.rgb)
    if ids is None:
        return None
    k = frame.intrinsics()
    pixels_3d, references = [], []
    for idx, quad in zip(ids.ravel(), corners):
        if idx not in surveyed:
            continue
        quad = quad.reshape(4, 2).astype('float32')
        uv = np.rint(project(INTERIOR, cv2.getPerspectiveTransform(SQUARE, quad))).astype(int)
        xy = project(uv, cv2.getPerspectiveTransform(quad, SQUARE))
        ref = surveyed[idx]
        locations = ref[0] + xy[:, 0:1]*(ref[1]-ref[0]) + xy[:, 1:2]*(ref[3]-ref[0])
        z = frame.depth[uv[:, 1], uv[:, 0]]
        valid = np.isfinite(z)
        if valid.sum() < 15:
            continue
        rays = np.column_stack(((uv-k[:2, 2])/k[0, 0], np.ones(len(uv))))
        pixels_3d.append(rays[valid]*z[valid, None])
        references.append(locations[valid])
    if not pixels_3d:
        return None
    src, dst = np.vstack(pixels_3d), np.vstack(references)
    hypotheses = [_rigid(a, b) for a, b in zip(pixels_3d, references)]
    hypotheses.append(_rigid(src, dst))
    scores = []
    for translation, rotation in hypotheses:
        residuals = np.linalg.norm(src @ rotation.T + translation - dst, axis=1)
        good = residuals < .004
        if good.sum() >= 20:
            scores.append((-good.sum(), np.median(residuals[good]), good))
    if not scores:
        return None
    inliers = min(scores,key=lambda s:s[:2])[-1]
    translation, rotation = _rigid(src[inliers],dst[inliers])
    return translation, rotation @ OPTICAL_FROM_GL


class ReleaseInspection:
    """Optional recorded-image or live monitor. Missing fresh measurements yield 'unknown'."""
    def __init__(self, marked_parts=False):
        self.vision = OnboardVision()
        self.reader = TrackedSerial()
        self.marked_parts = marked_parts
        self.history = deque(maxlen=6)
        self.serial = None

    def measure(self, frame, surveyed, family, unit, nominal_position, nominal_rotation):
        if self.serial != unit:
            self.history.clear()
            self.serial = unit
        if self.history and self.history[-1]['time'] == frame.timestamp:
            return self.history[-1]
        survey = depth_survey(frame, surveyed, self.vision.tags)
        result = dict(time=frame.timestamp, method=None)
        if survey is not None:
            position = world('target', nominal_position)
            attitude = rz(YAW['target']) @ nominal_rotation
            pose = self.reader.locate(frame, *survey, family, unit, position, attitude)
            method = 'tracked printed serial' if self.reader.tracked else 'decoded printed serial'
            if pose is None and self.marked_parts:
                pose = self.vision.locate_part(frame, *survey, family, position, attitude, unit=unit)
                method = self.vision.last_part_method
            if pose is not None:
                center, rot = pose
                angle = np.degrees(np.arccos(np.clip((np.trace(attitude.T @ rot)-1)/2,-1,1)))
                result.update(method=method, rack_error_m=(local('target',center)-nominal_position).tolist(),
                              angle_deg=float(angle))
        self.history.append(result)
        return result

    def decision(self, now):
        # Tolerances below are experimental release checks. The independent score and
        # final post-release pose/speed checks always run separately.
        recent = [s for s in self.history if 0 <= now-s['time'] <= .30 and s['method']]
        if len(recent) < 2 or now-recent[-1]['time'] > .15:
            return 'unknown'
        last = recent[-2:]
        if all(abs(s['rack_error_m'][1]) > .020 for s in last):
            return 'off_center'
        x, y, z = last[-1]['rack_error_m']
        identified = any('serial' in s['method'] for s in last)
        if (identified and all(abs(s['rack_error_m'][1]) <= .020 for s in last) and abs(x) <= .050
                and -.010 <= z <= .025 and last[-1]['angle_deg'] <= 20):
            return 'in_position'
        return 'unknown'
