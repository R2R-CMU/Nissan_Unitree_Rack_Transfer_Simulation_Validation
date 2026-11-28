"""Track a decoded physical serial while its printing and depth remain visible."""
import re

import cv2
import numpy as np

from .navigation import TAG_FAMILY
from .onboard_labels import _faces, _face_corners
from .onboard_rgbd_serial import DepthSerialReader, _surface_pose

SQUARE = np.float32([[0, 0], [1, 0], [1, 1], [0, 1]])
axis = np.linspace(.0625, .9375, 8, dtype='float32')
CELL_CENTERS = np.column_stack([a.ravel() for a in np.meshgrid(axis, axis)])


def project(points, homography):
    return cv2.perspectiveTransform(np.asarray(points, 'float32').reshape(-1, 1, 2),
                                    homography).reshape(-1, 2)


def seed_print(gray, quad):
    mask = np.zeros_like(gray)
    cv2.fillConvexPoly(mask, np.int32(quad), 255)
    points = cv2.goodFeaturesToTrack(gray, 50, .025, 2.2, mask=mask, blockSize=3)
    if points is None or len(points) < 7:
        return None
    pixels = points.reshape(-1, 2)
    return project(pixels, cv2.getPerspectiveTransform(quad.astype('float32'), SQUARE)), pixels


def track_print(previous, current, points):
    reference, src = points
    options = dict(winSize=(15, 15), maxLevel=3, criteria=(
        cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_COUNT, 22, .025))
    dst, forward, _ = cv2.calcOpticalFlowPyrLK(previous, current, src[:, None], None, **options)
    if dst is None:
        return None
    back, reverse, _ = cv2.calcOpticalFlowPyrLK(current, previous, dst, None, **options)
    if back is None:
        return None
    keep = forward.ravel().astype(bool) & reverse.ravel().astype(bool)
    keep &= np.linalg.norm(back.reshape(-1, 2) - src, axis=1) < 1.2
    reference, pixels = reference[keep], dst.reshape(-1, 2)[keep]
    if len(pixels) < 7:
        return None
    homography, inliers = cv2.findHomography(reference, pixels, cv2.RANSAC, 1.35)
    if homography is None or inliers is None or inliers.sum() < 7:
        return None
    good = inliers.ravel().astype(bool)
    if cv2.contourArea(cv2.convexHull(reference[good])) < .10:
        return None
    quad = project(SQUARE, homography)
    if not cv2.isContourConvex(quad) or np.min(np.linalg.norm(np.roll(quad, 1, axis=0)-quad, axis=1)) < 8:
        return None
    return (reference[good], pixels[good]), quad, homography


def print_visible(gray, homography, marker):
    uv = np.rint(project(CELL_CENTERS, homography)).astype(int)
    h, w = gray.shape
    if np.any((uv[:, 0] < 0) | (uv[:, 0] >= w) | (uv[:, 1] < 0) | (uv[:, 1] >= h)):
        return False
    values = gray[uv[:, 1], uv[:, 0]].astype(float)
    pattern = cv2.aruco.generateImageMarker(TAG_FAMILY, marker, 80)[5::10, 5::10].ravel() > 127
    dark, light = np.median(values[~pattern]), np.median(values[pattern])
    if light - dark < 36:
        return False
    observed = values > .5 * (dark+light)
    return np.count_nonzero(observed != pattern) <= 7 and np.count_nonzero(observed & pattern) >= 8


class TrackedSerial(DepthSerialReader):
    def __init__(self):
        super().__init__()
        self.tracks = {}
        self.gray = None
        self.time = -1.
        self.serial = None
        self.tracked = False
        self.visible = {}

    def locate(self, frame, eye, camera_rotation, family, unit, around, prior):
        direct = super().locate(frame, eye, camera_rotation, family, unit, around, prior)
        self.tracked = False
        if (not unit or not re.fullmatch(r'part_(0[1-9]|1[0-5])', unit)
                or frame.depth is None or frame.timestamp is None):
            return direct
        first = 400 + 5*(int(unit[-2:])-1)
        matches = {idx: q for idx, q in self.corners.items() if first <= idx < first+5}
        if self.time != frame.timestamp or self.serial != unit:
            gray = cv2.cvtColor(frame.rgb, cv2.COLOR_RGB2GRAY)
            tracks = {}
            self.visible = {}
            if self.gray is not None and self.serial == unit and 0 < frame.timestamp-self.time < .42:
                for idx, existing in self.tracks.items():
                    if idx in matches:
                        continue
                    result = track_print(self.gray, gray, existing)
                    if result and print_visible(gray, result[2], idx):
                        tracks[idx], self.visible[idx] = result[:2]
            for idx, q in matches.items():
                features = seed_print(gray, q)
                if features is not None:
                    tracks[idx] = features
            self.tracks, self.gray, self.serial, self.time = tracks, gray, unit, frame.timestamp
        if direct is not None:
            return direct
        cv_world = camera_rotation @ np.diag([1., -1., -1.])
        for idx, q in self.visible.items():
            fit = _surface_pose(q, _face_corners(_faces(family)[idx-first]), frame.intrinsics(), frame.depth)
            if fit is None:
                continue
            orientation, translation = fit
            xyz = eye + cv_world @ translation
            rotation = cv_world @ orientation
            if np.linalg.norm(xyz-around) <= .075 and np.trace(prior.T@rotation) >= .2:
                self.tracked = True
                self.accepted_tag_ids = (idx,)
                return xyz, rotation
        return None
