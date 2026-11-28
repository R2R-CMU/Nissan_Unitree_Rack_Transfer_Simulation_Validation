"""Recover a printed serial's pose by fitting its visible surface to registered depth."""

from functools import lru_cache
import re

import cv2
import numpy as np

from .onboard_labels import PrintedPartReader, _face_corners, _faces


@lru_cache(maxsize=1)
def _samples():
    grid = np.linspace(0.13, 0.87, 9, dtype=np.float32)
    col, row = np.meshgrid(grid, grid)
    return np.column_stack((col.ravel(), row.ravel()))


def _surface_pose(corners, reference, intrinsics, depth):
    grid = _samples()
    square = np.float32([[0, 0], [1, 0], [1, 1], [0, 1]])
    h = cv2.getPerspectiveTransform(square, corners.astype(np.float32))
    pixels = cv2.perspectiveTransform(grid[None, :, :], h)[0]
    ij = np.rint(pixels).astype(int)
    height, width = depth.shape
    if np.any(ij[:, 0] < 0) or np.any(ij[:, 0] >= width) or np.any(ij[:, 1] < 0) or np.any(ij[:, 1] >= height):
        return None
    z = depth[ij[:, 1], ij[:, 0]].astype(np.float64)
    valid = np.isfinite(z)
    if valid.sum() < 50:
        return None
    # Integer coordinates are essential: the registered range comes from that physical ray.
    rays = (ij - intrinsics[:2, 2]) / [intrinsics[0, 0], intrinsics[1, 1]]
    points = np.column_stack((rays[valid], np.ones(valid.sum()))) * z[valid, None]
    points_in = points.copy()
    for _ in range(3):
        origin = points_in.mean(0)
        _, singular, vt = np.linalg.svd(points_in - origin, full_matrices=False)
        normal = vt[-1]
        residuals = abs((points - origin) @ normal)
        keep = residuals <= max(0.0015, 2.5 * np.median(residuals))
        if keep.sum() < 48:
            return None
        points_in = points[keep]
    if np.quantile(residuals, .70) > .0018 or singular[-2] < .010:
        return None
    corner_rays = np.column_stack(((corners - intrinsics[:2, 2]) / [intrinsics[0, 0], intrinsics[1, 1]], np.ones(4)))
    den = corner_rays @ normal
    if np.min(abs(den)) < .25:
        return None
    cloud = corner_rays * (origin @ normal / den)[:, None]
    centered = reference - reference.mean(0)
    u, _, vt = np.linalg.svd(centered.T @ (cloud - cloud.mean(0)))
    rot = vt.T @ u.T
    if np.linalg.det(rot) < 0:
        vt[-1] *= -1
        rot = vt.T @ u.T
    trans = cloud.mean(0) - rot @ reference.mean(0)
    delta = reference @ rot.T + trans - cloud
    edge = np.linalg.norm(reference[0] - reference[1])
    if np.linalg.norm(delta, axis=1).max() > max(.0019, .11 * edge):
        return None
    return rot, trans


class DepthSerialReader(PrintedPartReader):
    def locate(self, frame, eye, cam_rot, family, unit, around, prior):
        standard = super().locate(frame, eye, cam_rot, family, unit, around, prior)
        if (standard is not None or frame.depth is None or self.previous_frame is not frame
                or not isinstance(unit, str) or not re.fullmatch(r"part_(0[1-9]|1[0-5])", unit)):
            return standard
        first = 400 + 5 * (int(unit[-2:]) - 1)
        decoded = {i: p for i, p in self.corners.items() if first <= i < first + 5}
        k = frame.intrinsics()
        wcv = cam_rot @ np.diag([1, -1, -1])
        best = None
        for tag, pix in decoded.items():
            face = _faces(family)[tag - first]
            reference = _face_corners(face)
            fit = _surface_pose(pix, reference, k, frame.depth)
            if fit is None:
                continue
            rot, t = fit
            world = eye + wcv @ t
            if np.linalg.norm(world - around) > .10:
                continue
            # All decoded labels must agree with one rigid pose.
            reproj = []
            for ident, observed in decoded.items():
                pts = _face_corners(_faces(family)[ident-first]) @ rot.T + t
                if min(pts[:,2]) <= .05:
                    break
                proj = k[:2,2] + pts[:,:2]/pts[:,2,None]*[k[0,0], k[1,1]]
                reproj.extend(np.linalg.norm(proj-observed,axis=1))
            if len(reproj) != len(decoded)*4 or max(reproj)>2.2:
                continue
            obs = (float(np.mean(reproj)), world, wcv @ rot)
            if best is None or obs[0] < best[0]:
                best = obs
        if best is not None:
            self.accepted_tag_ids = tuple(sorted(decoded))
            return best[1:]
        return None
