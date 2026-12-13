"""Locate the marked pickup flange in rendered, robot-mounted RGB and depth images."""

from itertools import combinations, product

import cv2
import mujoco
import numpy as np

from ..physics.industrial_cell import metrology_points
from .head_camera import sensor_scene_options
from .physics_flange import dots

# Hue in OpenCV's [0,179] representation. The four printed marks are magenta,
# turquoise, amber and violet. Depth rejects other objects with similar colours.
HUES = (153, 85, 22, 131, 1, 32, 114)


def rotation_error(a, b):
    return float(np.arccos(np.clip((np.trace(a.T @ b) - 1) * 0.5, -1.0, 1.0)))


class MountedRGBD:
    def __init__(self, model, width=640, height=360):
        self.model = model
        self.width, self.height = width, height
        self.renderer = mujoco.Renderer(model, height, width)
        self.options = sensor_scene_options()

    def close(self):
        self.renderer.close()

    def _points(self, xx, yy, depth):
        rays = np.column_stack(
            (
                (xx - self.cx) / self.focal,
                (self.cy - yy) / self.focal,
                -np.ones(len(xx)),
            )
        )
        return self.eye + np.einsum("ij,kj->ki", self.rotation, rays * depth[:, None])

    def _project(self, point):
        x, y, z = self.rotation.T @ (point - self.eye)
        depth = -z
        if depth <= 0.045:
            return None
        return np.array(
            [self.cx + self.focal * x / depth, self.cy - self.focal * y / depth]
        ), depth

    def _plane(self, centers, depth):
        cloud = []
        for center in centers:
            pixel, distance = self._project(center)
            radius = 0.016 * self.focal / distance
            x0, y0 = np.maximum(0, np.floor(pixel - radius).astype(int))
            x1, y1 = np.minimum(
                [self.width, self.height], np.ceil(pixel + radius).astype(int)
            )
            ix, iy = np.meshgrid(np.arange(x0, x1, 2), np.arange(y0, y1, 2))
            ix, iy = ix.ravel(), iy.ravel()
            points = self._points(ix, iy, depth[iy, ix])
            dist = np.linalg.norm(points - center, axis=1)
            cloud.extend(points[(dist > 0.005) & (dist < 0.012)])
        if len(cloud) < 16:
            return None
        cloud = np.asarray(cloud)
        centered = cloud - cloud.mean(0)
        _, _, vt = np.linalg.svd(centered, full_matrices=False)
        residual = np.abs(np.einsum("ij,j->i", centered, vt[-1]))
        if np.median(residual) > 0.001:
            return None
        cloud = cloud[residual < 0.0013]
        if len(cloud) < 12:
            return None
        _, values, vt = np.linalg.svd(cloud - cloud.mean(0), full_matrices=False)
        if values[-1] / max(values[-2], 0.0001) > 0.17:
            return None
        normal = vt[-1].copy()
        if normal @ (self.eye - centers[0]) < 0:
            normal *= -1
        return normal

    def read(self, data, camera_name, around, family, prior_rotation):
        camera = self.model.camera(camera_name)
        self.eye = data.cam_xpos[camera.id]
        self.rotation = data.cam_xmat[camera.id].reshape(3, 3)
        self.cx, self.cy = (self.width - 1) * 0.5, (self.height - 1) * 0.5
        self.focal = 0.5 * self.height / np.tan(np.deg2rad(camera.fovy[0] * 0.5))
        projection = self._project(around)
        if projection is None:
            return None
        center, distance = projection
        radius = 0.185 * self.focal / max(0.06, distance - 0.08)
        x0, y0 = np.maximum(0, np.floor(center - radius).astype(int))
        x1, y1 = np.minimum(
            [self.width, self.height], np.ceil(center + radius).astype(int)
        )
        if x1 < x0 + 4 or y1 < y0 + 4:
            return None
        self.renderer.update_scene(data, camera=camera_name, scene_option=self.options)
        rgb = self.renderer.render()
        self.renderer.enable_depth_rendering()
        try:
            depth = self.renderer.render()
        finally:
            self.renderer.disable_depth_rendering()
        hsv = cv2.cvtColor(rgb[y0:y1, x0:x1], cv2.COLOR_RGB2HSV)
        refs = np.vstack((dots(family), [p for _, p in metrology_points(family)]))
        bins = []
        pixel_counts = {}
        for mark, hue in enumerate(HUES):
            delta = np.abs(hsv[:, :, 0].astype(int) - hue)
            mask = (
                (np.minimum(delta, 180 - delta) <= 10)
                & (hsv[:, :, 1] > 55)
                & (hsv[:, :, 2] > 30)
            )
            _, labels, stats, _ = cv2.connectedComponentsWithStats(mask.astype("uint8"))
            candidates = []
            max_diameter = (0.0175 if mark < 4 else 0.028) * self.focal / max(
                0.08, distance - 0.08
            ) + 3
            for label, (x, y, width, height, area) in enumerate(stats[1:], start=1):
                if area < 3 or max(width, height) > max_diameter:
                    continue
                yy, xx = np.where(labels[y : y + height, x : x + width] == label)
                yy += y + y0
                xx += x + x0
                hits = self._points(xx, yy, depth[yy, xx])
                med = np.median(hits, axis=0)
                hits = hits[np.linalg.norm(hits - med, axis=1) < 0.006]
                if len(hits) < 3:
                    continue
                point = hits.mean(axis=0)
                sight = point - self.eye
                point += (
                    (0.0022 if mark < 4 else 0.0045) * sight / np.linalg.norm(sight)
                )
                dist = np.linalg.norm(point - around)
                if dist < (0.115 if mark < 4 else 0.185):
                    candidates.append((dist, point))
                    pixel_counts[id(point)] = len(hits)
            bins.append(
                [v for _, v in sorted(candidates, key=lambda item: item[0])[:4]]
            )

        best = None
        for count in (4, 3, 2):
            for subset in combinations(range(4 if count == 2 else 7), count):
                reference = refs[list(subset)]
                ref_dist = np.linalg.norm(reference[:, None] - reference, axis=2)
                for candidate in product(*(bins[i] for i in subset)):
                    measured = np.asarray(candidate)
                    dist = np.linalg.norm(measured[:, None] - measured, axis=2)
                    if np.max(abs(dist - ref_dist)) > (0.0028 if count == 2 else 0.005):
                        continue
                    if count > 2:
                        a, _, v = np.linalg.svd(
                            (reference - reference.mean(0)).T
                            @ (measured - measured.mean(0))
                        )
                        rot = v.T @ np.diag([1.0, 1.0, np.linalg.det(v.T @ a.T)]) @ a.T
                    else:
                        normal = self._plane(measured, depth)
                        if normal is None:
                            continue
                        ref_n = np.array([-1.0, 0.0, 0.0])
                        ref_u = reference[1] - reference[0]
                        ref_u /= np.linalg.norm(ref_u)
                        base = np.column_stack((ref_u, np.cross(ref_n, ref_u), ref_n))
                        u = measured[1] - measured[0]
                        u -= normal * (normal @ u)
                        if np.linalg.norm(u) < 0.01:
                            continue
                        u /= np.linalg.norm(u)
                        rot = np.column_stack((u, np.cross(normal, u), normal)) @ base.T
                    angle = rotation_error(prior_rotation, rot)
                    if angle > np.deg2rad(40.0):
                        continue
                    origin = measured.mean(0) - rot @ reference.mean(0)
                    fit = np.linalg.norm(
                        measured - origin - (rot @ reference.T).T, axis=1
                    ).max()
                    if fit > 0.0035:
                        continue
                    score = fit + 0.0015 * angle
                    if best is None or score < best[0]:
                        best = (
                            score,
                            origin,
                            rot,
                            sum(pixel_counts[id(p)] for p in candidate),
                        )
            if best is not None:
                self.last_marker_pixels = best[3]
                return best[1], best[2]
        return None
