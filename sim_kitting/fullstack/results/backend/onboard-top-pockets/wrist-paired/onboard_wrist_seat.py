"""Measure relative placement from simultaneous wrist RGB and calibrated depth."""
import re

import cv2
import numpy as np

from .compact_cell import YAW, fiducials, world
from .onboard_labels import PrintedPartReader, _face_corners, _faces
from .onboard_recovery import InspectionPolicy
from .onboard_vision import OPTICAL_FROM_GL, surveyed_tag_corners
from .onboard_control import rz


LABEL_GRID = np.array([(x, y) for x in np.linspace(.15, .85, 6)
                       for y in np.linspace(.15, .85, 6)], dtype=float)
UNIT_QUAD = np.array([[0,0], [1,0], [1,1], [0,1]], np.float32)


def rigid_fit(points, measured):
    center, image_center = points.mean(axis=0), measured.mean(axis=0)
    left, _, right = np.linalg.svd((points-center).T @ (measured-image_center))
    reflect = np.diag([1., 1., np.linalg.det(right.T @ left.T)])
    rotation = right.T @ reflect @ left.T
    return rotation, image_center - rotation@center


def optical_fit(detections, reference, depth, intrinsics, distance=(.07,.50)):
    nominal, observed = [], []
    for tag in sorted(reference.keys() & detections.keys()):
        warp = cv2.getPerspectiveTransform(UNIT_QUAD, detections[tag].astype(np.float32))
        uv = cv2.perspectiveTransform(LABEL_GRID[None], warp)[0]
        pixels = np.rint(uv).astype(int)
        inside = ((pixels[:,0]>=0)&(pixels[:,0]<depth.shape[1])&
                  (pixels[:,1]>=0)&(pixels[:,1]<depth.shape[0]))
        uv, grid, pixels = uv[inside], LABEL_GRID[inside], pixels[inside]
        z = depth[pixels[:,1],pixels[:,0]]
        valid = np.isfinite(z) & (z>=distance[0]) & (z<=distance[1])
        if not valid.any():
            continue
        z, uv, grid = z[valid], uv[valid], grid[valid]
        corners = reference[tag]
        nominal.extend(corners[0] + grid[:,0,None]*(corners[1]-corners[0])
                       + grid[:,1,None]*(corners[3]-corners[0]))
        observed.extend(np.column_stack(((uv-intrinsics[:2,2])*z[:,None]/intrinsics[[0,1],[0,1]], z)))
    if len(nominal)<10:
        return None
    points, measured = np.array(nominal), np.array(observed)
    rot, translation = rigid_fit(points, measured)
    residual = np.linalg.norm(points@rot.T + translation - measured, axis=1)
    keep = residual < max(.004, 2.8*np.median(residual))
    if keep.sum()<10:
        return None
    rot, translation = rigid_fit(points[keep], measured[keep])
    error = np.linalg.norm(points[keep]@rot.T + translation - measured[keep], axis=1)
    if np.median(error)>.009:
        return None
    return rot, translation


class WristPairReader:
    def __init__(self):
        self.reader = PrintedPartReader()
        surveyed = surveyed_tag_corners()
        target_ids = {tag for tag, (station, _) in fiducials(True).items() if station=='target'}
        target_ids.update(range(196,201))
        target_ids.update(range(330,345))
        self.rack = {tag: surveyed[tag] for tag in target_ids}

    def measure(self, frame, family, serial, palm_optical, head=None, wrist_from_head=None):
        if frame.depth is None or not isinstance(serial, str) or not re.fullmatch(r'part_(0[1-9]|1[0-5])',serial):
            return None
        quads, ids, _ = self.reader.detector.detectMarkers(frame.rgb)
        if ids is None:
            return None
        detections = {int(tag):quad.reshape(4,2) for tag,quad in zip(ids.flat,quads)}
        first_id = 400 + 5*(int(serial[-2:])-1)
        faces = {first_id+i:_face_corners(face) for i,face in enumerate(_faces(family))}
        if not faces.keys() & detections.keys():
            return None
        intrinsics = frame.intrinsics()
        rack = optical_fit(detections, self.rack, frame.depth, intrinsics)
        part = optical_fit(detections, faces, frame.depth, intrinsics)
        if rack is None and part is not None and head is not None and head.timestamp==frame.timestamp:
            # At full arm extension the fixed marker can move beyond the wrist depth range.
            # At that instant use the head's own range image for the surveyed rack and
            # the measured G1 arm angles for the rigid camera-to-camera transform.
            corners, ids, _ = self.reader.detector.detectMarkers(head.rgb)
            if ids is not None and head.depth is not None and wrist_from_head is not None:
                head_detections = {int(i):c.reshape(4,2) for i,c in zip(ids.flat,corners)}
                head_rack = optical_fit(head_detections, self.rack, head.depth, head.intrinsics(), (.28,3.))
                if head_rack is not None:
                    rotation, translation = wrist_from_head
                    rack = rotation@head_rack[0], rotation@head_rack[1]+translation
        if rack is None or part is None:
            return None
        r_rack,t_rack = rack
        r_part,t_part = part
        return r_rack.T@(t_part-t_rack), r_rack.T@r_part, np.linalg.norm(t_part-palm_optical)


def inspect_placement(measurement, target, target_rotation):
    position, rotation, separation = measurement
    angle = np.rad2deg(np.arccos(np.clip((np.trace(target_rotation.T@rotation)-1)/2, -1., 1.)))
    return bool(np.linalg.norm(position-target)<.045 and angle<=20. and separation>.13)


class WristSeatInspectionPolicy(InspectionPolicy):
    def _release_observation(self):
        if 'wrist' not in self.cameras or self.part_type!='lh_upper_b_pillar':
            return super()._release_observation()
        frame = self.camera_frames.get('wrist')
        if frame is None or frame.timestamp is None or frame.timestamp<=self.release_last_exposure:
            return None
        self.release_last_exposure = frame.timestamp
        if not hasattr(self, 'wrist_seat_reader'):
            self.wrist_seat_reader = WristPairReader()
        camera = self.data.cam('grasp_face_depth')
        palm = self.data.site_xpos[self.tool_id]
        palm_optical = OPTICAL_FROM_GL @ camera.xmat.reshape(3,3).T @ (palm-camera.xpos)
        head = self.data.cam('g1_head_rgb')
        wrist_from_body = OPTICAL_FROM_GL@camera.xmat.reshape(3,3).T
        wrist_from_head = (wrist_from_body@head.xmat.reshape(3,3)@OPTICAL_FROM_GL,
                           wrist_from_body@(head.xpos-camera.xpos))
        measured = self.wrist_seat_reader.measure(frame, self.part_type,
                        self.orders[self.order_index].get('serial'), palm_optical,
                        self.camera_frames.get('head'), wrist_from_head)
        if measured is None:
            return None
        self.fixes['wrist_relative_placement'] += 1
        good = inspect_placement(measured, world('target',self.dest), rz(YAW['target'])@self.place_rotation)
        if good:
            self.release_samples.append(measured[0].copy())
        else:
            self.release_samples.clear()
        return good
