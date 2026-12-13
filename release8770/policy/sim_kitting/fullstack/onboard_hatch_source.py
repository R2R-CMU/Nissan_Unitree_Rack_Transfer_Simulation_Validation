"""Center the G1's right-hand pinch on the observed upper hatch pickup boss."""
import numpy as np

from .compact_job import FLANGE_WRIST
from .onboard_labels import PrintedPartReader, retained_serial_faces, _face_corners
from .onboard_top_empty import depth_survey, optical_fit
from .onboard_vision import OPTICAL_FROM_GL

class CenteredHatchPinch:
    def __init__(self, policy):
        self.p = policy
        self.update_original = policy.update
        self.ik_original = policy._ik
        self.center_original = policy._center_hatch_grasp
        self.reader = PrintedPartReader()
        self.order = None
        self.notes = []
        self.fresh = None

    def enabled(self):
        return self.p.part_type == 'upper_hatch_finisher' and self.p.source_slot // 5 == 0

    def update(self, sample, frames):
        self.fresh = frames.get('head')
        p = self.p
        key = (p.order_index, p.retries)
        if key != self.order:
            self.order = key
            self.rack = None
            self.stock = None
            self.rack_t = -np.inf
            self.axis = None
        return self.update_original(sample, frames)

    def measure(self, frame):
        p = self.p
        if frame.depth is None:
            return
        eye = p.data.cam('g1_head_rgb')
        calibration_R = eye.xmat.reshape(3,3)
        pose = depth_survey(frame, p.tags, p.vision.tags)
        if pose is None:
            return
        center, rotation = pose
        measured_R = rotation @ calibration_R.T
        self.rack = (center - measured_R @ eye.xpos, measured_R)
        self.rack_t = p.clock
        if p.phase not in ('walk_to_source','reach_pre','enter','reach'):
            return
        serial = p.orders[p.order_index]['serial']
        first = 400 + 5 * (int(serial[-2:])-1)
        references = {first+i:_face_corners(face) for i,face in retained_serial_faces(p.part_type)}
        quads, ids, _ = self.reader.detector.detectMarkers(frame.rgb)
        if ids is None:
            return
        seen = {int(k):q.reshape(4,2) for k,q in zip(ids.flat, quads)}
        fit = optical_fit(seen, references, frame.depth, frame.intrinsics(), distance=(.28,3.))
        if fit is None:
            return
        optical_R, xyz = fit
        rack_from_optical = rotation @ OPTICAL_FROM_GL
        part = center + rack_from_optical @ xyz
        part_R = rack_from_optical @ optical_R
        if part_R[2,2] < np.cos(np.deg2rad(24)):
            return
        if self.stock is not None and np.linalg.norm(part - self.stock[0]) > .035:
            return
        # Only the requested serial can enter this path. All poses come from the
        # head's current depth and the printed references in this exposure.
        self.stock = (part, part_R)
        self.notes.append((round(p.clock,3), 'source_face'))

    def center(self):
        if not self.enabled() or self.stock is None:
            return self.center_original()

    def ik(self, xyz, attitude, seed=None):
        p = self.p
        phases = ('walk_to_source','reach_pre','enter','reach','close','lift','extract')
        if not self.enabled() or p.phase not in phases:
            return self.ik_original(xyz, attitude, seed)
        if self.fresh is not None:
            frame, self.fresh = self.fresh, None
            self.measure(frame)
        if self.rack is None or self.stock is None or self.rack_t < p.clock - .9 or p.phase == 'walk_to_source':
            return self.ik_original(xyz, attitude, seed)
        rack_t, rack_R = self.rack
        center, part_R = self.stock
        # The physical pickup boss is 59.4 mm wide. Locate the TCP between its
        # two opposing faces, leaving equal lateral margin for the finger pads.
        nominal = center + part_R @ np.array([.008, 0., .013])
        requested = nominal + np.asarray(xyz) - p._in_native(p.pick)
        target = rack_R.T @ (requested - rack_t)
        if p.phase == 'lift' and self.axis is None:
            self.axis = rack_R @ p.data.site_xmat[p.tool_id].reshape(3,3)
        orient = self.axis if self.axis is not None else part_R @ FLANGE_WRIST
        return self.ik_original(target, rack_R.T @ orient, seed)

def enable_source_pinch(policy):
    guard = CenteredHatchPinch(policy)
    policy.update, policy._ik, policy._center_hatch_grasp = guard.update, guard.ik, guard.center
    return guard
