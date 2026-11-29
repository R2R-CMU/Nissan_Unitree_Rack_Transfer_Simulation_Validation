"""Right-wrist depth fallback for an occluded top-row hatch. Uses only robot-calibration FK and camera inputs."""
import numpy as np
from .compact_job import FLANGE_WRIST
from .onboard_labels import PrintedPartReader, retained_serial_faces, _face_corners
from .onboard_top_empty import depth_survey, optical_fit
from .onboard_vision import OPTICAL_FROM_GL


def make_wrist_pinch(base_type):
    class WristHatchPinch(base_type):
        def __init__(self, policy):
            super().__init__(policy)
            self.wrist_reader = PrintedPartReader()
            self.last_wrist = -np.inf
            self.last_head_face = -np.inf
            self.reference = None
            self.slip = None
            self.wrist_load_t = -np.inf

        def update(self, sample, frames):
            if self.order != (self.p.order_index, self.p.retries):
                self.reference = None
                self.slip = None
                self.wrist_load_t = self.last_head_face = -np.inf
            return super().update(sample, frames)

        def measure(self, frame):
            p = self.p
            before = self.stock
            super().measure(frame)
            if self.stock is not before:
                self.last_head_face = p.clock
            wrist = p.camera_frames.get('wrist')
            if wrist is None or wrist.depth is None or wrist.timestamp <= self.last_wrist:
                return
            self.last_wrist = wrist.timestamp
            eye = p.data.cam('grasp_face_depth')
            eye_R = eye.xmat.reshape(3,3)
            # Use the known, stationary rack marks for frame registration. A moving part
            # serial must never be used to update the rack's coordinate transform.
            if p.clock-self.rack_t > .20:
                surveyed = depth_survey(wrist, p.tags, self.wrist_reader.detector)
                if surveyed is not None:
                    center, rack_eye_R = surveyed
                    transform = rack_eye_R @ eye_R.T
                    believable = self.rack is not None and np.linalg.norm(self.rack[0]+self.rack[1]@eye.xpos-center)<.07
                    if believable and np.trace(transform.T@self.rack[1]) > 1+2*np.cos(np.deg2rad(15)):
                        self.rack = (center-transform@eye.xpos, transform)
                        self.rack_t = p.clock
                        self.notes.append((round(p.clock,3),'wrist_rack_fix',p.phase))
            ids_first = 400 + 5*(int(p.orders[p.order_index]['serial'][-2:])-1)
            refs = {ids_first+i:_face_corners(f) for i,f in retained_serial_faces(p.part_type)}
            quads, ids, _ = self.wrist_reader.detector.detectMarkers(wrist.rgb)
            if ids is None:return
            faces={int(i):q.reshape(4,2) for i,q in zip(ids.flat,quads)}
            fitted=optical_fit(faces,refs,wrist.depth,wrist.intrinsics(),distance=(.055,.55))
            if fitted is None:return
            optic_R, xyz = fitted
            basis = eye_R@OPTICAL_FROM_GL
            part, part_R = eye.xpos + basis@xyz, basis@optic_R
            if p.phase in ('enter','reach') and p.clock-self.last_head_face > .24 and self.rack is not None and p.clock-self.rack_t<=.9:
                offset,R = self.rack
                center,axes = offset+R@part, R@part_R
                if axes[2,2] > np.cos(np.deg2rad(24)) and (self.stock is None or np.linalg.norm(center-self.stock[0]) < .045):
                    self.stock = (center,axes)
                    self.notes.append((round(p.clock,3),'wrist_centered_pickup',p.phase))
            # A grasp starts with the boss centered. Look for a subsequent change of the
            # boss relative to the palm, which directly detects slip in the measured hand frame.
            if p.phase not in ('close','lift','extract'):return
            tcp=p.data.site_xpos[p.tool_id];hand_R=p.data.site_xmat[p.tool_id].reshape(3,3)
            boss=p.data.site_xpos[p.tool_id] - (part + part_R@np.array([.008,0.,.013]))
            residual=hand_R.T@boss
            if np.linalg.norm(residual)>.075:return
            if self.reference is None and ((p.phase=='close' and p.stage_age>.85) or (p.phase=='lift' and p.stage_age<.40)):
                self.reference=residual.copy()
                self.notes.append((round(p.clock,3),'wrist_grasp_reference',p.phase))
            if self.reference is not None:
                self.slip=float(np.linalg.norm(residual-self.reference));self.wrist_load_t=p.clock
                self.notes.append((round(p.clock,3),'wrist_load_offset_mm',p.phase,round(1000*self.slip,2)))

        def grip_change(self):
            return self.slip if self.p.clock-self.wrist_load_t<=.32 else None
    return WristHatchPinch
