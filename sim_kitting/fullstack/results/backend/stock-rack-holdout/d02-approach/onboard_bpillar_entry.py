"""Closed-loop B-pillar entry using stock head RGB-D and the G1 sensor bus."""
from collections import deque

import numpy as np
import cv2

from .compact_cell import YAW, local
from .onboard_labels import PrintedPartReader, _faces, _face_corners
from .onboard_top_empty import optical_fit
from .onboard_vision import OPTICAL_FROM_GL
from .physics import rz


class PillarEntry:
    def __init__(self, policy):
        self.p = policy
        self.update_original = policy.update
        self.raw_head = None
        self.detector = PrintedPartReader().detector
        self.run_original = policy._run_task_policy
        self.goto_original = policy._goto
        self.ik_original = policy._ik
        self.fixed = {i:v for i,v in policy.tags.items() if 190 <= i <= 209 or 330 <= i <= 344}
        self.faces = {405+i:_face_corners(face) for i,face in enumerate(_faces('lh_upper_b_pillar'))}
        self.anchor = None
        self.photo_arm = None
        self.seen = -np.inf
        self.last_frame = -np.inf
        self.rack_time = -np.inf
        self.witness = deque(maxlen=3)
        self.notes = []
        self.entry_at = None
        self.inspection_since = None
        self.entry_peak = -np.inf
        self.retreat = deque(maxlen=3)
        self.looked = False
        self.fix = None

    def update(self, sample, frames):
        # The existing RGB policy takes its own filtered copy downstream.
        self.raw_head = frames.get("head")
        return self.update_original(sample,frames)

    def active(self):
        p = self.p
        return p.source_slot == 1 and p.target_slot == 1 and p.part_type == 'lh_upper_b_pillar'

    def observe(self, frame):
        p = self.p
        corners, ids, _ = self.detector.detectMarkers(frame.rgb)
        if ids is None or frame.depth is None:
            return
        quads = {int(i):v.reshape(4,2) for i,v in zip(ids.flat,corners)}
        K = frame.intrinsics()
        eye = p.data.cam('g1_head_rgb')
        palm = p.data.site('grasp_center')
        optical = eye.xmat.reshape(3,3) @ OPTICAL_FROM_GL
        wrist = palm.xmat.reshape(3,3)
        fingers = p.data.qpos[p.qadr[p.fing_a]].copy()
        if self.faces.keys() & quads.keys() and p._bilateral():
            part = optical_fit(quads,self.faces,frame.depth,K,(.12,2.))
            if part is not None:
                relative = wrist.T @ (eye.xpos + optical@part[1] - palm.xpos)
                if np.linalg.norm(relative)<.095:
                    self.anchor = (relative,wrist.T @ optical @ part[0],fingers)
                    self.seen = p.clock
                    self.photo_arm = p.data.qpos[p.arm_q].copy()
        if len(self.fixed.keys() & quads.keys()) < 2:
            return
        rack = optical_fit(quads,self.fixed,frame.depth,K,(.12,3.0))
        if rack is None:
            return
        rack_R,t = rack
        head_x = float(local('target',rack_R.T @ (-t))[0])
        if p.phase=='insert' and p.cmd[0]>.02:
            self.entry_peak = max(self.entry_peak,head_x)
            if self.entry_peak-head_x>.080:
                self.retreat.append(p.clock)
            else:
                self.retreat.clear()
        if self.anchor is None:
            return
        offset,alignment,reference_fingers = self.anchor
        world_from_fk = rack_R.T @ optical.T
        part_world = rack_R.T @ (optical.T @ (palm.xpos+wrist@offset-eye.xpos)-t)
        part_rotation = world_from_fk @ wrist @ alignment
        goal_R = rz(YAW['target']) @ p.place_rotation
        angular = cv2.Rodrigues(goal_R@part_rotation.T)[0].ravel()
        delta = local('target',part_world)-p.dest
        secure = p._bilateral() and np.max(np.abs(reference_fingers-fingers))<.17
        self.rack_time=p.clock
        self.fix=(delta, angular, world_from_fk)
        if p.phase=='preinsert':
            good = (.065<=delta[2]<=.128 and abs(delta[1])<.045 and
                    np.linalg.norm(angular)<np.deg2rad(16.) and secure and p.clock-self.seen<3.2)
            # Only fresh, distinct optical exposures may count toward entry.
            self.witness.append((p.clock, bool(good)))
        if p.phase in ('preinsert','insert') and (not self.notes or p.clock-self.notes[-1]['t']>.22):
            self.notes.append(dict(t=round(p.clock,3),phase=p.phase,clearance_mm=round(1000*float(delta[2]),1),
                lateral_mm=round(1000*float(delta[1]),1),angle_deg=round(float(np.rad2deg(np.linalg.norm(angular))),1),
                head_serial_age_s=round(float(p.clock-self.seen),3),finger_contact_proxy=bool(secure),
                head_range=round(head_x,3),inspection=self.inspection_since is not None))

    def ik(self, point, attitude, previous):
        p = self.p
        if not self.active() or p.phase not in ('preinsert','insert') or self.fix is None or p.clock-self.rack_time>.36:
            return self.ik_original(point,attitude,previous)
        if self.inspection_since is not None and self.photo_arm is not None:
            # Bring the real seven-joint arm back toward its own last visible grip.
            return previous+np.clip(self.photo_arm-previous,-.035,.035)
        delta, angle, world_from_fk = self.fix
        corrections = np.array([0.,np.clip(-delta[1],-.050,.050),np.clip(.092-delta[2],-.075,.100)])
        wrist = p.data.site('grasp_center')
        gain = min(1.,max(0.,(p.clock-self.entry_at)/.8)) if self.entry_at is not None else 0.
        adaptive = wrist.xpos + world_from_fk.T @ rz(YAW['target']) @ corrections
        # Leave the approach depth under the existing motion controller. Correct
        # both transverse axes against the fresh rack reading in the robot frame.
        axes=world_from_fk.T @ rz(YAW['target'])
        local_error=axes.T@(adaptive-point)
        goal=point+gain*(axes[:,1:] @ local_error[1:])
        # Hold a fixed, small angular increment around the measured hand pose
        # for this exposure. This avoids accumulating a stale observer correction.
        if self.seen>=p.clock-3.2:
            mr=cv2.Rodrigues(angle*min(1.,np.deg2rad(15.)/max(np.linalg.norm(angle),1e-6)))[0]
            desired=world_from_fk.T@mr@world_from_fk@wrist.xmat.reshape(3,3)
            tilt=cv2.Rodrigues(desired@attitude.T)[0].ravel()
            attitude=cv2.Rodrigues(gain*tilt)[0]@attitude
        return self.ik_original(goal,attitude,previous)

    def run(self):
        p = self.p
        if not self.active():
            return self.run_original()
        if p.phase in ('carry','orient_payload','preinsert','insert'):
            frame = self.raw_head
            if frame is not None and frame.timestamp>self.last_frame and abs(frame.timestamp-p.clock)<1e-5:
                self.last_frame=frame.timestamp
                self.observe(frame)
        if p.phase=='preinsert':
            if self.entry_at is None:
                self.entry_at=p.clock
            if self.inspection_since is not None:
                if self.seen>=self.inspection_since+.12:
                    p.events.append(dict(t=round(p.clock,3),event='stock_pillar_reobserved_outside'))
                    self.inspection_since=None
                    self.witness.clear()
                elif p.clock-self.inspection_since>2.:
                    p._leg(np.zeros(3)); return p._fail('stock_pillar_reinspection_unavailable')
            elif (p.clock-self.seen>2.5 and not self.looked and self.photo_arm is not None):
                self.looked=True;self.inspection_since=p.clock
                p.events.append(dict(t=round(p.clock,3),event='stock_pillar_reinspect_outside'))
            if p.clock-self.entry_at>6.5:
                p._leg(np.zeros(3)); return p._fail('stock_pillar_entry_pose_unconfirmed')
        if p.phase=='insert' and len(self.retreat)==3 and self.retreat[-1]-self.retreat[0]<.5:
            p.cmd[:]=0.;p.velocity_integral[:]=0.;p._leg(p.cmd);return p._fail('stock_pillar_forward_motion_opposed')
        return self.run_original()

    def goto(self, phase):
        p=self.p
        if self.active() and p.phase=='preinsert' and phase=='insert':
            if (self.inspection_since is not None or len(self.witness)<3 or
                p.clock-self.witness[-1][0]>.20 or self.witness[-1][0]-self.witness[0][0]>.48 or
                not all(v for _,v in self.witness)):
                return
            p.events.append(dict(t=round(p.clock,3),event='stock_pillar_entry_clearance_confirmed'))
        return self.goto_original(phase)


def enable_pillar_entry(policy):
    guard=PillarEntry(policy)
    policy.update=guard.update
    policy._run_task_policy=guard.run
    policy._goto=guard.goto
    policy._ik=guard.ik
    return guard
