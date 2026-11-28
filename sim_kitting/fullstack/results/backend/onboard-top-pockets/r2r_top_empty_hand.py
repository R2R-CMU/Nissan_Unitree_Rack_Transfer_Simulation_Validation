"""Measure trim relative to a surveyed receiver before opening the fingers."""
from collections import deque
from itertools import product

import cv2
import numpy as np

from .compact_cell import YAW, cell, world

from .onboard_vision import OPTICAL_FROM_GL
from .onboard_labels import PrintedPartReader
from .compact_job import placement_rotation
from .physics import rz

SQUARE = np.float32([[0,0],[1,0],[1,1],[0,1]])
def project(points, homography):
    return cv2.perspectiveTransform(np.asarray(points,'float32').reshape(-1,1,2),homography).reshape(-1,2)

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


class TopInspection:
    def __init__(self, p, move=True):
        self.p=p;self.move=move;self.reader=PrintedPartReader();self.waist=None;self.last=-np.inf;self.poses=[];self.notes=[]
        self.axes=np.array([p.model.actuator('waist_'+n+'_joint').id for n in ('yaw','roll','pitch')])
        self.nominal=np.radians([-10,-12,-28.])
        self.original_verify=p._verify
        self.original_update=p.update
        self.last_t=None
    def active(self):
        return self.p.target_slot<5 and self.p.part_type=='lh_upper_b_pillar'
    def verify(self):
        p=self.p
        if not self.active():return self.original_verify()
        f=p.camera_frames.get('head')
        if f is not None and f.timestamp>self.last:
            self.last=f.timestamp; eye=depth_survey(f,p.tags,p.vision.tags)
            pos=cell('target',p.target_slot);pos[2]+=.054  # flange-frame origin from B-pillar CAD
            nominal=world('target',pos); R=rz(YAW['target'])@placement_rotation(p.part_type)
            pose=None if eye is None else self.reader.locate(f,*eye,p.part_type,p.orders[p.order_index]['serial'],nominal,R)
            seen=None
            if pose is not None:
                point,r=pose; h=p.data.cam('g1_head_rgb'); tcp=p.data.site_xpos[p.tool_id]
                hand_pos=eye[0]+eye[1]@(h.xmat.reshape(3,3).T@(tcp-h.xpos))
                mm=1000*np.linalg.norm(point-nominal); deg=np.degrees(np.arccos(np.clip((np.trace(R.T@r)-1)/2,-1,1))); gap=1000*np.linalg.norm(hand_pos-point)
                seen=[float(mm),float(deg),float(gap)]
                if mm<45 and deg<=20 and gap>130:self.poses.append(point.copy())
                else:self.poses.clear()
            else:self.poses.clear()
            stable=len(self.poses)>=3 and np.max(np.linalg.norm(np.diff(self.poses[-3:],axis=0),axis=1))<.006
            self.notes.append(dict(t=f.timestamp,serial_pose=seen,rack=eye is not None,stable=bool(stable),measured_waist_deg=np.degrees(p.data.qpos[p.qadr[self.axes]]).round(2).tolist()))
            if stable:
                p._accept_release();return
        if p.stage_age>4.5:p._fail('placement_unverified_by_camera')
    def update(self,sample,frames):
        p=self.p; out=self.original_update(sample,frames)
        if self.active() and p.phase=='verify_placement':
            if self.waist is None:self.waist=sample.position[self.axes].copy()
            dt=.02 if self.last_t is None else np.clip(sample.time-self.last_t,0,.04)
            self.last_t=sample.time
            if self.move:
                self.waist+=np.clip(self.nominal-self.waist,-.53*dt,.53*dt)
                out[self.axes]=self.waist
        return out
def enable_top_inspection(p,move=True):
    w=TopInspection(p,move);p.update=w.update;p._verify=w.verify;return w
