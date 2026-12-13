"""Measure trim relative to a surveyed receiver before opening the fingers."""
from collections import deque
from itertools import product

import cv2
import numpy as np

from .compact_cell import YAW, cell, world

from .onboard_vision import OPTICAL_FROM_GL
from .onboard_labels import PrintedPartReader
from .onboard_labels import retained_serial_faces, _face_corners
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


class HeadSerial:
    def __init__(self):
        self.reader=PrintedPartReader()
    def locate(self,frame,eye,eye_rotation,family,unit,goal,R):
        if frame.depth is None:return None
        corners,ids,_=self.reader.detector.detectMarkers(frame.rgb)
        if ids is None:return None
        geom={400+5*(int(unit[-2:])-1)+k:_face_corners(f) for k,f in retained_serial_faces(family)}
        obs={int(k):q.reshape(4,2) for k,q in zip(ids.flat,corners)}
        fit=optical_fit(obs,geom,frame.depth,frame.intrinsics(),distance=(.28,3.))
        if fit is None:return None
        return eye+eye_rotation@OPTICAL_FROM_GL@fit[1], eye_rotation@OPTICAL_FROM_GL@fit[0]


class TopInspection:
    def __init__(self, p, move=True):
        self.p=p;self.move=move;self.reader=HeadSerial();self.hold_until=-np.inf;self.hold=None;self.waist=None;self.last=-np.inf;self.poses=[];self.notes=[]
        self.axes=np.array([p.model.actuator('waist_'+n+'_joint').id for n in ('yaw','roll','pitch')])
        self.nominal=np.radians([-40,14,-28.])
        self.last_root=None;self.initial_root=None;self.outcome=None;self.restore_since=None
        self.original_verify=p._verify
        self.original_update=p.update
        self.last_t=None
    def active(self):
        # The dedicated head-camera check never confirmed a seated top-row hatch (0 of 8 seated parts over the
        # cx/de/df/dg runs). With a wrist camera the top-row hatch uses the same rack-registered wrist check as
        # the other two families on that row.
        return (self.p.target_slot<5 and self.p.part_type=='upper_hatch_finisher'
                and not {'wrist','rack'} & set(getattr(self.p,'cameras',())))
    def verify(self):
        p=self.p
        if not self.active():return self.original_verify()
        if self.outcome is not None:
            if p.clock-self.restore_since>=1.15:
                if self.outcome=='accepted':p._accept_release()
                else:p._fail('placement_unverified_by_camera')
            return
        f=p.camera_frames.get('head')
        if f is not None and f.timestamp>self.last:
            self.last=f.timestamp; eye=depth_survey(f,p.tags,p.vision.tags)
            pos=cell('target',p.target_slot);pos[0]+=.036;pos[2]+=.019  # target origin for the hatch drawing
            nominal=world('target',pos); R=rz(YAW['target'])@placement_rotation(p.part_type)
            if eye is not None:
                camera=p.data.cam('g1_head_rgb')
                camera_to_root=camera.xmat.reshape(3,3).T@(p.data.body('pelvis').xpos-camera.xpos)
                self.last_root=(eye[0]+eye[1]@camera_to_root)[:2]
                if self.initial_root is None:self.initial_root=self.last_root.copy()
            pose=None if eye is None else self.reader.locate(f,*eye,p.part_type,p.orders[p.order_index]['serial'],nominal,R)
            seen=None
            if pose is not None:
                point,r=pose; h=p.data.cam('g1_head_rgb'); tcp=p.data.site_xpos[p.tool_id]
                hand_pos=eye[0]+eye[1]@(h.xmat.reshape(3,3).T@(tcp-h.xpos))
                mm=1000*np.linalg.norm(point-nominal); deg=np.degrees(np.arccos(np.clip((np.trace(R.T@r)-1)/2,-1,1))); gap=1000*np.linalg.norm(hand_pos-point)
                seen=[float(mm),float(deg),float(gap)]
                if self.hold is None or p.clock>self.hold_until:
                    self.hold=p.data.qpos[p.qadr[self.axes]].copy()
                self.hold_until=p.clock+.24
                if mm<45 and deg<=20 and gap>130:self.poses.append(point.copy())
                else:self.poses.clear()
            else:self.poses.clear()
            stable=len(self.poses)>=3 and np.max(np.linalg.norm(np.diff(self.poses[-3:],axis=0),axis=1))<.006
            self.notes.append(dict(t=f.timestamp,serial_pose=seen,rack=eye is not None,stable=bool(stable),measured_waist_deg=np.degrees(p.data.qpos[p.qadr[self.axes]]).round(2).tolist()))
            if stable:
                self.outcome='accepted';self.restore_since=p.clock;return
        moved=(self.initial_root is not None and np.linalg.norm(self.last_root-self.initial_root)>.22)
        if p.stage_age>2.20 or moved:
            self.outcome='unconfirmed';self.restore_since=p.clock
    def update(self,sample,frames):
        p=self.p
        # The release measurement registers the camera to the rack from depth at the sign pixels.
        p.release_depth_frame=frames.get('head')
        if p.phase!='verify_placement':
            # The existing pick/drive program consumes RGB. Read registered depth
            # from this same camera only when inspecting the released hatch.
            from dataclasses import replace
            frames={name:replace(frame,depth=None) if name=='head' and frame.depth is not None else frame
                    for name,frame in frames.items()}
        out=self.original_update(sample,frames)
        if self.active() and p.phase=='verify_placement':
            if self.waist is None:self.waist=sample.position[self.axes].copy()
            dt=.02 if self.last_t is None else np.clip(sample.time-self.last_t,0,.04)
            self.last_t=sample.time
            if self.move:
                target=self.nominal if self.outcome is None else np.zeros(3)
                if self.outcome is None and self.hold is not None and p.clock<self.hold_until:target=self.hold
                rate=.53 if self.outcome is None else .72
                self.waist+=np.clip(target-self.waist,-rate*dt,rate*dt)
                out[self.axes]=self.waist
        return out
def enable_top_inspection(p,move=True):
    from .onboard_look_stance import hold_stance
    w=TopInspection(p,move);p.update=w.update;p._verify=w.verify;hold_stance(p,w);return w
