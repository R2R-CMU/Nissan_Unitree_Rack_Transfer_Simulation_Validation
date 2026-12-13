"""G1 optical observations from images, encoder camera poses and a surveyed rack map."""
from dataclasses import dataclass
from itertools import combinations, product
import xml.etree.ElementTree as ET

import cv2
import numpy as np

from .compact_cell import PITCH, YAW, cell, fiducials, world
from .head_camera import NAME, HEIGHT, WIDTH, sensor_scene_options
from .navigation import CORNERS, TAG_DIR, TAG_FAMILY, yaw_rotation
from .onboard_part import HUES, MarkedPartFitter, rotation_error
from .physics_flange import dots
from ..physics.industrial_cell import MOUTH_X, metrology_points
from ..physics.scene import nums


PROFILES = ('head-rgb', 'head-rgbd', 'head-wrist-rgbd', 'head-rack-rgbd')
OPTICAL_FROM_GL = np.diag([1., -1., -1.])


@dataclass(frozen=True)
class CameraFrame:
    rgb: np.ndarray
    depth: np.ndarray | None
    fovy: float
    name: str
    timestamp: float | None = None

    def intrinsics(self):
        h, w = self.rgb.shape[:2]
        f = .5 * h / np.tan(np.deg2rad(.5 * self.fovy))
        return np.array([[f, 0., .5*(w-1)], [0., f, .5*(h-1)], [0., 0., 1.]])


class OnboardImager:
    """Simulator driver. The only payload leaving this boundary is a pixel frame."""
    def __init__(self, model, profile='head-rgbd'):
        import mujoco
        if profile not in PROFILES:
            raise ValueError(f'Unknown camera suite {profile}')
        self.profile = profile
        self.model = model
        self.options = sensor_scene_options()
        self.renderer = mujoco.Renderer(model, HEIGHT, WIDTH)
        self.last = {}
        self.rack_renderer = None
        self.rack_slot = None

    def capture_rack(self, data):
        """The fixed camera in the pocket named in the work order (self.rack_slot)."""
        import mujoco
        from . import onboard_rack_camera as rack
        if self.profile != 'head-rack-rgbd' or self.rack_slot is None:
            raise ValueError('Rack camera unavailable')
        stamp = round(float(data.time), 6)
        key = ('rack', self.rack_slot)
        if key in self.last and 0 <= stamp-self.last[key][0] < (1/30-1e-6):
            return self.last[key][1]
        if self.rack_renderer is None:
            self.rack_renderer = mujoco.Renderer(self.model, rack.HEIGHT, rack.WIDTH)
        name = rack.name(self.rack_slot)
        self.rack_renderer.update_scene(data, camera=name, scene_option=self.options)
        rgb = self.rack_renderer.render()
        self.rack_renderer.enable_depth_rendering()
        try:
            z = self.rack_renderer.render()
        finally:
            self.rack_renderer.disable_depth_rendering()
        near, far = rack.DEPTH_RANGE
        depth = np.where((z>=near)&(z<=far), np.rint(1000*z)*.001, np.nan).astype(np.float32)
        frame = CameraFrame(rgb, depth, float(self.model.camera(name).fovy[0]), name, stamp)
        self.last[key] = stamp, frame
        return frame

    def capture(self, data, camera='head'):
        if camera == 'rack':
            return self.capture_rack(data)
        if camera not in ('head','wrist') or (camera=='wrist' and self.profile!='head-wrist-rgbd'):
            raise ValueError(f'Camera {camera} unavailable with {self.profile}')
        stamp = round(float(data.time), 6)
        if camera in self.last and 0 <= stamp-self.last[camera][0] < (1/30-1e-6):
            return self.last[camera][1]
        name = NAME if camera=='head' else 'grasp_face_depth'
        self.renderer.update_scene(data, camera=name, scene_option=self.options)
        rgb = self.renderer.render()
        depth = None
        if self.profile != 'head-rgb':
            self.renderer.enable_depth_rendering()
            try:
                z = self.renderer.render()
            finally:
                self.renderer.disable_depth_rendering()
            near, far = (.28, 3.0) if camera=='head' else (.07, .50)
            # Nominal aligned depth at millimetre resolution. Reflective surfaces,
            # stereo occlusion and rolling shutter require physical-camera tests.
            depth = np.where((z>=near)&(z<=far), np.rint(1000*z)*.001, np.nan).astype(np.float32)
        frame = CameraFrame(rgb, depth, float(self.model.camera(name).fovy[0]), name, stamp)
        self.last[camera] = stamp, frame
        return frame

    def close(self):
        self.renderer.close()
        if self.rack_renderer is not None:
            self.rack_renderer.close()


def _additional_tags():
    """Printed labels on the chassis below the bottom row, plus painted aisle markers."""
    boards = {}
    for station, ids, height in (
        ('source', (106,107,108,109,110), .54),
        ('target', (196,197,198,199,200), .46),
    ):
        axes = yaw_rotation(YAW[station])
        right = axes @ [0.,-1.,0.]
        up = np.array([0.,0.,1.])
        for col, tag in enumerate(ids):
            pos = world(station,[MOUTH_X-.012, (col-2)*PITCH[station], height])
            boards[tag] = pos, right, up, .085
    # A printed patch on the unused shoulder of each pocket remains visible
    # when a close head view crops out the chassis and the upper rail. It lies
    # flush on the existing shelf, outside the central grasp and insertion path.
    for station,first,x,lateral in (('source',300,.317,.107),('target',330,.394,.073)):
        right = yaw_rotation(YAW[station]) @ [0.,-1.,0.]
        up = yaw_rotation(YAW[station]) @ [1.,0.,0.]
        for slot in range(15):
            if slot % 5 in (1,3):
                continue
            _, y, z = cell(station,slot)
            center=world(station,[x,y+lateral,z+.0009])
            boards[first+slot]=center,right,up,.042
    # Printed, flush floor markings. These do not affect foot contact.
    for tag, xy in zip((118,119,120,121), ((-.16, .66),(-.50,1.39),(.32,1.15),(-.77,.19))):
        boards[tag] = np.array([*xy,.002]), np.array([1.,0.,0.]), np.array([0.,1.,0.]), .13
    return boards


def surveyed_tag_corners():
    tags = {tag:center+CORNERS @ yaw_rotation(YAW[station]).T*(2 if tag==30 else 1)
            for tag,(station,center) in fiducials(end_board=False).items()}
    for tag,(center,right,up,size) in _additional_tags().items():
        tags[tag] = center+.5*size*np.stack([-right+up,right+up,right-up,-right-up])
    return tags


def prepare_onboard_scene(xml, stock=None):
    """Install the surveyed landmarks and optionally the printed workpiece serials.

    Stock is the ordered work-order family manifest, one entry per part number.
    """
    root = ET.fromstring(xml)
    asset, body = root.find('asset'), root.find('worldbody')
    for tag,(center,right,up,size) in _additional_tags().items():
        name='onboard_tag_'+str(tag)
        if root.find(f".//geom[@name='{name}']") is not None:
            continue
        ET.SubElement(asset, 'texture', name=name, type='2d',
                      file=str(TAG_DIR/f'dock_tag_{tag}.png'))
        ET.SubElement(asset, 'material', name=name, texture=name, emission='.3', specular='0', texuniform='false')
        # Source images include a white border of 1/8 the encoded edge on each side.
        ET.SubElement(body,'geom',name=name,type='plane',pos=nums(center),
                      xyaxes=nums([*right,*up]),size=nums([size*.625,size*.625,.001]),
                      material=name,contype='0',conaffinity='0',group='2')
    scene = ET.tostring(root, encoding='unicode')
    if stock is not None:
        from .onboard_labels import add_serial_labels
        scene = add_serial_labels(scene, stock)
    return scene


class OnboardVision:
    def __init__(self):
        params = cv2.aruco.DetectorParameters()
        params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        self.tags = cv2.aruco.ArucoDetector(TAG_FAMILY, params)
        self.fitter = MarkedPartFitter()
        self.last_world_from_base = None
        self.last_reprojection_px = None
        self.last_marker_pixels = 0
        self.last_part_method = None
        self.serial_reader = None

    def localize(self, frame, camera_offset, camera_rotation, surveyed_tags, pelvis_attitude=None):
        """Recover the pelvis pose using visible tag corners and the camera pose from FK."""
        detections, ids, _ = self.tags.detectMarkers(frame.rgb)
        tag_ids = [int(k) for k in ids.flatten()] if ids is not None else []
        pairs = [(np.asarray(surveyed_tags[i], np.float64).reshape(4,3), q.reshape(4,2))
                 for i,q in zip(tag_ids,detections) if i in surveyed_tags]
        self.last_world_from_base = None
        self.last_reprojection_px = None
        if not pairs:
            return None, tag_ids
        obj = np.concatenate([o for o,_ in pairs])
        img = np.concatenate([uv for _,uv in pairs]).astype(np.float64)
        k = frame.intrinsics()
        candidates = []
        # Individual planar hypotheses also cover multiple tags on perpendicular racks.
        for o,uv in pairs:
            center = o.mean(axis=0)
            ok, rvecs, tvecs,_ = cv2.solvePnPGeneric(o-center,uv,k,None,flags=cv2.SOLVEPNP_IPPE)
            if ok:
                for r,t in zip(rvecs,tvecs):
                    candidates.append((r,t-cv2.Rodrigues(r)[0]@center.reshape(3,1)))
        ranked = []
        for r,t in candidates:
            r_cv_world = cv2.Rodrigues(r)[0]
            world_from_base = r_cv_world.T @ OPTICAL_FROM_GL @ camera_rotation.T
            if pelvis_attitude is not None:
                grav = np.linalg.norm(world_from_base[2]-pelvis_attitude[2])
                if grav > .35:
                    continue
            else:
                grav = 0.
            if (obj @ r_cv_world.T + t.reshape(3))[:,2].min()<=.02:
                continue
            proj = cv2.projectPoints(obj,r,t,k,None)[0].reshape(-1,2)
            residual = np.linalg.norm(proj-img,axis=1)
            inliers = residual < 4.
            if np.sum(inliers)>=4:
                ranked.append((-int(inliers.sum()), np.mean(residual[inliers])+3*grav, r,t,inliers))
        if not ranked:
            return None,tag_ids
        _,_,r,t,inliers = min(ranked,key=lambda x: x[:2])
        r,t=cv2.solvePnPRefineLM(obj[inliers],img[inliers],k,None,r.copy(),t.copy())
        if pelvis_attitude is not None:
            # A single planar tag poorly constrains tilt. The pelvis IMU measures
            # gravity independently; estimate its unknown yaw and camera translation
            # from corners. No magnetometer or world-aligned simulated yaw is used.
            initial = cv2.Rodrigues(r)[0].T @ OPTICAL_FROM_GL @ camera_rotation.T
            diff = initial @ pelvis_attitude.T
            angle = np.arctan2(diff[1,0],diff[0,0])
            r0 = yaw_rotation(angle) @ pelvis_attitude @ camera_rotation @ OPTICAL_FROM_GL
            opt = np.r_[angle, (r0 @ (-t.reshape(3)))]
            pts, pixels = obj[inliers], img[inliers]
            def project(parameters):
                world_from_opt = yaw_rotation(parameters[0]) @ pelvis_attitude @ camera_rotation @ OPTICAL_FROM_GL
                cam = (pts-parameters[1:]) @ world_from_opt
                if np.min(cam[:,2]) <= .025:
                    return None
                return k[:2,2] + cam[:,:2]/cam[:,2:3]*k[0,0]
            for _ in range(5):
                prediction = project(opt)
                if prediction is None:
                    break
                perturbed=[project(opt+delta) for delta in np.eye(4)*.0001]
                if any(v is None for v in perturbed):
                    break
                derivative=np.stack([((v-prediction)*10000).ravel() for v in perturbed],axis=1)
                update=np.linalg.lstsq(derivative,(pixels-prediction).ravel(),rcond=None)[0]
                if np.linalg.norm(update)>.18:
                    break
                opt+=update
                if np.linalg.norm(update)<.00001:
                    break
            measured=project(opt)
            if measured is not None and np.max(np.linalg.norm(measured-pixels,axis=1))<3.0:
                orient=yaw_rotation(opt[0]) @ pelvis_attitude @ camera_rotation @ OPTICAL_FROM_GL
                r=cv2.Rodrigues(orient.T)[0]
                t=(-orient.T@opt[1:]).reshape(3,1)
        residual = cv2.projectPoints(obj[inliers],r,t,k,None)[0].reshape(-1,2)-img[inliers]
        rmse = float(np.sqrt(np.mean(np.sum(residual**2,axis=1))))
        world_from_opt = cv2.Rodrigues(r)[0].T
        world_from_base = world_from_opt @ OPTICAL_FROM_GL @ camera_rotation.T
        xyz = -world_from_opt @ t.reshape(3) - world_from_base @ camera_offset
        if rmse>3.0 or not .35<xyz[2]<1.05:
            return None,tag_ids
        self.last_world_from_base, self.last_reprojection_px = world_from_base, rmse
        return xyz,tag_ids

    def locate_part(self, frame, camera_xyz, camera_rotation, family, around, prior_rotation, unit=None):
        """All transforms must come from encoders, localization or design calibration."""
        self.last_marker_pixels = 0
        self.last_part_method = None
        if unit is not None:
            from .onboard_labels import PrintedPartReader
            if self.serial_reader is None:
                self.serial_reader = PrintedPartReader()
            found = self.serial_reader.locate(frame,camera_xyz,camera_rotation,family,unit,around,prior_rotation)
            if found is not None:
                self.last_part_method = 'printed serial'
                return found
        if frame.depth is not None:
            found=self.fitter.fit(frame.rgb,frame.depth,camera_xyz,camera_rotation,
                                  frame.fovy,np.asarray(around),family,prior_rotation)
            if found is not None and np.linalg.norm(found[0]-around)<.090:
                self.last_marker_pixels=self.fitter.last_marker_pixels
                self.last_part_method = 'coloured marks + depth'
                return found
        found = self._monocular_part(frame,camera_xyz,camera_rotation,family,around,prior_rotation)
        if found is not None:
            self.last_part_method = 'coloured marks'
        return found

    def reacquire_in_hand(self, frame, camera_xyz, camera_rotation, family, hand_center, prior_rotation):
        """Recover a rotated part near the encoded hand after a documented loss of sight.

        Require three distinct physical marks with valid ranges. Two-mark planar
        solutions and unregistered RGB are ambiguous in this wider search.
        """
        self.last_marker_pixels = 0
        self.last_part_method = None
        if frame.depth is None:
            return None
        found = self.fitter.fit(frame.rgb, frame.depth, camera_xyz, camera_rotation,
                                frame.fovy, np.asarray(hand_center), family, prior_rotation,
                                reacquire=True)
        if found is not None and np.linalg.norm(found[0] - hand_center) <= .08:
            self.last_marker_pixels = self.fitter.last_marker_pixels
            self.last_part_method = 'three depth marks in hand'
            return found
        return None

    def _monocular_part(self,frame,eye,rot,family,around,prior):
        k = frame.intrinsics()
        world_from_opt = rot @ OPTICAL_FROM_GL
        centre = world_from_opt.T @ (around-eye)
        if centre[2]<.05:
            return None
        uv = (k @ centre)[:2]/centre[2]
        span = k[0,0]*.19/max(centre[2]-.08,.06)
        height,width = frame.rgb.shape[:2]
        lo = np.maximum([0,0],np.floor(uv-span).astype(int))
        hi = np.minimum([width,height],np.ceil(uv+span).astype(int))
        if np.any(hi-lo<4):
            return None
        hsv = cv2.cvtColor(frame.rgb[lo[1]:hi[1],lo[0]:hi[0]],cv2.COLOR_RGB2HSV)
        refs = np.vstack((dots(family),[p for _,p in metrology_points(family)]))
        bins = []
        for i,hue in enumerate(HUES):
            diff=np.abs(hsv[:,:,0].astype(np.int16)-hue)
            mask=(np.minimum(diff,180-diff)<=8)&(hsv[:,:,1]>65)&(hsv[:,:,2]>40)
            _,_,stats,centroids=cv2.connectedComponentsWithStats(mask.astype(np.uint8))
            p=k @ (world_from_opt.T @ (around+prior@refs[i]-eye))
            guess=p[:2]/max(p[2],.05)
            max_diam=(.019 if i<4 else .029)*k[0,0]/max(centre[2]-.1,.06)+3
            candidates=[(point+lo,int(stat[-1])) for point,stat in zip(centroids[1:],stats[1:])
                        if stat[-1]>=4 and max(stat[2:4])<=max_diam and min(stat[2:4])>=2]
            candidates.sort(key=lambda q:np.linalg.norm(q[0]-guess))
            bins.append(candidates[:2])
        best=None
        for members in combinations([i for i in range(7) if bins[i]],4):
            ref = refs[list(members)].astype(np.float64)
            for selected in product(*(bins[i] for i in members)):
                obs=np.array([s[0] for s in selected])
                ok,rvecs,tvecs,_=cv2.solvePnPGeneric(ref,obs,k,None,flags=cv2.SOLVEPNP_AP3P)
                if not ok:
                    continue
                for r,t in zip(rvecs,tvecs):
                    if not np.isfinite(t).all() or t[2,0]<.04:
                        continue
                    xyz=eye+world_from_opt@t.reshape(3)
                    rotation=world_from_opt@cv2.Rodrigues(r)[0]
                    if np.linalg.norm(xyz-around)>.090 or rotation_error(prior,rotation)>np.deg2rad(45):
                        continue
                    proj=cv2.projectPoints(refs,r,t,k,None)[0].reshape(-1,2)
                    hits=[(j,min(np.linalg.norm(proj[j]-p[0]) for p in options)) for j,options in enumerate(bins) if options]
                    errors=[v for _,v in hits if v<2.5]
                    if len(errors)<4 or max(np.linalg.norm(proj[list(members)]-obs,axis=1))>2.5:
                        continue
                    criterion=(-len(errors),np.mean(errors)+.03*rotation_error(prior,rotation))
                    if best is None or criterion<best[0]:
                        best=criterion,xyz,rotation,sum(v[1] for v in selected)
        if best is None:
            return None
        self.last_marker_pixels=best[3]
        return best[1],best[2]
