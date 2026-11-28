"""Surveyed rack map, camera AprilTag fixes, stance-foot odometry and docking.

Frame convention: +X enters the racks, +Y follows the aisle. Units are metres.
Only the evaluator reads the simulated pelvis position. The controller receives
camera pixels, fixed mounting calibration, orientation and leg kinematics.
"""
import heapq
import math
import os
from pathlib import Path
import xml.etree.ElementTree as ET

import cv2
import mujoco
import numpy as np

from ..physics.scene import INDUSTRIAL_DEST_Y, INDUSTRIAL_PITCH, nums

TAG_DIR = Path(__file__).with_name('tags')
TAG_FAMILY = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
TAG_EDGE = .080
CAM_POS = np.array([.125, 0, .49])
# Optical camera +x right, +y down, +z forward, expressed in pelvis coordinates.
BODY_FROM_OPT = np.array([[0, 0, 1], [-1, 0, 0], [0, -1, 0]], dtype=float)
TAG_CENTERS = {
    10 + station * 10 + slot: np.array([.229 if station else .254, station * INDUSTRIAL_DEST_Y + (slot - 1) * INDUSTRIAL_PITCH + .145, 1.257])
    for station in range(2) for slot in range(3)
}
TAG_CENTERS[30] = np.array([.76, 1.01, 1.26])  # surveyed sign in the gap between carts
UPPER_TAG_CENTERS={40:np.array([.58,-.23,1.42]),41:np.array([.58,.24,1.42]),
                   42:np.array([.58,1.79,1.42]),43:np.array([.58,2.26,1.42])}
SURVEYED_TAGS={**TAG_CENTERS,**UPPER_TAG_CENTERS}
CORNERS = np.array([[0, 1, 1], [0, -1, 1], [0, -1, -1], [0, 1, -1]]) * TAG_EDGE / 2
HEIGHT, WIDTH = 360, 480
FOVY = 90
F = .5 * HEIGHT / np.tan(np.deg2rad(FOVY / 2))
K = np.array([[F,0,(WIDTH-1)/2], [0,F,(HEIGHT-1)/2], [0,0,1.]])
PI2 = math.tau


def wrap(x):
    return (x + math.pi) % PI2 - math.pi


def yaw_rotation(yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[c,-s,0], [s,c,0], [0,0,1.]])


def add_navigation_fixtures(root, tag_positions=None):
    """Add physical-world tag faces and calibrated onboard optics to an MJCF tree."""
    if root.find(".//camera[@name='dock_rgb']") is not None:
        return
    world = root.find('worldbody')
    pelvis = world.find(".//body[@name='pelvis']")
    ET.SubElement(pelvis,'camera',name='dock_rgb',pos=nums(CAM_POS),xyaxes='0 -1 0 0 0 1',fovy=str(FOVY))
    asset = root.find('asset')
    if asset is None:
        asset = ET.SubElement(root, 'asset')
    sensor = root.find('sensor')
    if sensor is None:
        sensor = ET.SubElement(root, 'sensor')
    ET.SubElement(sensor,'framequat',name='nav_attitude',objtype='xbody',objname='pelvis')
    for side in ('left','right'):
        ET.SubElement(sensor,'framepos',name='nav_'+side+'_foot',objtype='xbody',
                      objname=side+'_ankle_roll_link',reftype='xbody',refname='pelvis')
    layout = tag_positions if tag_positions is not None else (SURVEYED_TAGS if os.environ.get('R2R_HIGH_TAGS')=='1' else TAG_CENTERS)
    for tag,center in layout.items():
        xf = .5 * TAG_EDGE * 10/8 * (2 if tag==30 else 1)
        name = 'dock_tag_'+str(tag)
        ET.SubElement(asset,'texture',name=name,type='2d',file=str(TAG_DIR / (name+'.png')))
        ET.SubElement(asset,'material',name=name,texture=name,emission='.3',specular='0',texuniform='false')
        ET.SubElement(world,'geom',name=name,type='plane',pos=nums(center),
                      size=nums([xf,xf,.001]),xyaxes='0 -1 0 0 0 1',
                      material=name,contype='0',conaffinity='0',group='2')
        # Printed plates are mounted above the active apertures on narrow uprights.
        ET.SubElement(world,'geom',name=name+'_bracket',type='box',
                      pos=nums([center[0]+.012,center[1],center[2]-.082]),
                      size='.006 .008 .075',rgba='.37 .39 .4 1',group='2',contype='0',conaffinity='0')


class RackMap:
    """Occupancy map with fixed cart rectangles enlarged for the G1 footprint."""
    resolution = .05
    origin = np.array([-.85,-.85])
    shape = (31, 78)
    radius = .20

    def __init__(self, extra_obstacles=()):
        self.boxes = [(.27, y-.48, .61, y+.48) for y in (0, INDUSTRIAL_DEST_Y)]
        self.boxes.extend(extra_obstacles)

    def free(self, point):
        x,y = point
        end = self.origin + (np.asarray(self.shape)-1)*self.resolution
        if not (self.origin[0] <= x <= end[0]+1e-8 and self.origin[1] <= y <= end[1]+1e-8):
            return False
        for xmin,ymin,xmax,ymax in self.boxes:
            dx = max(xmin-x,0,x-xmax)
            dy = max(ymin-y,0,y-ymax)
            if math.hypot(dx,dy) < self.radius:
                return False
        return True

    def visible(self,a,b):
        a,b=np.asarray(a),np.asarray(b)
        return all(self.free(a+(b-a)*t) for t in np.linspace(0,1,2+int(np.linalg.norm(b-a)/.02)))

    def plan(self, a, b):
        a,b=np.asarray(a,dtype=float),np.asarray(b,dtype=float)
        if not self.free(a) or not self.free(b):
            return []
        if self.visible(a,b):
            return [b]
        def cell(p):
            return tuple(np.rint((p-self.origin)/self.resolution).astype(int))
        def pos(c):
            return self.origin+np.array(c)*self.resolution
        start,end=cell(a),cell(b)
        cost={start:0.}
        prev={}
        queue=[(0.,start)]
        while queue:
            _,u=heapq.heappop(queue)
            if u==end:
                points=[b]
                while u!=start:
                    points.append(pos(u))
                    u=prev[u]
                points.reverse()
                result=[]
                anchor=a
                while points:
                    for j in range(len(points)-1,-1,-1):
                        if self.visible(anchor,points[j]):
                            break
                    else:
                        return []
                    anchor=points[j]
                    result.append(anchor)
                    points=points[j+1:]
                return result
            for dx,dy in ((-1,0),(0,-1),(1,0),(0,1),(-1,-1),(-1,1),(1,-1),(1,1)):
                v=(u[0]+dx,u[1]+dy)
                if not (0<=v[0]<self.shape[0] and 0<=v[1]<self.shape[1]):
                    continue
                new=cost[u]+math.hypot(dx,dy)
                if new>=cost.get(v,float('inf')) or not self.visible(pos(u),pos(v)):
                    continue
                prev[v]=u
                cost[v]=new
                heapq.heappush(queue,(new+math.dist(v,end),v))
        return []


def detect_pose(image, detector, expected_attitude=None, surveyed_tags=None, detections=None):
    """Return camera-derived world pelvis pose and observed tag IDs."""
    surveyed_tags=SURVEYED_TAGS if surveyed_tags is None else surveyed_tags
    corners,ids,_=detector.detectMarkers(image) if detections is None else detections
    if ids is None:
        return None, []
    obj,img,known=[],[],[]
    for quad,tag in zip(corners,ids.flatten()):
        if int(tag) in surveyed_tags:
            known.append(int(tag))
            geometry=surveyed_tags[int(tag)]
            obj.extend(geometry if np.shape(geometry)==(4,3) else geometry+CORNERS*(2 if int(tag)==30 else 1))
            img.extend(quad.reshape(4,2))
    if not known:
        return None, []
    obj=np.ascontiguousarray(obj,dtype=np.float64)
    img=np.ascontiguousarray(img,dtype=np.float64)
    if expected_attitude is not None:
        # Gravity and a cell-aligned heading from the simulated pelvis IMU fix rotation.
        # Infer translation solely from tag corner rays. At frontal incidence a
        # square alone has two nearly indistinguishable orientation estimates.
        cam_from_world=(expected_attitude @ BODY_FROM_OPT).T
        oriented=obj @ cam_from_world.T
        uv=(img-K[:2,2])/F
        n=len(obj)
        A=np.zeros((2*n,3))
        A[0::2,0]=1
        A[1::2,1]=1
        A[0::2,2]=-uv[:,0]
        A[1::2,2]=-uv[:,1]
        b=(uv*oriented[:,2,None]-oriented[:,:2]).ravel()
        t=np.linalg.lstsq(A,b,rcond=None)[0]
        xyz=oriented+t
        if np.min(xyz[:,2])<=.025:
            return None,known
        projected=K[:2,2]+F*xyz[:,:2]/xyz[:,2,None]
        if np.sqrt(np.mean(np.sum((projected-img)**2,axis=1)))>3.:
            return None,known
        position=-cam_from_world.T @ t - expected_attitude @ CAM_POS
        yaw=math.atan2(expected_attitude[1,0],expected_attitude[0,0])
        return np.r_[position[:2],yaw],known
    ok,rvecs,tvecs,_=cv2.solvePnPGeneric(obj,img,K,None,flags=cv2.SOLVEPNP_IPPE)
    if not ok:
        return None,known
    scored=[]
    for r,t in zip(rvecs,tvecs):
        r,t=cv2.solvePnPRefineLM(obj,img,K,None,r,t)
        world_from_cam=cv2.Rodrigues(r)[0].T
        wr=world_from_cam @ BODY_FROM_OPT.T
        pelvis=-world_from_cam @ t.reshape(3) - wr @ CAM_POS
        projection=cv2.projectPoints(obj,r,t,K,None)[0].reshape(-1,2)
        error=np.sqrt(np.mean(np.sum((projection-img)**2,axis=1)))
        if expected_attitude is not None:
            # Use measured gravity to resolve the planar pose ambiguity.
            error+=20*np.linalg.norm(wr[2]-expected_attitude[2])
        yaw=math.atan2(wr[1,0],wr[0,0])
        if -.98 < pelvis[0] < .18 and .38 < pelvis[2] < 1.05:
            scored.append((error,np.r_[pelvis[:2],yaw]))
    if not scored:
        return None,known
    score,pose=min(scored,key=lambda a:a[0])
    return (pose if score<9 else None),known


class DockNavigator:
    """Fuse foot odometry and onboard tag images; send body-frame gait commands."""
    def __init__(self, model, data, camera=True, initial_pose=None):
        self.m,self.d=model,data
        self.map=RackMap()
        self.surveyed_tags=SURVEYED_TAGS
        self.station_centers={'source':0.,'target':INDUSTRIAL_DEST_Y,'destination':INDUSTRIAL_DEST_Y}
        from .head_camera import sensor_scene_options
        self.scene_options=sensor_scene_options()
        self.renderer=mujoco.Renderer(model,HEIGHT,WIDTH) if camera else None
        params=cv2.aruco.DetectorParameters()
        params.cornerRefinementMethod=cv2.aruco.CORNER_REFINE_SUBPIX
        self.detector=cv2.aruco.ArucoDetector(TAG_FAMILY,params)
        self.pose=np.array(initial_pose if initial_pose is not None else [0.,0.,0.],dtype=float)
        self.valid=initial_pose is not None
        self.at_goal=False
        self.last_imu_yaw=None
        self.last_feet=None
        self.last_update=-1.
        self.last_camera=-1.
        self.last_fix=-1.
        self.fixes=0
        self.frames=0
        self.tag_ids=[]
        self.frame=None
        self.route=[]
        self.target_key=None
        self.lost=False

    def _visual_fix(self,imu):
        return detect_pose(self.frame,self.detector,imu,self.surveyed_tags,self.detected)

    def _fix_weight(self,err):
        if not self.valid:
            return 1.
        return .45 if np.linalg.norm(err[:2])<.38 and abs(err[2])<.55 else 0.

    def observe(self):
        now=float(self.d.time)
        if abs(now-self.last_update)<1e-8:
            return
        self.last_update=now
        imu=np.empty(9)
        mujoco.mju_quat2Mat(imu,self.d.sensor('nav_attitude').data)
        imu=imu.reshape(3,3)
        measured_yaw=np.arctan2(imu[1,0],imu[0,0])
        if self.last_imu_yaw is not None:
            self.pose[2]=wrap(self.pose[2]+wrap(measured_yaw-self.last_imu_yaw))
        self.last_imu_yaw=measured_yaw
        attitude=yaw_rotation(self.pose[2]-measured_yaw) @ imu
        feet=np.array([attitude @ self.d.sensor('nav_'+s+'_foot').data for s in ('left','right')])
        if self.last_feet is not None:
            foot=np.argmin((feet+self.last_feet)[:,2])
            self.pose[:2]+=(self.last_feet[foot]-feet[foot])[:2]
        self.last_feet=feet
        if self.renderer is not None and now-self.last_camera>=.14-1e-6:
            self.last_camera=now
            self.renderer.update_scene(self.d,camera='dock_rgb',scene_option=self.scene_options)
            self.frame=self.renderer.render()
            self.detected=self.detector.detectMarkers(self.frame)
            pose,self.tag_ids=self._visual_fix(imu)
            self.frames+=1
            if pose is not None:
                err=pose-self.pose
                err[2]=wrap(err[2])
                weight=self._fix_weight(err)
                if weight:
                    self.pose+=weight*err
                    self.pose[2]=wrap(self.pose[2])
                    self.valid=True
                    self.last_fix=now
                    self.fixes+=1
        self.lost=not self.valid or (self.renderer is not None and now-self.last_fix>5.)

    def command(self,station,slot=1,goal_offset_x=0.):
        if station not in ('source','target','destination') or slot not in (0,1,2):
            raise ValueError('Unknown docking station or slot')
        self.observe()
        goal=np.array([.025+goal_offset_x, self.station_centers[station]+(slot-1)*INDUSTRIAL_PITCH+.145])
        self.at_goal=False
        if self.lost:
            return np.zeros(3)
        key=(station,slot,goal_offset_x)
        if key!=self.target_key or not self.route:
            self.target_key=key
            self.route=[]
            anchor=self.pose[:2].copy()
            if abs(anchor[1]-goal[1])>.55:
                # Leave the rack face and cross the aisle before approaching the target.
                itinerary=[np.array([-.28,anchor[1]]),np.array([-.28,goal[1]]),goal]
            else:
                itinerary=[goal]
            for waypoint in itinerary:
                leg=self.map.plan(anchor,waypoint)
                if not leg:
                    self.route=[]
                    return np.zeros(3)
                self.route.extend(leg)
                anchor=waypoint
        while len(self.route)>1 and np.linalg.norm(self.route[0]-self.pose[:2])<.075:
            self.route.pop(0)
        if not self.map.visible(self.pose[:2],self.route[0]):
            self.route=[]
            return np.zeros(3)
        err=self.route[0]-self.pose[:2]
        # At the rack face, require a fresh perception fix before declaring docked.
        fresh=self.renderer is None or self.d.time-self.last_fix<.6 or goal_offset_x<-.1
        self.at_goal=bool(len(self.route)==1 and np.linalg.norm(err)<.044 and abs(self.pose[2])<.13 and fresh)
        body=yaw_rotation(self.pose[2])[:2,:2].T @ err
        return np.r_[np.clip(body*1.55,[-.24,-.29],[.24,.29]),np.clip(-self.pose[2]*1.1,-.32,.32)]

    def close(self):
        if self.renderer is not None:
            self.renderer.close()
            self.renderer=None
