"""Read a four-dot grasp feature with a wrist-mounted short-range depth camera."""
from itertools import product
import xml.etree.ElementTree as ET

import mujoco
import numpy as np

from ..physics.scene import PARTS,nums
from ..physics.vision import _RAY_NORMAL

COLORS=((.86,.15,.71),(.19,.84,.68),(.90,.60,.24),(.45,.28,.88))
YEYE=(-.11,-.045,.074)
_A,_B=np.meshgrid(np.linspace(-.78,.78,140),np.linspace(-.60,.60,106))
_LOCAL_PIXELS=np.stack([_A.ravel(),_B.ravel()],axis=1)
_GROUPS=np.array([1,0,0,1,1,0],dtype=np.uint8)


def dots(family):
    hx,hy,hz=PARTS[family]['half']
    return np.array([[-hx-.0021,sy*hy*.42,sz*hz*.75] for sy,sz in product((-1,1),repeat=2)])


def add_dots(root,stock):
    for i,part in enumerate(stock):
        base=root.find(f".//body[@name='part_{i+1:02d}']")
        for k,(xyz,col) in enumerate(zip(dots(part),COLORS)):
            ET.SubElement(base,'geom',name=f'part_{i+1:02d}_boss_dot{k}',pos=nums(xyz),
                          type='sphere',size='.003',rgba=nums([*col,1]),mass='0',group='3',contype='0',conaffinity='0')


def read_pose(model,data,family,tcp,rotation,eye_local=YEYE,aim_local=(-.03,0.,0.)):
    eye=tcp+rotation@np.asarray(eye_local)
    f=np.asarray(aim_local)-eye_local
    f/=np.linalg.norm(f)
    side=np.cross(f,[0.,0.,1.]);side/=np.linalg.norm(side);up=np.cross(side,f)
    directions=f+_LOCAL_PIXELS[:,:1]*side+_LOCAL_PIXELS[:,1:]*up
    directions/=np.linalg.norm(directions,axis=1)[:,None]
    rays=np.einsum('ij,nj->ni',rotation,directions,optimize=False)
    ids=np.empty(len(rays),np.int32);depth=np.empty(len(rays))
    mujoco.mj_multiRay(model,data,eye,rays.ravel(),_GROUPS,1,-1,ids,depth,*_RAY_NORMAL,len(rays),.42)
    refs=[];points=[]
    for ref,color in zip(dots(family),COLORS):
        mask=(ids>=0)&(depth>0)&(np.abs(model.geom_rgba[ids,:3]-color).max(axis=1)<.01)
        if mask.sum()<6:continue
        p=eye+rays[mask]*depth[mask,None];a=p-p.mean(axis=0);b=(p*p).sum(axis=1)
        center=np.linalg.lstsq(2*a,b-b.mean(),rcond=None)[0]
        if np.linalg.norm(center-p.mean(axis=0))>.006:continue
        refs.append(ref);points.append(center)
    if len(points)<3:return None
    p=np.asarray(points);q=np.asarray(refs)
    u,_,vt=np.linalg.svd((q-q.mean(0)).T@(p-p.mean(0)))
    R=vt.T@np.diag([1.,1.,np.linalg.det(vt.T@u.T)])@u.T
    xyz=p.mean(0)-R@q.mean(0)
    if np.max(np.linalg.norm(p-(xyz+(R@q.T).T),axis=1))>.002:return None
    return xyz,R


def mount_camera(root):
    from ..physics.scene import GRASP_SITE
    wrist=root.find(".//body[@name='right_wrist_yaw_link']")
    offset=np.array([-.12,-.068,-.052])
    forward=np.array([-.03,0.,0.])-offset
    forward/=np.linalg.norm(forward)
    side=np.cross(forward,[0.,0.,1.]);side/=np.linalg.norm(side)
    up=np.cross(side,forward)
    ET.SubElement(wrist,'camera',name='grasp_face_depth',pos=nums(np.asarray(GRASP_SITE)+offset),
                  xyaxes=nums([*side,*up]),fovy='62')


class FlangeServo:
    def __init__(self):
        self.fixes=0;self.last_fix=-1.;self.last=None;self.error=None

    def update(self,job):
        if job.part_type!='upper_hatch_finisher' or job.phase not in ('preinsert','insert','lower'):
            return
        if job.cycles%5:return
        d=job.data;tcp=d.site('grasp_center')
        if hasattr(job,'_face_pose'):
            pose=job._face_pose()
        else:
            pose=read_pose(job.model,d,job.part_type,tcp.xpos,tcp.xmat.reshape(3,3),(-.12,-.068,-.052))
        if pose is None:return
        oldR=job.rot.copy();oldp=job.place.copy()
        angle=job._placement_from_observation(pose)
        self.fixes+=1;self.last_fix=float(d.time);self.last=job._in_map(pose[0])
        self.error=angle
        if not getattr(job,'flange_visual_servo',False):
            job.rot=oldR;job.place=oldp
            return
        q=np.empty(4);mujoco.mju_mat2Quat(q,(oldR.T@job.rot).ravel())
        if q[0]<0:q=-q
        total=2*np.arccos(np.clip(q[0],-1,1))
        f=min(.72,.16/max(total,1e-8))
        q=(1.-f)*np.array([1.,0.,0.,0.])+f*q
        matrix=np.empty(9);mujoco.mju_quat2Mat(matrix,q/np.linalg.norm(q))
        job.rot=oldR@matrix.reshape(3,3)
        job.place=oldp+np.clip(.65*(job.place-oldp),-.009,.009)
