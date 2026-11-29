"""Recheck hand-size RGB-D patches against the calibrated back-door marker triangle at the archived stops."""
import json
import sys
from pathlib import Path
import hashlib
import cv2
import mujoco
import numpy as np
from sim_kitting.fullstack.onboard_replay import camera_frame
from sim_kitting.fullstack.onboard_vision import OnboardVision
from sim_kitting.fullstack.nissan_parts import register_nissan_parts
from sim_kitting.fullstack.physics_flange import dots
from sim_kitting.fullstack.onboard_part import HUES
from itertools import combinations,product
register_nissan_parts()
study=Path(__file__).resolve().parent
def check(folder):
    src=folder/'sensors'; x=json.loads((src/'exposures.json').read_text()); frame=camera_frame(src,x[-1]);rgb,depth=frame.rgb,frame.depth
    with np.load(folder/'robot-bus.npz') as bus:
        i=np.flatnonzero(np.isclose(bus['head'],frame.timestamp,rtol=0,atol=1e-6))[-1]
        joints=bus['position'][i]
    m=mujoco.MjModel.from_xml_path(str(folder/'robot-calibration.xml'));d=mujoco.MjData(m)
    d.qpos[m.jnt_qposadr[m.actuator_trnid[:,0]]]=joints
    mujoco.mj_kinematics(m,d);mujoco.mj_comPos(m,d);mujoco.mj_camlight(m,d)
    cam=d.cam('g1_head_rgb');R=cam.xmat.reshape(3,3);xyz=cam.xpos
    tcp=d.site('grasp_center').xpos.copy();sensor_tcp=R.T@(tcp-xyz)
    k=frame.intrinsics();hsv=cv2.cvtColor(rgb,cv2.COLOR_RGB2HSV);template=dots('back_door_finisher'); bins=[[] for _ in range(4)]
    for mark,hue in enumerate(HUES[:4]):
        diff=np.abs(hsv[:,:,0].astype(int)-hue);mask=((np.minimum(diff,180-diff)<=10)&(hsv[:,:,1]>55)&(hsv[:,:,2]>30)).astype('uint8')
        n,labels,stats,_=cv2.connectedComponentsWithStats(mask)
        for id,(_,_,w,h,area) in enumerate(stats[1:],1):
            if area<3 or w>32 or h>32: continue
            yy,xx=np.where(labels==id);z=depth[yy,xx]; v=np.isfinite(z)
            if v.sum()<3:continue
            uv=np.stack((xx[v],yy[v]),1);zz=z[v];pts=np.column_stack(((uv-k[:2,2])/k[[0,1],[0,1]]*zz[:,None],zz))*[1,-1,-1]
            pos=np.median(pts,axis=0);pos+=.0022*pos/np.linalg.norm(pos)
            if np.linalg.norm(pos-sensor_tcp)<.14:bins[mark].append(pos)
    fits=[]
    for group in combinations(range(4),3):
        ref=template[list(group)]
        for match in product(*(bins[g] for g in group)):
            pts=np.asarray(match);U,D,V=np.linalg.svd((ref-ref.mean(0)).T@(pts-pts.mean(0)));rr=V.T@np.diag([1.,1.,np.linalg.det(V.T@U.T)])@U.T
            center=pts.mean(0)-rr@ref.mean(0);err=np.linalg.norm(ref@rr.T+center-pts,axis=1)
            fits.append(dict(marks=list(group),max_residual_mm=round(float(err.max()*1000),3),center_to_hand_mm=round(float(np.linalg.norm(center-sensor_tcp)*1000),2), origin_cam=center.tolist(),rotation_cam=rr.tolist()))
    fits.sort(key=lambda f:f['max_residual_mm'])
    return dict(exposure_time_s=frame.timestamp, raw_rgb_sha256=x[-1]['rgb_sha256'],marks_near_hand=[len(b) for b in bins], best=fits[:4])
result={Path(f).name:check(Path(f)) for f in sys.argv[1:]}
print(json.dumps(result))
(study/'visible-features.json').write_text(json.dumps(result,indent=2)+'\n')
