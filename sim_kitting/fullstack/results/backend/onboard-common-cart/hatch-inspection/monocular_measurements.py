"""Compare metric hand gaps from RGB PnP with independent calibrated depth on the same head images."""
from pathlib import Path
import json,sys,cv2,mujoco,numpy as np
from sim_kitting.fullstack.onboard_vision import OnboardVision,OPTICAL_FROM_GL
from sim_kitting.fullstack.onboard_labels import _faces,_face_corners
from sim_kitting.fullstack.onboard_replay import camera_frame
from sim_kitting.fullstack.onboard_rgbd_serial import _surface_pose
from sim_kitting.fullstack.nissan_parts import register_nissan_parts
register_nissan_parts();cv2.setNumThreads(1)
def alternatives(frame,q,tag,first,family,palm):
    ref=_face_corners(_faces(family)[tag-first]);center=ref.mean(0)
    _,rr,tt,ee=cv2.solvePnPGeneric(ref-center,q,frame.intrinsics(),None,flags=cv2.SOLVEPNP_IPPE)
    candidates=[]
    for r,t,e in zip(rr,tt,ee):
        rot=cv2.Rodrigues(r)[0]
        trans=t.ravel()-rot@center
        if np.any((ref@rot.T+trans)[:,2]<=.05):continue
        candidates.append(dict(gap_mm=round(1000*np.linalg.norm(OPTICAL_FROM_GL@trans-palm),2),reprojection_px=round(float(e.item()),3)))
    return candidates
def run(folder):
    recipe=json.loads((folder/'work-order.json').read_text())
    oi=next(i for i,o in enumerate(recipe['orders']) if o['serial']=='part_09');order=recipe['orders'][oi]
    m=mujoco.MjModel.from_xml_path(str(folder/'robot-calibration.xml'));d=mujoco.MjData(m);enc=m.jnt_qposadr[m.actuator_trnid[:,0]]
    bus=np.load(folder/'robot-bus.npz');tr=np.load(folder/'trajectory.npz');t=bus['time'];images=folder/'sensors'
    vision=OnboardVision();rows=[]
    for row in json.loads((images/'exposures.json').read_text()):
        i=int(np.argmin(np.abs(t-row['t'])))
        if tr['order_index'][i]!=oi or bus['phase'][i]!='preinsert' or row['camera']!='head': continue
        frame=camera_frame(images,row)
        d.qpos[enc]=bus['position'][i];d.qpos[:7]=[0,0,0,1,0,0,0];mujoco.mj_kinematics(m,d);mujoco.mj_camlight(m,d)
        head=d.cam('g1_head_rgb'); palm=head.xmat.reshape(3,3).T@(d.site('grasp_center').xpos-head.xpos)
        quads,ids,_=vision.tags.detectMarkers(frame.rgb);res=[]
        if ids is not None:
            for index,q in zip(ids.ravel(),quads):
                if not 440<=index<=444: continue
                q=q.reshape(4,2);rgb=alternatives(frame,q,index,440,order['family'],palm)
                score_depth=None
                if frame.depth is not None:
                    fit=_surface_pose(q,_face_corners(_faces(order['family'])[index-440]),frame.intrinsics(),frame.depth)
                    if fit is not None:score_depth=round(1000*np.linalg.norm(OPTICAL_FROM_GL@fit[1]-palm),2)
                res.append(dict(id=int(index),rgb_candidates=rgb,depth_gap_for_scoring_mm=score_depth))
        rows.append(dict(stamp=row['t'],faces=res))
    return dict(run=folder.name, observations=rows)
data=[run(Path(p)) for p in sys.argv[2:]]
Path(sys.argv[1]).write_text(json.dumps(data,indent=2)+'\n')
for r in data:
 print(r['run'],[(o['stamp'],(x['id'],x['rgb_candidates'],x['depth_gap_for_scoring_mm'])) for o in r['observations'] for x in o['faces'] if x['depth_gap_for_scoring_mm'] is not None])
