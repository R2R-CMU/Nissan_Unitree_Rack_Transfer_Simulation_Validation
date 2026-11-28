"""Read recorded head frames and robot sensors in an empty controller world at opening."""
from pathlib import Path
import sys,json
import numpy as np, mujoco
from sim_kitting.fullstack.onboard_recovery import InspectionPolicy
from sim_kitting.fullstack.onboard_trials import HERE
from sim_kitting.fullstack.onboard_top_empty import enable_top_inspection,optical_fit,depth_survey
from sim_kitting.fullstack.onboard_hatch_source import enable_source_pinch
from sim_kitting.fullstack.onboard_hatch_withdrawal import enable_hatch_withdrawal
from sim_kitting.fullstack.onboard_vision import surveyed_tag_corners,OPTICAL_FROM_GL
from sim_kitting.fullstack.onboard_labels import _faces,_face_corners
from sim_kitting.fullstack.onboard_state import MotorSample
from sim_kitting.fullstack.onboard_replay import camera_frame
from sim_kitting.fullstack.compact_cell import world,local,YAW,cell
from sim_kitting.fullstack.compact_job import placement_rotation
from sim_kitting.fullstack.physics import rz
from sim_kitting.fullstack.nissan_parts import register_nissan_parts
register_nissan_parts()
f=Path(sys.argv[1]); rec=json.loads((f/'work-order.json').read_text());bus=np.load(f/'robot-bus.npz');src=f/'sensors'
goal=cell('target',2);goal[0]+=.036;goal[2]+=.019
fam='upper_hatch_finisher'; refs={410+i:_face_corners(face) for i,face in enumerate(_faces(fam))}
tags=surveyed_tag_corners();m=mujoco.MjModel.from_xml_path(str(f/'robot-calibration.xml')); assert m.body('pelvis').id==1 and m.nq==m.nu+7
p=InspectionPolicy(m,tuple(rec['orders']),rec['gait'],HERE/'.sonic-models',rec['profile']);enable_top_inspection(p);enable_hatch_withdrawal(p,enable_source_pinch(p))
exp={(r['camera'],r['t']):r for r in json.loads((src/'exposures.json').read_text())}
rows=[]; worst=0.; good_ref=None
for i,t in enumerate(bus['time']):
    fs={k:camera_frame(src,exp[k,bus[k][i]]) for k in ('head','wrist') if bus[k][i]>=0}
    output=p.update(MotorSample(t,*(bus[k][i] for k in ('position','velocity','gyro','acceleration'))),fs)
    diff=np.max(np.abs(output-bus['command'][i]));worst=max(worst,float(diff))
    if diff>1e-7:raise ValueError((float(t),float(diff)))
    if p.phase=='open' and p.stage_age>=.15:break
    frame=fs.get('head')
    if frame is None or p.phase not in ('carry','orient_payload','preinsert','insert','lower','open'):continue
    cam=p.data.cam('g1_head_rgb');camR=cam.xmat.reshape(3,3);tcp=p.data.site('grasp_center');palm=camR.T@(tcp.xpos-cam.xpos);palmR=camR.T@tcp.xmat.reshape(3,3)
    survey=depth_survey(frame,tags,p.vision.tags);quads,ids,_=p.vision.tags.detectMarkers(frame.rgb)
    seen={} if ids is None else {int(k):q.reshape(4,2) for k,q in zip(ids.flat,quads)}
    fit=optical_fit(seen,refs,frame.depth,frame.intrinsics(),distance=(.28,3.))
    joints=p.data.qpos[p.qadr[p.fing_a]].copy()
    row=dict(t=round(float(t),3),phase=p.phase,survey=survey is not None,fixed_ids=sorted(set(seen)&set(tags)),requested_part_ids=sorted(set(seen)&set(refs)),seen_part=fit is not None,latest_operational_image=round(float(p.last_loaded_image),3) if np.isfinite(p.last_loaded_image) else None)
    if fit is not None:
        obj=OPTICAL_FROM_GL@fit[1];fullR=OPTICAL_FROM_GL@fit[0]
        if np.linalg.norm(palm-obj)<.11:
            good_ref=(float(t),palmR.T@(obj-palm),palmR.T@fullR,joints.copy())
    def metrics(name,rackcam,cam_to_obj,cam_to_R):
        tr,R=rackcam;xyz=tr+R@cam_to_obj;rel=local('target',xyz)-goal
        row[name]=dict(dx_mm=round(rel[0]*1000,1),dy_mm=round(rel[1]*1000,1),dz_mm=round(rel[2]*1000,1))
        if cam_to_R is not None:
            desired=rz(YAW['target'])@placement_rotation(fam)
            row[name]['angle_deg']=round(np.rad2deg(np.arccos(np.clip((np.trace(desired.T@R@cam_to_R)-1)/2,-1,1))),2)
    if survey is not None:
        metrics('palm',survey,palm,None)
        if fit is not None: metrics('direct_serial',survey,OPTICAL_FROM_GL@fit[1],OPTICAL_FROM_GL@fit[0])
        if p.pose_anchor is not None:
            metrics('operational_grip_anchor',survey,palm+palmR@p.pose_anchor[0],palmR@p.pose_anchor[1])
            if p.finger_reference is not None:row['operational_finger_change_rad']=round(float(max(abs(joints-p.finger_reference))),3)
        if good_ref is not None:
            stamp,off,rot,prev=good_ref
            metrics('optical_grip_anchor',survey,palm+palmR@off,palmR@rot)
            row['optical_anchor_age']=round(float(t-stamp),3)
            row['optical_finger_change_rad']=round(float(max(abs(joints-prev))),3)
    rows.append(row)
res=dict(run=f.name,worst_replay_difference=worst,rows=rows)
Path(sys.argv[2]).write_text(json.dumps(res,indent=2)+'\n')
for ph in ('carry','orient_payload','preinsert','insert','lower','open'):
    subset=[r for r in rows if r['phase']==ph];print(ph,len(subset),sum(x['survey'] for x in subset),sum(x['seen_part'] for x in subset), subset[-1] if ph in ('lower','open') and subset else '',flush=True)
