"""Test physical marker placement and pixel-only range finding on recorded G1 poses."""
import argparse
import json
from pathlib import Path
from tempfile import TemporaryDirectory

import cv2
import mujoco
import numpy as np

from .blender_model import recorded_model
from .compact_cell import cell, world
from .nissan_parts import register_nissan_parts
from .onboard_vision import (CameraFrame, OnboardImager, OnboardVision, prepare_onboard_scene,
                            surveyed_tag_corners)


def evaluate(trial, output):
    register_nissan_parts()
    with TemporaryDirectory() as tmp:
        xml = Path(tmp)/'with_printed_tags.xml'
        xml.write_text(prepare_onboard_scene((trial/'scene.xml').read_text()))
        model=recorded_model(xml)
    raw=mujoco.MjData(model)
    fk=mujoco.MjData(model)
    data=np.load(trial/'trajectory.npz')
    summary=json.loads((trial/'summary.json').read_text())
    assignment=summary['orders'][0]
    imager=OnboardImager(model, 'head-wrist-rgbd')
    detector=OnboardVision()
    rows=[]
    # The truth and trajectory stay in the test harness. FK sees only joint angles.
    hinge=np.flatnonzero(model.jnt_type==mujoco.mjtJoint.mjJNT_HINGE)
    encoders=model.jnt_qposadr[hinge]
    root=model.body('pelvis').id
    survey=surveyed_tag_corners()
    frames=np.unique(np.r_[np.arange(0,len(data['time']),50),len(data['time'])-1]).astype(int)
    try:
        for i in frames:
            t=float(data['time'][i]);raw.qpos[:]=data['qpos'][i];raw.time=t;mujoco.mj_forward(model,raw)
            fk.qpos[:7]=[0,0,0,1,0,0,0]
            fk.qpos[encoders]=raw.qpos[encoders]
            mujoco.mj_forward(model,fk)
            head=imager.capture(raw,'head')
            h=model.camera(head.name).id
            imu=np.empty(9);mujoco.mju_quat2Mat(imu,raw.sensor('nav_attitude').data)
            xyz,tags=detector.localize(head,fk.cam_xpos[h],fk.cam_xmat[h].reshape(3,3),survey,imu.reshape(3,3))
            row=dict(t_s=round(t,3),phase=str(data['phase'][i]),tags=tags,base_error_mm=None)
            if xyz is not None:
                attitude=detector.last_world_from_base
                row['base_error_mm']=round(float(np.linalg.norm(xyz-raw.xpos[root])*1000),2)
                base_yaw=np.arctan2(attitude[1,0],attitude[0,0])
                true_yaw=np.arctan2(raw.xmat[root,3],raw.xmat[root,0])
                row['yaw_error_deg']=round(float(np.rad2deg(np.arctan2(np.sin(base_yaw-true_yaw),np.cos(base_yaw-true_yaw)))),2)
                row['reprojection_px']=round(detector.last_reprojection_px,3)
                if row['phase'] in ('walk_to_source','reach_pre','enter','reach','close'):
                    for view,mode in (('head','rgb'),('head','rgbd'),('wrist','rgbd')):
                        frame=imager.capture(raw,view)
                        cam=model.camera(frame.name).id
                        if mode=='rgb':
                            frame=CameraFrame(frame.rgb,None,frame.fovy,frame.name)
                        prior=world('source',cell('source',assignment['source'])+[0,0,.045])
                        obs=detector.locate_part(frame,xyz+attitude@fk.cam_xpos[cam],
                            attitude@fk.cam_xmat[cam].reshape(3,3),assignment['family'],prior,np.eye(3))
                        row[view+'_'+mode+'_part_error_mm']=None
                        if obs is not None:
                            # Scoring body pose enters only after estimator returns a result.
                            actual=raw.body(assignment['unit']).xpos
                            row[view+'_'+mode+'_part_error_mm']=round(float(np.linalg.norm(obs[0]-actual)*1000),2)
            if i==frames[0]:
                cv2.imwrite(str(output/(trial.name+'-head.jpg')),cv2.cvtColor(head.rgb,cv2.COLOR_RGB2BGR))
            rows.append(row)
    finally:
        imager.close()
    (output/(trial.name+'.json')).write_text(json.dumps(rows,indent=2)+'\n')
    fixes=[r['base_error_mm'] for r in rows if r['base_error_mm'] is not None]
    return dict(case=trial.name,head_fixes=len(fixes),sampled=len(rows),median_base_error_mm=np.median(fixes) if fixes else None,
                max_base_error_mm=max(fixes) if fixes else None)

if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output',type=Path)
    parser.add_argument('trial',type=Path,nargs='+')
    args=parser.parse_args();args.output.mkdir(exist_ok=True,parents=True)
    for trial in args.trial: print(json.dumps(evaluate(trial,args.output)),flush=True)
