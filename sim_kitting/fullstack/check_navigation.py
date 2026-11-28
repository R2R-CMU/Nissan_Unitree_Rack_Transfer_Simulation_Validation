"""Evaluate the optical measurement and map independently of locomotion."""
import json
from pathlib import Path
import cv2
import mujoco
import numpy as np
from .navigation import DockNavigator, RackMap, detect_pose
from .physics import RackJob


def run(out):
    job=RackJob(use_navigation=False)
    m,d=job.model,job.data
    nav=DockNavigator(m,d)
    points=[]
    for x,y,yaw,pitch in [(-.25,-.28,0,0),(-.12,.08,.10,.05),(.025,.145,-.06,0),
                           (-.30,.73,0,.04),(-.28,1.13,.04,0),(-.28,1.58,-.10,-.05),
                           (-.28,2.05,.12,0),(-.10,2.05,-.05,-.03),(.025,2.165,0,0)]:
        q=np.empty(4)
        mujoco.mju_euler2Quat(q,np.array([yaw,pitch,0.]),'zyx')
        d.qpos[:2]=[x,y]; d.qpos[3:7]=q
        mujoco.mj_forward(m,d)
        imu=np.empty(9);mujoco.mju_quat2Mat(imu,d.sensor('nav_attitude').data)
        nav.renderer.update_scene(d,camera='dock_rgb')
        frame=nav.renderer.render()
        obs,ids=detect_pose(frame,nav.detector,imu.reshape(3,3))
        err=None if obs is None else float(np.linalg.norm(obs[:2]-[x,y]))
        points.append({'xy_yaw_pitch':[x,y,yaw,pitch],'tags':ids,'position_error_m':err})
    nav.close()
    result,ids=detect_pose(np.full_like(frame,128),nav.detector,np.eye(3))
    cell=RackMap(extra_obstacles=[(-.26,.78,.22,1.16)])
    a=np.array([-.27,.1]); b=np.array([-.27,2.02])
    route=cell.plan(a,b)
    assert not cell.visible(a,b) and route and all(cell.visible(p1,p2) for p1,p2 in zip([a,*route],route))
    errors=[p['position_error_m'] for p in points if p['position_error_m'] is not None]
    report={'test':'Onboard RGB AprilTag detections at nine known reference poses. Robot pose is set only by this calibration test. Roll, pitch and cell-aligned yaw supplied by simulated IMU.',
            'camera_positions':points,'fixes':len(errors),'positions':len(points),
            'max_error_m':max(errors,default=None),'blank_frame_rejected':result is None and not ids,
            'map_test':{'blocked_straight_line':True,'all_segments_clear':True,'path_m':[a.tolist()]+[p.tolist() for p in route]}}
    Path(out).write_text(json.dumps(report,indent=2)+'\n')
    print(json.dumps(report,indent=2))


if __name__=='__main__':
    run(Path(__file__).with_name('results')/'navigation-calibration.json')
