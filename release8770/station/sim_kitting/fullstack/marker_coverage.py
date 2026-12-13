"""A/B-test elevated dock markers against a recorded camera-loss trajectory.

The body poses and all original rack geometry are identical in both replays.
The second condition adds four surveyed marker boards behind the rack face.
"""
import argparse
import json
from pathlib import Path
import xml.etree.ElementTree as ET
import cv2
import mujoco
import numpy as np
from . import navigation as n
from .blender_model import recorded_model

EXTRA=n.UPPER_TAG_CENTERS

def reserve_tags():
    for k in EXTRA:
        img=cv2.aruco.generateImageMarker(n.TAG_FAMILY,k,192)
        cv2.imwrite(str(n.TAG_DIR/f'dock_tag_{k}.png'),np.pad(img,24,constant_values=255))

def add_upper(root):
    world=root.find('worldbody');asset=root.find('asset')
    for tag,center in EXTRA.items():
        name=f'dock_tag_{tag}'
        ET.SubElement(asset,'texture',name=name,type='2d',file=str(n.TAG_DIR/(name+'.png')))
        ET.SubElement(asset,'material',name=name,texture=name,emission='.3',specular='0')
        ET.SubElement(world,'geom',type='plane',name=name,pos=n.nums(center),size='.05 .05 .001',
                      xyaxes='0 -1 0 0 0 1',material=name,contype='0',conaffinity='0',group='2')
        ET.SubElement(world,'geom',name=name+'_post',pos=n.nums(center+[.009,0,-.104]),
                      type='box',size='.006 .008 .105',rgba='.45 .46 .46 1',contype='0',conaffinity='0',group='2')

def sample(mode,scene,trace):
    root=ET.parse(scene).getroot()
    if mode=='upper':
        add_upper(root)
    import tempfile
    with tempfile.NamedTemporaryFile(suffix='.xml') as f:
        f.write(ET.tostring(root));f.flush();m=recorded_model(f.name)
    d=mujoco.MjData(m);cam=n.DockNavigator(m,d)
    rows=[]
    last=-1.;worst=0.;good=0
    try:
        for i,t in enumerate(trace['time']):
            if t-last < .14-1e-5:continue
            last=float(t);d.qpos[:]=trace['qpos'][i];mujoco.mj_forward(m,d)
            imu=np.empty(9);mujoco.mju_quat2Mat(imu,d.sensor('nav_attitude').data)
            cam.renderer.update_scene(d,camera='dock_rgb')
            image=cam.renderer.render();obs,ids=n.detect_pose(image,cam.detector,imu.reshape(3,3))
            if obs is not None:
                good+=1;prev=float(t)
            elif not rows:
                prev=float(t)
            worst=max(worst,float(t)-prev)
            rows.append({'time':round(float(t),3),'phase':str(trace['phase'][i]),'fix':obs is not None,'ids':ids,
                         'error_m':round(float(np.linalg.norm(obs[:2]-d.qpos[:2])),4) if obs is not None else None})
    finally:
        cam.close()
    return {'valid_frames':good,'frames':len(rows),'longest_time_without_fix_s':round(worst,3),'frames_by_time':rows}

def main():
    p=argparse.ArgumentParser();p.add_argument('run',type=Path)
    p.add_argument('--out',type=Path,default=Path(__file__).with_name('results')/'marker-visibility.json')
    a=p.parse_args();reserve_tags()
    with np.load(a.run/'trajectory.npz',allow_pickle=False) as trace:
        results={mode:sample(mode,a.run/'scene.xml',trace) for mode in ('baseline','upper')}
    for key,r in results.items(): print(key,r['valid_frames'],r['frames'],r['longest_time_without_fix_s'])
    a.out.write_text(json.dumps({'scope':'Fixed trajectory replay of an actual camera-loss order on RTX 5090. Optical A/B on identical body poses.','conditions':results},indent=2)+'\n')

if __name__=='__main__':main()
