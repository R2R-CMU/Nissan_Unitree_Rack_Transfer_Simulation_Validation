"""Offline camera-planning render. Proposed torso views do not count as physical trials."""
import itertools,json,sys
from pathlib import Path
import mujoco
import numpy as np
from sim_kitting.fullstack.onboard_top_empty import HeadSerial,depth_survey
from sim_kitting.fullstack.onboard_vision import OnboardImager,surveyed_tag_corners
from sim_kitting.fullstack.onboard_score import target_point
from sim_kitting.fullstack.compact_cell import YAW
from sim_kitting.fullstack.physics import rz

study=Path(__file__).resolve().parent;source=Path(sys.argv[1])
m=mujoco.MjModel.from_xml_path(str(source/'scene.xml'));d=mujoco.MjData(m)
with np.load(study.parent/'support_check/trajectory.npz') as tr: stock=tr['qpos'][-2].copy()
ids=[int(m.joint(n).qposadr[0]) for n in ('waist_yaw_joint','waist_pitch_joint')]
target,rot=target_point(m,m.body('part_09').id,8,'upper_hatch_finisher')
direction=rz(YAW['target']) @ np.array([-1.,0.,0.])
reader=HeadSerial(); survey=surveyed_tag_corners();imager=OnboardImager(m,'head-rgbd')
cases=[]
for shift,back,yaw,pitch in itertools.product((0.,-.12,.12),(0.,.10,.18,.24),(-.55,-.35,-.18,0.,.18),(-.12,.0,.16,.30)):
    d.time=.1*(1+len(cases));d.qpos[:]=stock; d.qpos[:3]+=back*direction+rz(YAW['target'])@np.array([0.,shift,0.]);d.qpos[ids]=[yaw,pitch];mujoco.mj_forward(m,d)
    frame=imager.capture(d,'head');eye=depth_survey(frame,survey,reader.reader.detector)
    _,codes,_=reader.reader.detector.detectMarkers(frame.rgb)
    visible=set() if codes is None else set(map(int,codes.flat))
    value=reader.locate(frame,*eye,'upper_hatch_finisher','part_09',target,rot) if eye is not None else None
    row=dict(lateral_m=shift,back_m=back,yaw_rad=yaw,pitch_rad=pitch,rack_visible=eye is not None,
             part_tags=sorted(visible&{440,441,444}),registered=value is not None)
    if value is not None:
        pos,R=value
        row.update(error_mm=round(1000*np.linalg.norm(target-pos),2),
                   angle_error_deg=round(np.degrees(np.arccos(np.clip((np.trace(rot.T@R)-1)/2,-1,1))),2),
                   physical_hand_gap_mm=round(1000*np.linalg.norm(d.site('grasp_center').xpos-d.xpos[m.body('part_09').id]),1))
    cases.append(row)
imager.close()
(study/'vantage-screen.json').write_text(json.dumps(cases,indent=2)+'\n')
print([r for r in cases if r.get('error_mm',100)<45 and r.get('angle_error_deg',90)<=20 and r['physical_hand_gap_mm']>130][:8])
