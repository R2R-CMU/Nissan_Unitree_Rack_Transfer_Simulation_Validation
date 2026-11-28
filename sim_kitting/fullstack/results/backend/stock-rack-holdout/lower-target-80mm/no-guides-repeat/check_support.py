"""Offline surface-contact scoring. These observations never enter the controller."""
from pathlib import Path
import json
import numpy as np,mujoco
from sim_kitting.fullstack.onboard_score import target_point
from sim_kitting.fullstack.compact_cell import local
from sim_kitting.fullstack.nissan_parts import register_nissan_parts
register_nissan_parts()
root=Path(__file__).resolve().parent;dpath=root/'physical-record'
m=mujoco.MjModel.from_xml_path(str(dpath/'scene.xml'));d=mujoco.MjData(m);tr=np.load(dpath/'trajectory.npz')
body=m.body('part_03').id;tgt,rot=target_point(m,body,2,'upper_hatch_finisher')
phase=tr['phase'];start=float(tr['sim_time'][0]);opening=int(np.flatnonzero(phase=='open')[0]);window=[]
for j in range(opening-8,min(len(phase),opening+80)):
    d.qpos[:]=tr['qpos'][j];mujoco.mj_kinematics(m,d);mujoco.mj_comPos(m,d);mujoco.mj_collision(m,d)
    overlaps=[]
    for q in d.contact:
        if q.dist>=0:continue
        a,b=q.geom
        if m.geom_bodyid[a]==body:other=b;sign=1.
        elif m.geom_bodyid[b]==body:other=a;sign=-1.
        else:continue
        geom=m.geom(other).name;idx=m.body(int(m.geom_bodyid[other])).name
        if idx=='target_cart' or idx.startswith('right_hand') or geom=='floor':
            overlaps.append(dict(geom=geom,body=idx,point=local('target',q.pos).round(4).tolist(),normal_z=round(float(q.frame[2])*sign,3)))
    R=d.xmat[body].reshape(3,3);dx=1000*(local('target',d.xpos[body])-local('target',tgt))
    window.append(dict(sim_t=round(float(tr['sim_time'][j]),3),video_t=round(float(tr['time'][j]),3),
        phase=str(phase[j]),body_offset_in_rack_mm=dx.round(1).tolist(),rotation_error_deg=round(float(np.degrees(np.arccos(np.clip((np.trace(rot.T@R)-1)/2,-1,1)))),2),
        receiving_surfaces=sorted({x['geom'] for x in overlaps if x['body']=='target_cart'}),robot_contacts=sorted({x['body'] for x in overlaps if x['body'].startswith('right_hand')}), contacts=overlaps))
(root/'release-support.json').write_text(json.dumps(dict(scope='Offline physical scoring, original shelf height, removed D03 inner rails',timeline=window),separators=(',',':')))
for idx in [8,9,13,20,30,40,51,56,65,78]:
 if idx>=len(window):continue
 print({k:v for k,v in window[idx].items() if k!='contacts'})
