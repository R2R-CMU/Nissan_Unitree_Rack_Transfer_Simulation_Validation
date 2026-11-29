"""Scoring only. Compare apparent pad fit with the free part at the same timestamp."""
from pathlib import Path
import json
import sys

import mujoco
import numpy as np

folder, audit, output = map(Path, sys.argv[1:])
m=mujoco.MjModel.from_xml_path(str(folder/'scene.xml'))
d=mujoco.MjData(m)
face=m.geom('part_09_grasp_face').id
thumb=m.geom('pad_thumb').id
read=json.loads(audit.read_text())
with np.load(folder/'trajectory.npz') as tr:
    q=tr['qpos']; t=tr['time']; phase=tr['phase']; order=tr['order_index']
df=((order==1)&np.isin(phase,['enter','reach','close','retry_open','retry_backout','lift','extract']))
ids=np.flatnonzero(df)
parts={}
rows=[]
for i in ids:
    d.qpos[:]=q[i];mujoco.mj_forward(m,d)
    rotation=d.geom_xmat[face].reshape(3,3)
    center=d.geom_xpos[face].copy()
    initial=parts.setdefault('initial',center)
    displacement=(center-initial)*1000
    local=1000*(d.geom_xpos[thumb]-center) @ rotation
    gap=1000*mujoco.mj_geomDistance(m,d,thumb,face,1,None)
    rows.append(dict(i=int(i),t=float(t[i]),phase=str(phase[i]),translation_mm=displacement.tolist(),
                     thumb_in_part_frame_mm=local.tolist(),thumb_face_gap_mm=float(gap)))
summaries={}
for name in dict.fromkeys(x['phase'] for x in rows):
    group=[x for x in rows if x['phase']==name]
    distances=[x['thumb_face_gap_mm'] for x in group]
    summaries[name]=dict(samples=len(group),min_thumb_gap_mm=round(min(distances),1),median_thumb_gap_mm=round(float(np.median(distances)),1),
                         max_part_displacement_from_start_of_entry_mm=round(max(np.linalg.norm(x['translation_mm']) for x in group),1),
                         final_part_displacement_from_start_of_entry_mm=np.round(group[-1]['translation_mm'],1).tolist())
gates=[]
for r in read['samples']:
    if not r['trusted']:continue
    row=min(rows,key=lambda x:abs(x['t']-r['t']))
    assert abs(row['t']-r['t'])<.001
    capture_i=int(np.argmin(np.abs(t-(r['t']-r['age_s']))))
    d.qpos[:]=q[capture_i];mujoco.mj_forward(m,d)
    old_pose=d.geom_xpos[face].copy(),d.geom_xmat[face].reshape(3,3).copy()
    d.qpos[:]=q[row['i']];mujoco.mj_forward(m,d)
    moved=1000*np.linalg.norm(d.geom_xpos[face]-old_pose[0])
    rot=old_pose[1].T@d.geom_xmat[face].reshape(3,3)
    angle=np.degrees(np.arccos(np.clip((np.trace(rot)-1.)/2,-1.,1.)))
    gates.append(dict(time_s=r['t'],observed_age_s=r['age_s'],
                      part_motion_since_last_observation_mm=round(float(moved),1),
                      part_rotation_since_last_observation_deg=round(float(angle),1),
                      true_thumb_gap_mm=round(row['thumb_face_gap_mm'],1),
                      observed_thumb_center_in_part_mm=r['thumb_mm'],true_thumb_center_in_part_mm=np.round(row['thumb_in_part_frame_mm'],1).tolist()))
output.write_text(json.dumps(dict(run=folder.name,phases=summaries,on_acceptance=gates),indent=2)+'\n')
print(folder.name,{k:v['min_thumb_gap_mm'] for k,v in summaries.items()},gates)
