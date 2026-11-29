"""Find physical contacts during the middle-row carry. Input never enters the policy."""
from pathlib import Path
import json
import mujoco
import numpy as np
from score import physical_clearance
from run import study,runner,cfg

case=cfg['cases'][1];folder=runner.run_folder(cfg['candidate'],case)
m=mujoco.MjModel.from_xml_path(str(folder/'scene.xml'));d=mujoco.MjData(m);body=m.body('part_07').id
trace=[]
with np.load(folder/'trajectory.npz') as data:
    for t,q,phase in zip(data['time'],data['qpos'],data['phase']):
        if phase!='carry' or (trace and float(t)-trace[0]['t']>6.): continue
        d.qpos[:]=q;mujoco.mj_kinematics(m,d);mujoco.mj_comPos(m,d);mujoco.mj_collision(m,d)
        evidence=physical_clearance(m,d,body)
        xy=d.xpos[body]
        angles=d.body('pelvis').xmat.reshape(3,3)
        evidence.update(t=round(float(t),3),part_xyz_m=list(map(float,xy)),pelvis_heading_deg=round(float(np.rad2deg(np.arctan2(angles[1,0],angles[0,0]))),2))
        trace.append(evidence)
first_floor=next((v for v in trace if v['floor']),None); assert first_floor
before=[v for v in trace if v['t']<=first_floor['t']]
source_contacts=[v for v in before if v['source_contacts']]
last_opposed=next((v for v in reversed(before) if v['opposed']),None)
first_distant=next((v for v in before if v['palm_distance_mm']>=120),None)
out=dict(run=folder.name,first=trace[0],last_opposed_before_floor=last_opposed,first_120mm_from_hand=first_distant,first_floor=first_floor,
         source_contacts_before_floor=[v for v in source_contacts if v['t']<(last_opposed or first_floor)['t']],timeline=trace)
(study/'carry-contact-evidence.json').write_text(json.dumps(out,indent=2)+'\n')
print({k:v for k,v in out.items() if k not in ('source_contacts_before_floor','timeline')})
print('Source contact frames before loss',len(out['source_contacts_before_floor']))
