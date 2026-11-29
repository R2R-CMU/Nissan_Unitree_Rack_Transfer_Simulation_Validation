"""Measure the D01 release in the archived trajectory. No state reaches the controller."""
import json
import sys
from pathlib import Path
import mujoco
import numpy as np

from sim_kitting.fullstack.onboard_trials import HERE

study=Path(__file__).parent
rows={}
for seed in (351510092,3142304106):
    folder=HERE/'results/onboard'/f'stock-pilot-am-{seed}-head-rgbd-s01'
    model=mujoco.MjModel.from_xml_path(str(folder/'scene.xml'))
    data=mujoco.MjData(model)
    body=model.body('part_01').id
    adr=model.jnt_qposadr[model.body_jntadr[body]]
    r=np.load(folder/'trajectory.npz');t=r['time'];q=r['qpos'];xyz=q[:,adr:adr+3]
    velocity=np.diff(xyz,axis=0)/np.diff(t)[:,None];speeds=np.linalg.norm(velocity,axis=1)
    times=[];last_opposed=None
    for k in range(len(t)):
        data.qpos[:]=q[k];mujoco.mj_kinematics(model,data);mujoco.mj_comPos(model,data);mujoco.mj_collision(model,data)
        pairs=data.contact.geom[:data.ncon];other=model.geom_bodyid[pairs]
        contacts={}
        links=set()
        for i in np.flatnonzero(((other[:,0]==body)|(other[:,1]==body))&(data.contact.dist[:data.ncon]<0)):
            g0,g1=pairs[i];own,neighbor=(g0,g1) if other[i,0]==body else (g1,g0)
            name=(model.geom(own).name or str(own))+' / '+(model.geom(neighbor).name or model.body(model.geom_bodyid[neighbor]).name)
            links.add(model.body(model.geom_bodyid[neighbor]).name)
            contacts[name]=min(contacts.get(name,0),round(float(data.contact.dist[i])*1000,2))
        names=' '.join(links)
        opposed='right_hand_thumb' in names and ('right_hand_middle' in names or 'right_hand_index' in names)
        if opposed:last_opposed=k
        times.append(dict(t=round(float(t[k]),3),xyz_m=[round(float(v),4) for v in xyz[k]],contacts_mm=contacts,opposed=opposed))
    flight=int(np.argmax(speeds[:min(len(speeds),last_opposed+5)]))
    window=range(max(0,last_opposed-6),min(len(t),last_opposed+8))
    peak=int(np.argmax(xyz[:,2]))
    rows[str(seed)]=dict(last_opposed_s=float(t[last_opposed]),last_opposed_z_m=float(xyz[last_opposed,2]),
                         initial_z_m=float(xyz[0,2]),peak_z_m=float(xyz[peak,2]),peak_z_s=float(t[peak]),
                         release_speed_m_s=float(speeds[last_opposed+1]),max_speed_near_release_m_s=float(speeds[flight]),
                         velocity_after_contact_m_s=velocity[last_opposed+1].tolist(),closest_contact_window=[times[i] for i in window])
(study/'source-extraction.json').write_text(json.dumps(rows,indent=2)+'\n')
print([(k,v['last_opposed_s'],v['release_speed_m_s'],v['peak_z_m']) for k,v in rows.items()])
