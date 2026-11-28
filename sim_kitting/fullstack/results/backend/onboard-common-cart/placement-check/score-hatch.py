"""Inspect true head, hand contacts and rack contacts only after a trial has finished."""
from pathlib import Path
import json, argparse, numpy as np, mujoco
from sim_kitting.fullstack.onboard_score import target_point
from sim_kitting.fullstack.free_wrist_turn import rotation_error

p=argparse.ArgumentParser();p.add_argument('folder',type=Path);p.add_argument('result',type=Path);a=p.parse_args()
tr=np.load(a.folder/'trajectory.npz');m=mujoco.MjModel.from_xml_path(str(a.folder/'scene.xml'));d=mujoco.MjData(m)
order=1;recipe=json.loads((a.folder/'work-order.json').read_text())['orders'][order]
unit=recipe.get('serial',recipe.get('unit'));family=recipe['family'];slot=recipe['target'];bid=m.body(unit).id;des,rot=target_point(m,bid,slot,family)
selected=np.nonzero((tr['phase']=='open') & (tr['order_index']==order))[0];ti=tr['time'][selected[0]]
rows=[]
for dt in [-3.0,-2,-1.5,-1.0,-.5,-.2,-.04,.04,.16,.26,.36,.48,.62,.85,1.2,1.5,2.,3.]:
    idx=selected[0]+int(np.round(dt/.02));d.qpos[:]=tr['qpos'][idx];mujoco.mj_forward(m,d)
    delta=(d.xpos[bid]-des)*1000; angle=np.degrees(np.linalg.norm(rotation_error(d.xmat[bid].reshape(3,3),rot)))
    contacts=[]
    for i,(g,k) in enumerate(d.contact.geom[:d.ncon]):
        if m.geom_bodyid[g]==bid: other=k
        elif m.geom_bodyid[k]==bid: other=g
        else:continue
        if d.contact.dist[i]>=.0005:continue
        name=m.geom(other).name;body=m.body(m.geom_bodyid[other]).name
        name=name if ('cell' in name or 'floor' in name) else body
        contacts.append(name)
    rows.append(dict(t=round(float(tr['time'][idx]),3),time_from_open_s=dt,phase=str(tr['phase'][idx]),error_xyz_mm=delta.round(1).tolist(),angular_error_deg=round(float(angle),1),physical_contacts=sorted(set(contacts))))
a.result.write_text(json.dumps(dict(run=a.folder.name,unit=unit,pocket=slot+1,open_s=float(ti),role='Score-only analysis of completed physics. None of these hidden positions or contacts is passed into the controller.',samples=rows),indent=2)+'\n')
