"""Score terminal hand contact against logged CUDA solver and the recorded final poses."""
import json
from collections import Counter
from pathlib import Path
import mujoco
import numpy as np
from sim_kitting.fullstack.blender_model import recorded_model
from sim_kitting.fullstack.mounted_rgbd import rotation_error


def inspect(folder):
    report=json.loads((folder/'summary.json').read_text())
    const=report['physics']
    workpiece=report['orders'][0]['unit']
    gpu=const['physical_contact_audit']['final_contacts_per_workpiece'][workpiece]
    trace=np.load(folder/'trajectory.npz')
    model=recorded_model(folder/'scene.xml')
    data=mujoco.MjData(model)
    part=model.body(workpiece).id
    wrist=model.site('grasp_center').id
    timestamps=trace['time']
    usable=np.flatnonzero(np.r_[np.diff(timestamps)>1e-5,True])
    window=usable[timestamps[usable]>=timestamps[-1]-.701]
    q=trace['qpos'].astype(float)
    samples=[]
    for i in window:
        # Sample at the recorded pose. Re-solve contact with a differentiated
        # velocity only to distinguish loaded thumb links from fingertip proximity.
        j=i-1
        while j>=0 and timestamps[i]-timestamps[j]<=1e-5:j-=1
        data.qpos[:]=q[i]
        mujoco.mj_differentiatePos(model,data.qvel,float(timestamps[i]-timestamps[j]),q[j],q[i])
        data.ctrl[:]=trace['ctrl'][i]
        mujoco.mj_forward(model,data)
        names={};fingers=Counter();other=Counter()
        for ci,c in enumerate(data.contact):
            a,b=c.geom
            if model.geom_bodyid[a]==part:g=b
            elif model.geom_bodyid[b]==part:g=a
            else:continue
            force=np.zeros(6)
            mujoco.mj_contactForce(model,data,ci,force)
            if force[0]<.05:continue
            name=model.body(model.geom_bodyid[g]).name
            geom=model.geom(g).name
            if name.startswith('right_hand_'):
                f=name.split('_')[2]
                fingers[f]+=float(force[0])
                names[(name,geom)]=names.get((name,geom),0.)+float(force[0])
            else:other[(name,geom)]+=float(force[0])
        palm=data.site_xmat[wrist].reshape(3,3)
        samples.append(dict(t=float(timestamps[i]),body_xyz=data.xpos[part].copy(),tcp_xyz=data.site_xpos[wrist].copy(),hand_xyz=palm.T@(data.xpos[part]-data.site_xpos[wrist]),hand_rot=palm.T@data.xmat[part].reshape(3,3),force=dict(fingers),contacts=[{'link':a,'geom':b,'force':round(x,2)} for (a,b),x in names.items()],others=[{'link':a,'geom':b,'force':round(x,2)} for (a,b),x in other.items()]))
    p=samples[-1]
    drift=[np.linalg.norm(p['hand_xyz']-s['hand_xyz'])*1000 for s in samples]
    rotation=[np.rad2deg(rotation_error(p['hand_rot'],s['hand_rot'])) for s in samples]
    bilateral=lambda s:s['force'].get('thumb',0)>.05 and max(s['force'].get('middle',0),s['force'].get('index',0))>.05
    result=dict(terminal_phase=report['final_phase'],terminal_s=round(p['t'],3),gpu_terminal_loaded_pad_contact=gpu,gpu_whole_run_loaded_contacts=const['hand_contact_audit']['parts'][workpiece],replay=dict(seconds=round(p['t']-samples[0]['t'],3),samples=len(samples),samples_with_thumb_and_finger=sum(bilateral(s) for s in samples),terminal_any_link_opposed=bilateral(p),terminal_loaded_right_links=p['contacts'],terminal_loaded_other=p['others'],last_part_height_m=round(p['body_xyz'][2],4),terminal_distance_tcp_mm=round(np.linalg.norm(p['hand_xyz'])*1000,2),max_relative_to_final_displacement_mm=round(max(drift),2),max_relative_to_final_angle_deg=round(max(rotation),2),minimum_part_height_in_window_m=round(min(s['body_xyz'][2] for s in samples),4),other_contacts_seen=sorted(set(e['geom'] for s in samples for e in s['others'])),timeline=[dict(t=round(s['t'],3),digits=list(s['force']),common_grip=bilateral(s)) for s in samples]))
    (folder/'terminal-hold.json').write_text(json.dumps(result,indent=2)+'\n')
    print(folder.name,json.dumps({k:v for k,v in result['replay'].items() if k!='timeline'}))


if __name__=='__main__':
    import sys
    for folder in sys.argv[1:]:inspect(Path(folder))
