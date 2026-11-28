"""Reconstruct post-carry part contacts from stored MuJoCo joint states (no integration)."""
import json
from pathlib import Path
import sys
import mujoco
import numpy as np
from sim_kitting.fullstack.compact_cell import YAW
from sim_kitting.fullstack.physics import rz
from sim_kitting.fullstack.onboard_score import target_point

def inspect(folder):
    tr = np.load(folder/'trajectory.npz')
    score=json.loads((folder/'onboard-score.json').read_text())
    row=score['by_order'][0]
    m=mujoco.MjModel.from_xml_path(str(folder/'scene.xml'))
    d=mujoco.MjData(m)
    body=m.body(f"part_{row['source']:02d}").id
    goal,desired=target_point(m,body,row['destination']-1,row['family'])
    events=score['provenance']['vision']['events']
    phases={e['phase']:e['t'] for e in events if 'phase' in e}
    now={}
    intervals=[]
    snapshots=[]
    carried=phases.get('carry')
    ask=sorted(set(v for v in [phases.get('preinsert'),phases.get('insert'),phases.get('lower'),phases.get('open'),phases.get('withdraw')] if v is not None))
    if 'open' in phases:
        ask=sorted(ask+[phases['open']+t for t in (.1,.25,.45,.65)])
    for index,sec in enumerate(tr['time']):
        if carried is None or sec<carried:continue
        d.qpos[:]=tr['qpos'][index]
        mujoco.mj_kinematics(m,d);mujoco.mj_comPos(m,d);mujoco.mj_collision(m,d)
        parts=set()
        dots=set()
        for c in d.contact[:d.ncon]:
            if c.dist>=0:continue
            for part,other in (c.geom,c.geom[::-1]):
                if m.geom_bodyid[part]!=body:continue
                name=m.geom(other).name or ''
                who=m.body(m.geom_bodyid[other]).name
                if name=='floor' or name.startswith('target_'):
                    parts.add(name)
                elif who.startswith('right_hand_'):
                    parts.add('finger:'+who.split('_')[2])
                elif who=='right_wrist_yaw_link':
                    parts.add('right_wrist')
        for key in tuple(now):
            if key not in parts:intervals.append([key,now.pop(key),round(float(tr['time'][index-1]),3)])
        for key in parts:now.setdefault(key,round(float(sec),3))
        while ask and abs(float(sec)-ask[0])<.021:
            ask.pop(0)
            diff=rz(-YAW['target'])@(d.xpos[body]-goal)
            orientation=np.rad2deg(np.arccos(np.clip((np.trace(desired.T@d.xmat[body].reshape(3,3))-1)/2,-1,1)))
            snapshots.append(dict(time=round(float(sec),3),phase=str(tr['phase'][index]),inward_side_height_error_mm=np.round(diff*1000,1).tolist(),angle_error_deg=round(float(orientation),1),contact=sorted(parts)))
    for k,t in now.items():intervals.append([k,t,round(float(tr['time'][-1]),3)])
    return dict(run=folder.name,phase_times=phases,physical_samples=snapshots,part_contact_windows=sorted(intervals,key=lambda r:r[1:]),sample_period_ms=20)

if __name__=='__main__':
    folder=Path(sys.argv[1])
    print(json.dumps(inspect(folder),indent=2))
