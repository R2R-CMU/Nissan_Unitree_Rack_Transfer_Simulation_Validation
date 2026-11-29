"""Independently measure the part pose around release for the D06 seated B-pillar."""
import json
from pathlib import Path
import numpy as np
import mujoco
from sim_kitting.fullstack.onboard_score import target_point
from sim_kitting.fullstack.onboard_trials import HERE

study=Path(__file__).resolve().parent
o=next(x for x in json.loads((study/'protocol.json').read_text())['orders'] if x['destination']==6)
folder=HERE/'results/onboard'/f"stock-pilot-am-{o['seed']}-head-rgbd-s{o['source']:02d}"
score=json.loads((folder/'onboard-score.json').read_text()); order=score['by_order'][0]
m=mujoco.MjModel.from_xml_path(str(folder/'scene.xml'));d=mujoco.MjData(m);unit=m.body(f"part_{o['source']:02d}").id
goal,target=target_point(m,unit,o['destination']-1,order['family'])
rows=[]
with np.load(folder/'trajectory.npz') as tr:
    for t,q,phase in zip(tr['time'],tr['qpos'],tr['phase']):
        d.qpos[:]=q;mujoco.mj_kinematics(m,d);mujoco.mj_comPos(m,d);mujoco.mj_collision(m,d)
        err=np.linalg.norm(d.xpos[unit]-goal)
        if err>.15:continue
        pairs=d.contact.geom[:d.ncon][d.contact.dist[:d.ncon]<.0005]; sides=m.geom_bodyid[pairs]==unit
        related=np.where(sides[:,0],pairs[:,1],pairs[:,0])[sides.any(axis=1)]
        hand=[m.body(m.geom_bodyid[g]).name for g in related if m.body(m.geom_bodyid[g]).name.startswith('right_hand_')]
        pocket=[m.geom(g).name for g in related if (m.geom(g).name or '').startswith('target_cell06_')]
        angle=float(np.degrees(np.arccos(np.clip((np.trace(target.T@d.xmat[unit].reshape(3,3))-1)/2,-1,1))))
        rows.append(dict(time_s=round(float(t),3),phase=str(phase),position_error_mm=round(1000*err,2),angular_error_deg=round(angle,2),touching_hand=bool(hand),touching_pocket=sorted(set(pocket))))
last_hand=max(i for i,r in enumerate(rows) if r['touching_hand'])
sample=dict(first_pocket_contact=next(r for r in rows if r['touching_pocket']),open_command=next((r for r in rows if r['phase']=='open'),None),last_hand=rows[last_hand],first_fully_released=rows[last_hand+1],final=rows[-1],best_orientation_in_last_30mm=min((r for r in rows if r['position_error_mm']<=30),key=lambda q:q['angular_error_deg']))
(study/'D06-seating.json').write_text(json.dumps(sample,indent=2)+'\n')
print(json.dumps(sample))
