"""Offline limit test. Keep the recorded wrist and opposing fingers fixed."""
import itertools
import json
import sys
from pathlib import Path

import mujoco
import numpy as np

folder, output=map(Path,sys.argv[1:])
model=mujoco.MjModel.from_xml_path(str(folder/'scene.xml'))
data=mujoco.MjData(model)
joints=[model.joint('right_hand_thumb_'+str(i)+'_joint').id for i in range(3)]
qadr=model.jnt_qposadr[joints]
face=model.geom('part_09_grasp_face').id
thumb=model.geom('pad_thumb').id
with np.load(folder/'trajectory.npz') as tr:
    times,qpos,st,phase=[tr[k] for k in ('time','qpos','order_index','phase')]
results=[]
for i in np.flatnonzero((st==1)&(phase=='reach'))[::5]:
    data.qpos[:]=qpos[i]
    mujoco.mj_forward(model,data)
    opp=False
    for c in data.contact:
        if c.dist>.0005:continue
        a,b=map(int,c.geom)
        an,bn=(model.body(model.geom_bodyid[k]).name for k in (a,b))
        if an=='part_09':an,bn=bn,an
        if bn=='part_09' and an.startswith(('right_hand_index_','right_hand_middle_')):
            opp=True; break
    if not opp:continue
    base=qpos[i][qadr]
    start=mujoco.mj_geomDistance(model,data,thumb,face,1,None)
    best=(start,base.copy()); positive_side=False
    low,high=model.jnt_range[joints].T
    grid=[np.unique(np.clip(b+np.radians([-30,-15,0,15,30]),lo,hi)) for b,lo,hi in zip(base,low,high)]
    for angles in itertools.product(*grid):
        data.qpos[qadr]=angles
        mujoco.mj_kinematics(model,data)
        # Require the thumb to enter from its own side of the boss.
        local=(data.geom_xpos[thumb]-data.geom_xpos[face]) @ data.geom_xmat[face].reshape(3,3)
        if local[1]<=0:continue
        positive_side=True
        gap=mujoco.mj_geomDistance(model,data,thumb,face,1,None)
        if gap<best[0]:best=(gap,np.asarray(angles))
    results.append(dict(t=round(float(times[i]),3),baseline_mm=round(1000*start,1),
                        best_mm=round(1000*best[0],1),delta_joint_deg=np.round(np.degrees(best[1]-base),1).tolist(),
                        any_on_thumb_side=positive_side))
summary=dict(frames_with_opposing_contact=len(results),tested_every_motor_ticks=5,
             best_gaps_mm=[r['best_mm'] for r in results],
             frames_reaching_contact_0_5mm=sum(r['best_mm']<=.5 for r in results))
output.write_text(json.dumps(dict(run=folder.name,summary=summary,samples=results,
                                    scope='Static geometric bound, recorded wrist and other fingers fixed. Three thumb joints independently varied over +/-30 degrees in 15 degree steps. Candidate poses have no motor dynamics or self/environment collision checks.'),indent=2)+'\n')
print(summary)
