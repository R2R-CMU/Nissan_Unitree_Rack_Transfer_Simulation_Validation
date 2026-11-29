"""Scorer-only, 10 Hz probe of finger contact and arrival at the assigned rack."""
from collections import Counter
from pathlib import Path
import json
import sys

import mujoco
import numpy as np
from sim_kitting.fullstack.compact_cell import local
from sim_kitting.fullstack.onboard_score import target_point

folder,out=map(Path,sys.argv[1:])
score=json.loads((folder/'onboard-score.json').read_text());order=score['by_order'][0]
m=mujoco.MjModel.from_xml_path(str(folder/'scene.xml'));d=mujoco.MjData(m)
body=m.body(f"part_{order['source']:02d}").id;prefix=f"target_cell{order['destination']:02d}_"
goal,_=target_point(m,body,order['destination']-1,order['family'])
with np.load(folder/'trajectory.npz') as tr:
    times=tr['time'];qpos=tr['qpos'];phases=tr['phase']
names=[m.geom(i).name for i in range(m.ngeom)];bones=[m.body(m.geom_bodyid[i]).name for i in range(m.ngeom)]
best=None; rack_hits=Counter(); dest_touch=Counter(); first_support=None; phases_count=Counter()
sample_indices=list(range(0,len(times),5))
if sample_indices[-1]!=len(times)-1: sample_indices.append(len(times)-1)
for i in sample_indices:
    d.qpos[:]=qpos[i];mujoco.mj_kinematics(m,d);mujoco.mj_comPos(m,d);mujoco.mj_collision(m,d)
    stamp=round(float(times[i]),3);phase=str(phases[i]);phases_count.update([phase])
    touch=set();fingers=set()
    pairs=d.contact.geom[:d.ncon];delta=d.contact.dist[:d.ncon];selected=m.geom_bodyid[pairs]==body
    valid=selected.any(axis=1)&(delta<=.0005)
    other=np.where(selected[valid,0],pairs[valid,1],pairs[valid,0])
    for j in other:
        g=names[j];b=bones[j]
        if b.startswith('right_hand_'):fingers.add(b.split('_')[2])
        if g.startswith('target_'):touch.add(g)
    rack_hits.update(touch)
    requested={g for g in touch if g.startswith(prefix)}
    dest_touch.update(requested)
    support=sorted(g for g in requested if any(tok in g for tok in ('shelf','saddle','dunnage')))
    if support and first_support is None:first_support={'t':stamp,'phase':phase,'surfaces':support}
    if 'thumb' in fingers and fingers&{'index','middle'} and phase in ('carry','orient_payload','preinsert','insert','lower','open','withdraw','verify_placement'):
        delta_pos=d.body(body).xpos-goal;dist=float(np.linalg.norm(delta_pos))
        if best is None or dist<best['distance_m']:
            part=local('target',d.body(body).xpos);seat=local('target',goal)
            best={'t':stamp,'phase':phase,'distance_m':dist,'rack_xyz_offset_mm':(1000*(part-seat)).round(2).tolist()}
result={'run':folder.name,'source':order['source'],'destination':order['destination'],'phases_at_10Hz':dict(phases_count),
        'closest_while_opposed_after_pickup':best,'first_assigned_support_contact':first_support,
        'any_target_rack_surface_samples':dict(rack_hits),'requested_surfaces_samples':dict(dest_touch),
        'observed_samples':len(sample_indices),'sample_hz':10,'positive_contact_tolerance_m':.0005,
        'scope':'Offline independent physical probe; contacts at 10 Hz are sampled and never supplied to control. Touching a support does not itself imply seating.'}
out.write_text(json.dumps(result,indent=2)+'\n')
