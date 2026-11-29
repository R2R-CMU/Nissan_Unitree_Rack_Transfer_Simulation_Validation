"""Post-run contacts for the newly sampled D08 validation; these labels are never replay inputs."""
import collections
import json
from pathlib import Path
import sys
import mujoco
import numpy as np
p=Path(__file__).resolve().parent
runs=Path.home()/'.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard'
plan=json.loads((p/'protocol.json').read_text())
def contacts(folder):
    model=mujoco.MjModel.from_xml_path(str(folder/'scene.xml'));data=mujoco.MjData(model)
    with np.load(folder/'trajectory.npz') as f:clock,phase,pose=[f[k].copy() for k in ('time','phase','qpos')]
    result={'run':folder.name,'phases':{str(ph):round(float(clock[np.flatnonzero(phase==ph)[0]]),3) for ph in dict.fromkeys(phase)}}
    names=[model.geom(i).name for i in range(model.ngeom)]
    selected=np.flatnonzero(phase=='insert')[::5]
    if not len(selected):return result
    state=collections.Counter(); contact_pairs=collections.Counter(); times=[]
    for idx in selected:
        data.qpos[:]=pose[idx];mujoco.mj_forward(model,data)
        touched=set();objects=set()
        for con in data.contact:
            if con.dist>.0005:continue
            a,b=map(int,con.geom); ba=model.body(model.geom_bodyid[a]).name;bb=model.body(model.geom_bodyid[b]).name
            for body,other,geom in [(ba,bb,names[b]),(bb,ba,names[a])]:
                if body=='part_08' and (geom.startswith('target_') or other.startswith('right_') or geom=='floor'):
                    touched.add(geom if not other.startswith('right_') else other)
                    objects.add('right hand/arm' if other.startswith('right_') else 'destination rack' if geom.startswith('target_') else 'floor')
                if body.startswith('right_') and geom.startswith('target_'):touched.add(body+' -> '+geom)
        contact_pairs.update(touched);state.update(objects)
        times.append({'t':round(float(clock[idx]),3),'part_xyz_m':data.body('part_08').xpos.round(4).tolist()})
    result['insertion']={'sample_frames':len(selected),'first':times[0],'last':times[-1],'part_in_contact_frames':dict(state),'most_frequent_contact_pairs':dict(contact_pairs.most_common(14))}
    return result
seed=plan['cases'][1]['seed'];rows=[contacts(runs/f"{plan[key]}-{seed}-head-rgb-s08") for key in ('control','candidate')]
(p/'fresh-insertion-contacts.json').write_text(json.dumps({'scope':'Scorer-only reconstruction at 10 Hz in insert, using 0.5 mm contact separation tolerance. Samples indicate where surfaces touched, not a unique causal diagnosis.','runs':rows},indent=2)+'\n')
