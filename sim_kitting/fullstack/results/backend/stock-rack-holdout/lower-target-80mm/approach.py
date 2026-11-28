"""Scorer-only check of how far each physical shipment reached in both recorded worlds."""
import json
import os
import subprocess
import sys
import time
from pathlib import Path

import mujoco
import numpy as np
from sim_kitting.fullstack.onboard_score import target_point


def trace(folder):
    score=json.loads((folder/'onboard-score.json').read_text());row=score['by_order'][0]
    trajectory=np.load(folder/'trajectory.npz')
    m=mujoco.MjModel.from_xml_path(str(folder/'scene.xml'));d=mujoco.MjData(m)
    unit=m.body(f"part_{row['source']:02}").id;goal,_=target_point(m,unit,row['destination']-1,row['family'])
    pocket=f"target_cell{row['destination']:02d}_";gid=m.geom_bodyid
    pocket_ids=np.array([(m.geom(g).name or '').startswith(pocket) for g in range(m.ngeom)])
    floor=m.geom('floor').id; events={};closest=(np.inf,0,'')
    for i,t in enumerate(trajectory['time']):
        d.qpos[:]=trajectory['qpos'][i]
        mujoco.mj_kinematics(m,d);mujoco.mj_comPos(m,d);mujoco.mj_collision(m,d)
        distance=np.linalg.norm(d.xpos[unit]-goal)*1000
        if distance<closest[0]:closest=(distance,float(t),str(trajectory['phase'][i]))
        pairs=d.contact.geom[:d.ncon][d.contact.dist[:d.ncon]<0]
        if len(pairs):
            same=gid[pairs]==unit
            other=np.r_[pairs[same[:,0],1],pairs[same[:,1],0]]
            for key,condition in [('part_on_floor',floor in other),('part_touches_assigned_pocket',pocket_ids[other].any())]:
                if condition and key not in events:events[key]=round(float(t),3)
    return dict(nearest_part_to_intended_position_mm=round(float(closest[0]),1),at_s=round(closest[1],3),phase=closest[2],**events)


if __name__=='__main__':
    if len(sys.argv)==3 and sys.argv[1]=='--trace':
        print(json.dumps(trace(Path(sys.argv[2]))));sys.exit(0)
    here=Path(__file__).resolve().parent;base=Path.home()/'.local/share/reel-to-real'
    root=here.parents[1]/'onboard';results={}
    deadline=time.monotonic()+3600
    while time.monotonic()<deadline:
        file=here/'pairs.json'
        if file.exists():
            scores=json.loads(file.read_text())
            for pair in scores['pairs']:
                for key,repo in [('original','onboard-frozen-stock-pilot-am'),('lowered','onboard-frozen-lower-ar')]:
                    slug=pair[key]['run']
                    if slug in results:continue
                    cmd=[str(base/repo/'venv/bin/python'),str(Path(__file__).resolve()),'--trace',str(root/slug)]
                    res=subprocess.run(cmd,cwd=base/repo,check=True,capture_output=True,text=True)
                    results[slug]=json.loads(res.stdout)
                    f=here/'approach-results.json';temp=f.with_suffix('.next');temp.write_text(json.dumps(results,indent=2)+'\n');temp.replace(f)
            if scores['terminal_pairs']==scores['total_scheduled']:break
        time.sleep(3)
