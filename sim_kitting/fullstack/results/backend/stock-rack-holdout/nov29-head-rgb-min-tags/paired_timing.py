"""Post-run check of whether physical realizations diverged before the floor map affected the controller."""
from pathlib import Path
import json
import numpy as np
p=Path(__file__).resolve().parent;plan=json.loads((p/'protocol.json').read_text());same=json.loads((p/'same-input-survey-removal.json').read_text())
runs=Path.home()/'.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard'
rows=[]
for c,x in zip(plan['cases'],same['cases']):
    pair=[runs/f"{plan[k]}-{c['seed']}-head-rgb-s{c['source']:02d}" for k in ('control','candidate')]
    if not all((r/'onboard-score.json').exists() for r in pair):continue
    row={'seed':c['seed'],'recorded_stream_map_first_changed_s':x.get('first_changed_time')}
    for src,key,threshold,name in [('robot-bus.npz','position',1e-3,'first_joint_difference_over_1_mrad_s'),('robot-bus.npz','command',1e-3,'first_target_difference_over_1_mrad_s'),('trajectory.npz','qpos',1e-3,'first_base_xy_difference_over_1mm_s')]:
        arrays=[]
        for folder in pair:
            with np.load(folder/src) as d:
                values=d[key].copy();t=d['time'].copy()
            if key=='qpos':values=values[:,:2]
            arrays.append((t,values))
        n=min(len(a[0]) for a in arrays);assert np.max(np.abs(arrays[0][0][:n]-arrays[1][0][:n]))<3e-3
        delta=np.max(np.abs(arrays[0][1][:n]-arrays[1][1][:n]),axis=1);inds=np.flatnonzero(delta>threshold)
        row[name]=round(float(arrays[0][0][inds[0]]),4) if len(inds) else None
    rows.append(row)
(p/'paired-motion-timing.json').write_text(json.dumps({'method':'First motor-bus or base-state difference above 1 mrad or 1 mm on the two actual physical runs, compared with first fixed-bus controller divergence. A difference in trajectories can supply different later sensor readings. The study does not identify the source of dynamics variation.','cases':rows},indent=2)+'\n')
