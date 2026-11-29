"""Locate the first failure after S09 entry using offline rigid contacts."""
from collections import Counter
import json
from pathlib import Path
import sys

import mujoco
import numpy as np

folder,output=map(Path,sys.argv[1:])
m=mujoco.MjModel.from_xml_path(str(folder/'scene.xml'));d=mujoco.MjData(m)
links=[m.body(b).name for b in m.geom_bodyid];geoms=[m.geom(i).name for i in range(m.ngeom)]
with np.load(folder/'trajectory.npz') as raw:
    t,st,q,phase=[raw[key] for key in ('time','order_index','qpos','phase')]
result={}
for ph in dict.fromkeys(phase[st==1]):
    ids=np.flatnonzero((st==1)&(phase==ph))
    if ph in ('walk_to_source','reach_pre'):continue
    stats=Counter();top=Counter()
    for i in ids:
        d.qpos[:]=q[i];mujoco.mj_forward(m,d);touch=set();hand_rack=set()
        for c in d.contact:
            if c.dist>.0005:continue
            a,b=map(int,c.geom)
            if not links[a].startswith('right_'):a,b=b,a
            link=links[a]
            if link.startswith('right_') and geoms[b].startswith('source_cell'):hand_rack.add((link,geoms[b]))
            if not link.startswith('right_hand') or links[b]!='part_09':continue
            if 'thumb' in link:touch.add('thumb')
            if 'index' in link or 'middle' in link:touch.add('opposing')
        for key in touch:stats[key]+=1
        if len(touch)==2:stats['opposed']+=1
        top.update(hand_rack)
    result[str(ph)]=dict(frames=len(ids),from_s=float(t[ids[0]]),to_s=float(t[ids[-1]]),
                         thumb_on_target=stats['thumb'],index_or_middle_on_target=stats['opposing'],
                         opposed_on_target=stats['opposed'],most_frequent_rack_contacts=[(a,b,n) for (a,b),n in top.most_common(4)])
output.write_text(json.dumps(result,indent=2)+'\n')
