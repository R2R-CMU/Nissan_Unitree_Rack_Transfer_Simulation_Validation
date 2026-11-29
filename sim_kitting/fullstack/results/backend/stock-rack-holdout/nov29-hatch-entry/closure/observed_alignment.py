"""Compare the proposed observable trigger with offline contacts on the two prior traces."""
from pathlib import Path
import json
import math
import sys

import mujoco
import numpy as np

study=Path(__file__).resolve().parent
runs=Path(sys.argv[1]); results=[]
for seed in json.loads((study/'protocol.json').read_text())['seeds']:
    folder=runs/f'stock-hatch-level-bk-{seed}-head-rgbd-shipment'
    signals=json.loads((study.parent/f'reach-signal-{seed}.json').read_text())['samples']
    model=mujoco.MjModel.from_xml_path(str(folder/'scene.xml')); data=mujoco.MjData(model)
    with np.load(folder/'trajectory.npz') as tr:
        times=tr['time'];q=tr['qpos']
    windows=[]
    for r in signals:
        if r['phase']!='reach' or r['age']>1.:continue
        thumb=r['pads']['thumb'];opp=min([r['pads']['index'],r['pads']['middle']],key=lambda p:math.hypot(p[0],p[2]))
        mid=(np.array(thumb)+opp)*.5
        if not (.016<thumb[1]<.088 and -.11<opp[1]<-.016 and max(abs(thumb[0]),abs(opp[0]))<.046
                and max(abs(thumb[2]),abs(opp[2]))<.055 and abs(mid[0])<.025 and abs(mid[1])<.036 and abs(mid[2])<.043):continue
        i=int(np.argmin(abs(times-r['t'])));assert abs(times[i]-r['t'])<1e-5
        data.qpos[:]=q[i];mujoco.mj_forward(model,data);fingers=set()
        for c in data.contact:
            if c.dist>.0005:continue
            a,b=(model.body(model.geom_bodyid[g]).name for g in c.geom)
            if a=='part_09':a,b=b,a
            if b!='part_09':continue
            if a.startswith('right_hand_thumb'):fingers.add('thumb')
            if a.startswith(('right_hand_index','right_hand_middle')):fingers.add('opposing')
        windows.append(dict(time_s=r['t'],age_of_last_target_observation_s=r['age'],ground_truth_opposed=len(fingers)==2))
    results.append(dict(seed=seed,observable_gate_ticks=len(windows),offline_two_sided_contact_on_gate=sum(r['ground_truth_opposed'] for r in windows),windows=windows))
(study/'observed-alignment.json').write_text(json.dumps(results,indent=2)+'\n')
print([(r['seed'],r['observable_gate_ticks'],r['offline_two_sided_contact_on_gate']) for r in results])
