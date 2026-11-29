"""Blind encoder-only screen against each previously saved motor bus, then attach its scorer outcome."""
from pathlib import Path
import sys,json
import numpy as np
import mujoco
from onboard_grip_loss import GripLoadMonitor

path=Path(__file__).resolve().parent
orders=json.loads((path.parent/'nov29-all-cell-tag-comparison/protocol.json').read_text())['orders']
root=Path.home()/'.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard'
out=[]
for o in orders:
    for cohort in ('stock-pilot-am','stock-tags94-ba'):
        name=f"{cohort}-{o['seed']}-head-rgbd-s{o['source']:02d}"
        f=root/name; result=json.loads((f/'onboard-score.json').read_text()); m=mujoco.MjModel.from_xml_path(str(f/'robot-calibration.xml'))
        ids=[m.actuator('right_hand_'+joint+'_joint').id for joint in ('thumb_0','thumb_1','thumb_2','index_0','index_1','middle_0','middle_1')]
        guard=GripLoadMonitor();log=None;samples=[]
        with np.load(f/'robot-bus.npz') as src:
            t,ph,q,cmd=(src[k] for k in ('time','phase','position','command'))
        previous='localize'
        for i,stamp in enumerate(t):
            current=q[i,ids]; event=guard.observe(stamp,previous,current)
            if event and log is None: log=dict(t=round(stamp,3),phase=previous,**event)
            if i>0 and int(stamp)!=int(t[i-1]) and previous in guard.holding and o['destination'] in (8,13,14):
                gap=np.sign(guard.closed_command)*(guard.closed_command-current)
                samples.append(dict(t=round(stamp,2),phase=previous,thumb_rad=round(max(gap[1:3]),4),fingers_rad=round(max(gap[3:]),4)))
            guard.closed_command=cmd[i,ids]; previous=ph[i]
        score=result['by_order'][0]
        out.append(dict(run=name,source=o['source'],destination=o['destination'],placed=score['accepted'],
                        drop=score['drop'],help=score['operator_intervention'],stop=result['stop'],original_s=result['sim_seconds'],
                        triggered=log,samples=samples))
(path/'archived-screen.json').write_text(json.dumps(out,indent=2)+'\n')
print([(r['run'],r['triggered']) for r in out if r['triggered']])
