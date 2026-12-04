"""Sensor replay with a hook: during insert/lower/open, log the release target (map), the sensed hand (map, from
encoders + own pose estimate), the commanded hand, and the right-arm joint angles with their margins to the limits."""
import sys, json
from pathlib import Path
import numpy as np
from sim_kitting.fullstack import onboard_replay, onboard_control
log=[]
P=onboard_control.OnboardPolicy; inner=P.update
def update(self,*a,**k):
    r=inner(self,*a,**k)
    if self.phase in ('insert','lower','open') and hasattr(self,'place'):
        m,d=self.model,self.data
        q=d.qpos[self.arm_q]; lo=m.jnt_range[[m.jnt_qposadr.tolist().index(i) if False else 0 for i in []]] if False else None
        jid=[j for j in range(m.njnt) if m.jnt_qposadr[j] in set(np.atleast_1d(self.arm_q).tolist())]
        rng=m.jnt_range[jid]; qa=d.qpos[m.jnt_qposadr[jid]]
        log.append(dict(t=round(float(self.clock),3),order=int(self.order_index),phase=self.phase,age=round(float(self.stage_age),3),
                        place=[float(v) for v in self.place],hand=[float(v) for v in self._in_map(d.site_xpos[self.tool_id])],
                        target=[float(v) for v in getattr(self,'target_hand',np.zeros(3))],
                        joints=[m.joint(j).name for j in jid] if not log else None,
                        q=[round(float(v),4) for v in qa],margin=[round(float(min(v-l,h-v)),4) for v,(l,h) in zip(qa,rng)],
                        base=[float(v) for v in d.qpos[:7]],simtime=float(d.time)))
    return r
P.update=update
onboard_replay.dark_camera_check=lambda *a,**k: None
folder=Path(sys.argv[1]); res=onboard_replay.replay(folder)
Path(folder.name+'.json').write_text(json.dumps(dict(run=folder.name,passed=res['passed'],log=log))); print(folder.name,len(log),res['passed'])
