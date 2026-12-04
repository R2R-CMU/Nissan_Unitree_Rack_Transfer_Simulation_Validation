"""Sensor replay with a hook: the controller's own walking trim (velocity_integral, filtered_v), leg request and
dock error in reach_pre, for each part of a recorded order. Diagnosis; writes nothing to the run folder."""
import sys,json
from pathlib import Path
import numpy as np
from sim_kitting.fullstack import onboard_replay, onboard_control
log=[]
P=onboard_control.OnboardPolicy; inner=P.update
def update(self,*a,**k):
    r=inner(self,*a,**k)
    if self.phase in ('carry','orient_payload','preinsert','insert','lower','open') and int(round(self.clock/.02))%10==0:
        nav=self.nav; route=getattr(nav,'route',[])
        log.append(dict(order=int(self.order_index),phase=self.phase,age=round(float(self.stage_age),2),vi=[round(float(v),4) for v in self.velocity_integral],fv=[round(float(v),4) for v in self.filtered_v],cmd=[round(float(v),4) for v in self.cmd],at_goal=bool(nav.at_goal),reloc=int(getattr(nav,'relocalizations',0)),route=len(route),since_fix=round(float(self.clock-nav.last_fix),2),path=round(float(getattr(self,'path_since_fix',-1)),3),valid=bool(nav.valid),pose=[round(float(v),4) for v in nav.pose],goal=[round(float(v),4) for v in (route[-1] if len(route) else [float('nan')]*2)][:2]))
    return r
P.update=update
onboard_replay.dark_camera_check=lambda *a,**k: None
folder=Path(sys.argv[1]); r=onboard_replay.replay(folder)
Path('trimf/'+folder.name+'.json').write_text(json.dumps(dict(run=folder.name,passed=r['passed'],log=log))); print(folder.name,len(log),r['passed'])
