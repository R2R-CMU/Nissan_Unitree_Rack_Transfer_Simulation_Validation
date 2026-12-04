"""Sensor replay with a hook: every tag fix during the destination phases - raw fix position, tags used,
reprojection error, the estimate after blending. Compared offline with the recorded truth. Diagnosis only."""
import sys,json
from pathlib import Path
import numpy as np
from sim_kitting.fullstack import onboard_replay, onboard_control, onboard_vision
log=[]; last={}
V=onboard_vision.OnboardVision; vin=V.localize
def localize(self,*a,**k):
    pos,ids=vin(self,*a,**k); last['pos']=None if pos is None else [float(v) for v in pos]; last['ids']=list(ids); last['px']=None if self.last_reprojection_px is None else float(self.last_reprojection_px); return pos,ids
V.localize=localize
P=onboard_control.OnboardPolicy; inner=P.update
def update(self,*a,**k):
    last.clear(); r=inner(self,*a,**k)
    if self.phase in ('orient_payload','preinsert','insert','lower','open') and 'ids' in last:
        log.append(dict(t=round(float(self.clock),3),order=int(self.order_index),phase=self.phase,fix=last.get('pos'),ids=last.get('ids'),px=last.get('px'),used=bool(self.nav.last_fix==self.clock),est=[float(v) for v in self.nav.pose]))
    return r
P.update=update
onboard_replay.dark_camera_check=lambda *a,**k: None
folder=Path(sys.argv[1]); r=onboard_replay.replay(folder)
Path('fixq/'+folder.name+'.json').write_text(json.dumps(dict(run=folder.name,passed=r['passed'],log=log))); print(folder.name,len(log),r['passed'])
