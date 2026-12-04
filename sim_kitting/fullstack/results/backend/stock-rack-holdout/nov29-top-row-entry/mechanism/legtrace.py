"""Replay a run and log every call of the walker (_leg) per control tick with the request it was given (diagnostic)."""
import sys
from pathlib import Path
import numpy as np
from sim_kitting.fullstack import onboard_replay as R, onboard_recovery, onboard_control, physics
f=Path(sys.argv[1]); t0,t1=float(sys.argv[2]),float(sys.argv[3]); calls=[]; rows=[]; hist={}
for cls in (physics.RackJob,onboard_control.OnboardPolicy,onboard_recovery.InspectionPolicy):
    if '_leg' in cls.__dict__:
        inner=cls.__dict__['_leg']
        def wrap(self,speed,_inner=inner):
            calls.append(np.array(speed,float).copy()); return _inner(self,speed)
        setattr(cls,'_leg',wrap)
upd=onboard_recovery.InspectionPolicy.update
def patched(self,sample,frames):
    calls.clear(); out=upd(self,sample,frames); n=len(calls); hist[n]=hist.get(n,0)+1
    if t0<=sample.time<=t1 and int(round(sample.time*50))%10==0:
        rows.append('LG t %.2f %-16s walker calls %d: %s | policy cmd at end %s'%(sample.time,self.phase[:16],n,[np.round(c,2).tolist() for c in calls],np.round(self.cmd,2).tolist()))
    return out
onboard_recovery.InspectionPolicy.update=patched
R.dark_camera_check=lambda *a,**k:{}
try: R.replay(f)
except Exception as e: print('LG replay error',e)
print('\n'.join(rows)); print('LG calls-per-tick histogram over the run:',hist)
