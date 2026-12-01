"""Replay a run and print the navigator's filtered velocity and walk request around a time (diagnostic)."""
import sys
from pathlib import Path
import numpy as np
from sim_kitting.fullstack import onboard_replay as R, onboard_recovery
f=Path(sys.argv[1]); t0,t1=float(sys.argv[2]),float(sys.argv[3]); rows=[]
upd=onboard_recovery.InspectionPolicy.update
def patched(self,sample,frames):
    out=upd(self,sample,frames)
    if t0<=sample.time<=t1 and int(round(sample.time*50))%5==0:
        rows.append('VF t %.2f %-16s filtered_v %s cmd %s integral %s station %s'%(sample.time,self.phase[:16],np.round(self.filtered_v,2).tolist(),np.round(self.cmd,2).tolist(),np.round(self.velocity_integral,2).tolist(),getattr(self.nav,'active_station',None)))
    return out
onboard_recovery.InspectionPolicy.update=patched
R.dark_camera_check=lambda *a,**k:{}
try: R.replay(f)
except Exception as e: print('VF replay error',e)
print('\n'.join(rows))
