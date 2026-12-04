"""Replay a run and print the controller's pose estimate against plant truth over a time window (diagnostic)."""
import sys,json
from pathlib import Path
import numpy as np
from sim_kitting.fullstack import onboard_replay as R, onboard_recovery
f=Path(sys.argv[1]); t0,t1=float(sys.argv[2]),float(sys.argv[3]); tr=np.load(f/'trajectory.npz',allow_pickle=True); T=tr['time']
rows=[]
upd=onboard_recovery.InspectionPolicy.update
def patched(self,sample,frames):
    out=upd(self,sample,frames)
    if t0<=sample.time<=t1 and int(round(sample.time*50))%25==0:
        i=min(int(np.searchsorted(T,sample.time)),len(T)-1); q=tr['qpos'][i]
        rows.append('OD t %.1f %-18s est (%.2f %.2f) true (%.2f %.2f) err %.2f m | cmd %s | tags %s fixes %d path_since_fix %.2f lost %s | yaw %.0f esc %s noroute %s route %s goalkey %s'%(sample.time,self.phase[:18],*self.nav.pose[:2],*q[:2],np.linalg.norm(self.nav.pose[:2]-q[:2]),np.round(getattr(self,'cmd',np.zeros(3)),2).tolist(),sorted(self.nav.tag_ids)[:6] if getattr(self.nav,'tag_ids',None) is not None else None,self.nav.fixes,self.path_since_fix,self.nav.lost,__import__('math').degrees(self.nav.pose[2]),getattr(self.nav,'escaping',None),getattr(self.nav,'no_route',None),[__import__('numpy').round(w,2).tolist() for w in list(getattr(self.nav,'route',[]))[:3]],getattr(self.nav,'target_key',None)))
    return out
onboard_recovery.InspectionPolicy.update=patched
R.dark_camera_check=lambda *a,**k:{}
try: R.replay(f)
except Exception as e: print('OD replay error',e)
print('\n'.join(rows))
