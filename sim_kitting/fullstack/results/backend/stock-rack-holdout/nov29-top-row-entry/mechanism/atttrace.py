"""Replay a run and compare the controller's attitude estimate (pitch/roll of the pelvis) with plant truth (diagnostic)."""
import sys,math
from pathlib import Path
import numpy as np
from sim_kitting.fullstack import onboard_replay as R, onboard_recovery
f=Path(sys.argv[1]); step=float(sys.argv[2]) if len(sys.argv)>2 else 10.; tr=np.load(f/'trajectory.npz',allow_pickle=True); T=tr['time']
def rp(q):
    w,x,y,z=q; Rm=np.array([[1-2*(y*y+z*z),2*(x*y-w*z),2*(x*z+w*y)],[2*(x*y+w*z),1-2*(x*x+z*z),2*(y*z-w*x)],[2*(x*z-w*y),2*(y*z+w*x),1-2*(x*x+y*y)]])
    # body-frame gravity direction: pitch (about body y, + = leaning forward), roll
    g=Rm.T@np.array([0,0,-1.]); return math.degrees(math.atan2(-g[0],-g[2])), math.degrees(math.atan2(g[1],-g[2]))
rows=[]; nxt=[0.]
upd=onboard_recovery.InspectionPolicy.update
def patched(self,sample,frames):
    out=upd(self,sample,frames)
    if sample.time>=nxt[0]:
        nxt[0]+=step; i=min(int(np.searchsorted(T,sample.time)),len(T)-1)
        ep,er=rp(self.data.qpos[3:7]); tp,trl=rp(tr['qpos'][i][3:7])
        rows.append('AT t %6.1f %-16s pitch est %5.1f true %5.1f (err %5.1f) | roll est %5.1f true %5.1f (err %5.1f)'%(sample.time,self.phase[:16],ep,tp,ep-tp,er,trl,er-trl))
    return out
onboard_recovery.InspectionPolicy.update=patched
R.dark_camera_check=lambda *a,**k:{}
try: R.replay(f)
except Exception as e: print('AT replay error',e)
print('\n'.join(rows))
