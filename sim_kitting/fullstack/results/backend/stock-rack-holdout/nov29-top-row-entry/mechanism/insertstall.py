"""Replay a recorded run from its sensors only and log, during insertion, the controller's own view: sensed hand
minus the commanded hand target (map frame), the base's walk request and the docking error. Diagnosis only."""
import sys,json
from pathlib import Path
import numpy as np
from sim_kitting.fullstack import onboard_replay, onboard_control
rows=[]
P=onboard_control.OnboardPolicy; inner=P.update
def update(self,sample,frames):
    out=inner(self,sample,frames)
    if self.phase in ('insert','lower') and hasattr(self,'place') and hasattr(self,'target_hand'):
        hand=self._in_map(self.data.site_xpos[self.tool_id])
        rows.append((self.clock,self.phase,*(hand-np.asarray(self.target_hand)),*(hand-np.asarray(self.place)),*np.asarray(self.cmd,float)))
    return out
P.update=update
onboard_replay.dark_camera_check=lambda *a,**k: None
folder=Path(sys.argv[1]); onboard_replay.replay(folder)
r=np.array([[x for x in row if not isinstance(x,str)] for row in rows]); ph=[row[1] for row in rows]
if not len(r): print(folder.name,'no insert'); raise SystemExit
t0=r[0,0]
print(folder.name.split('pilot-')[1], 'insert+lower lasted %.1f s'%(r[-1,0]-t0))
for T in (1,2,3,3.6,5,6.9):
    i=np.searchsorted(r[:,0],t0+T)
    if i>=len(r): break
    e=r[i,1:4]*1000; pl=r[i,4:7]*1000; c=r[i,7:10]
    print('  t=%.1fs %-6s hand-minus-commanded [%4.0f %4.0f %4.0f] mm (norm %3.0f) | hand-minus-place [%5.0f %4.0f %4.0f] mm | walk request [%.2f %.2f %.2f]'%(T,ph[i],*e,np.linalg.norm(e),*pl,*c))
