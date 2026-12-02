"""Replay a recorded order from its sensors only (the frozen replay), and log what the controller itself believed
at the moment it opened the hand: its sensed hand position minus its place target. Diagnosis; writes nothing to
the run folder."""
import sys,json
from pathlib import Path
import numpy as np
from sim_kitting.fullstack import onboard_replay, onboard_control
log=[]
P=onboard_control.OnboardPolicy; inner=P._goto
def goto(self,phase):
    if phase in ('lower','open') and hasattr(self,'place'):
        hand=self._in_map(self.data.site_xpos[self.tool_id])
        log.append(dict(order=int(self.order_index),to=phase,err=[float(v) for v in hand-np.asarray(self.place)],lost=float(getattr(self.nav,'path_since_fix',-1))))
    return inner(self,phase)
P._goto=goto
onboard_replay.dark_camera_check=lambda *a,**k: None
folder=Path(sys.argv[1]); r=onboard_replay.replay(folder)
out=Path(sys.argv[2])/(folder.name+'.json'); out.write_text(json.dumps(dict(run=folder.name,passed=r['passed'],log=log)))
print(folder.name,len(log))
