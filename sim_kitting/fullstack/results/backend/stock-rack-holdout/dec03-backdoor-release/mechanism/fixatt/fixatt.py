"""Sensor replay with a hook on OnboardVision.localize: for every head-camera fix, log the returned pelvis position,
the pelvis attitude the solver was given (odometry roll/pitch, held fixed), the tag ids and the camera offset.
Truth is read afterwards from trajectory.npz (scorer side)."""
import sys, json
from pathlib import Path
import numpy as np
from sim_kitting.fullstack import onboard_replay, onboard_vision, onboard_control
log=[]; state={}
V=onboard_vision.OnboardVision; inner=V.localize
def localize(self, frame, camera_offset, camera_rotation, surveyed_tags, pelvis_attitude=None):
    pos,ids=inner(self, frame, camera_offset, camera_rotation, surveyed_tags, pelvis_attitude)
    if pos is not None:
        log.append(dict(t=float(frame.timestamp), phase=state.get('phase'), order=state.get('order'), pos=[float(v) for v in pos],
                        att=None if pelvis_attitude is None else np.asarray(pelvis_attitude).round(6).tolist(),
                        ids=[int(i) for i in ids], cam=[float(v) for v in camera_offset]))
    return pos,ids
V.localize=localize
P=onboard_control.OnboardPolicy; up=P.update
def update(self,*a,**k):
    state['phase']=self.phase; state['order']=int(self.order_index); return up(self,*a,**k)
P.update=update
onboard_replay.dark_camera_check=lambda *a,**k: None
folder=Path(sys.argv[1]); r=onboard_replay.replay(folder)
Path(folder.name+'.json').write_text(json.dumps(dict(run=folder.name,passed=r['passed'],log=log))); print(folder.name,len(log),r['passed'])
