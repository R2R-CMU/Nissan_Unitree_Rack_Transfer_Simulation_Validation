"""Replay a recorded run from its sensors only and log, through pre-insertion and insertion, how far the hand's
orientation (the controller's own forward kinematics) is from the orientation it is commanding, and the resulting
displacement of the held part's origin given the controller's own belief of where the part sits in the hand.
Diagnosis only; nothing is written to the run folder."""
import sys,json
from pathlib import Path
import numpy as np
from sim_kitting.fullstack import onboard_replay, onboard_control
from sim_kitting.fullstack.physics import rz
rows=[]
P=onboard_control.OnboardPolicy; inner=P.update
def ang(A,B): return float(np.degrees(np.arccos(np.clip((np.trace(A.T@B)-1)/2,-1,1))))
def update(self,sample,frames):
    out=inner(self,sample,frames)
    if self.phase in ('orient_payload','preinsert','insert','lower') and hasattr(self,'rot') and getattr(self,'pose_anchor',None) is not None:
        F=rz(self.map_yaw)@self.data.site_xmat[self.tool_id].reshape(3,3)   # hand orientation in the map
        off=np.asarray(self.pose_anchor[0])                                  # believed part origin in the hand frame
        disp=(F-np.asarray(self.rot))@off                                    # part origin shift caused by the orientation error
        rows.append((float(self.clock),self.phase,ang(F,np.asarray(self.rot)),*(disp*1000),float(self.stage_age)))
    return out
P.update=update
onboard_replay.dark_camera_check=lambda *a,**k: None
folder=Path(sys.argv[1]); onboard_replay.replay(folder)
sc=json.load(open(folder/'onboard-score.json'))['by_order'][0]
print(folder.name.split('pilot-')[-1][-3:],'D%02d'%sc['destination'],sc['family'][:9],sc['stop'][:24])
last=None
for r in rows:
    key=(r[1],round(r[6]*2)/2)
    if r[1]!=last or abs(r[6]%1.0)<0.011:
        print('   %-14s age %4.1f s | hand orientation off its command by %5.1f deg | believed part origin displaced by [%4.0f %4.0f %4.0f] mm (map x, y, z)'%(r[1],r[6],r[2],r[3],r[4],r[5]))
    last=r[1]
