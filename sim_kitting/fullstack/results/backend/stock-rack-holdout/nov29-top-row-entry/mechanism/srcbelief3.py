"""Replay a run from its sensors only and log, when the hand closes on a part at the source rack, the controller's
own pelvis pose in the world; compare with the true pelvis pose (scorer-side). Diagnosis only."""
import sys,json
from pathlib import Path
import numpy as np, mujoco
from sim_kitting.fullstack import onboard_replay, onboard_control
from sim_kitting.fullstack.compact_cell import world, YAW
log=[]
P=onboard_control.OnboardPolicy; inner=P._goto
def goto(self,phase):
    if phase in ('close','open'):
        st=self.nav.active_station; pe=np.asarray(self.pose_estimate,float)
        log.append(dict(t=float(self.clock),order=int(self.order_index),at=phase,station=st,pelvis_world=np.asarray(world(st,pe)).tolist(),yaw_world=float(self.nav.pose[2]) if False else float(getattr(self.nav,'control_yaw_world',0.)),fixes=int(self.nav.fixes),goal_err=((np.asarray(self.nav.route[0])-np.asarray(self.nav.pose[:2])).tolist() if len(self.nav.route) else [float('nan')]*2),at_goal=bool(self.nav.at_goal),vint=np.asarray(self.velocity_integral,float).tolist(),fv=np.asarray(self.filtered_v,float).tolist(),cmd=np.asarray(self.cmd,float).tolist(),since_fix=float(self.clock-self.nav.last_fix),path_since_fix=float(getattr(self,'path_since_fix',-1))))
    return inner(self,phase)
P._goto=goto
onboard_replay.dark_camera_check=lambda *a,**k: None
folder=Path(sys.argv[1]); onboard_replay.replay(folder)
tr=np.load(folder/'trajectory.npz',allow_pickle=True); q=tr['qpos']; t=tr['time']
sc=json.load(open(folder/'onboard-score.json')); out=[]
for e in log:
    i=min(len(t)-1,int(np.searchsorted(t,e['t']))); o=sc['by_order'][e['order']]
    err=(np.array(e['pelvis_world'][:2])-q[i,:2])*1000
    # express the error in the rack frame of that station: x = into the rack, y = along the rack
    c,s=np.cos(-YAW[e['station']]),np.sin(-YAW[e['station']]); er=[c*err[0]-s*err[1], s*err[0]+c*err[1]]
    out.append(dict(vint=[round(v,3) for v in e['vint']],fv=[round(v,3) for v in e['fv']],goal_err=[round(v*1000,1) for v in e['goal_err']],at_goal=e['at_goal'],cmd=[round(v,3) for v in e['cmd']],at=e['at'],fam=o['family'][:9],src=o['source'],dst=o['destination'],pos=e['order']+1,err_into=round(er[0],1),err_along=round(er[1],1),since_fix=round(e['since_fix'],2),path=round(e['path_since_fix'],3)))
Path(sys.argv[2],folder.name+'.json').write_text(json.dumps(out)); print(folder.name,len(out))
