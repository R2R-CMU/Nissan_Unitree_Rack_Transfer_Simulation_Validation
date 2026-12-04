"""Replay a run from its sensors only and log, at each hand-open, the controller's own hand position in its map and
its pelvis estimate; compare with the true hand and pelvis from the recorded trajectory (scorer-side). Diagnosis only."""
import sys,json
from pathlib import Path
import numpy as np, mujoco
from sim_kitting.fullstack import onboard_replay, onboard_control
from sim_kitting.fullstack.compact_cell import world
log=[]
P=onboard_control.OnboardPolicy; inner=P._goto
def goto(self,phase):
    if phase=='open' and hasattr(self,'place'):
        hand=self._in_map(self.data.site_xpos[self.tool_id]); st=self.nav.active_station
        log.append(dict(t=float(self.clock),order=int(self.order_index),hand_world=np.asarray(world(st,hand)).tolist(),hand_map=hand.tolist(),place_map=np.asarray(self.place).tolist(),pelvis_z_est=float(self.pose_estimate[2]),pelvis_native_z=float(self.data.qpos[2]),quat=self.data.qpos[3:7].tolist()))
    return inner(self,phase)
P._goto=goto
onboard_replay.dark_camera_check=lambda *a,**k: None
folder=Path(sys.argv[1]); onboard_replay.replay(folder)
tr=np.load(folder/'trajectory.npz',allow_pickle=True); q=tr['qpos']; t=tr['time']
m=mujoco.MjModel.from_xml_path(str(folder/'scene.xml')); d=mujoco.MjData(m); s=m.site('grasp_center').id
sc=json.load(open(folder/'onboard-score.json')); out=[]
for e in log:
    i=min(len(t)-1,int(np.searchsorted(t,e['t']))); d.qpos[:]=q[i]; mujoco.mj_forward(m,d); o=sc['by_order'][e['order']]
    err=(np.array(e['hand_world'])-d.site_xpos[s])*1000
    Re=np.empty(9); mujoco.mju_quat2Mat(Re,np.array(e['quat'])); Rt=np.empty(9); mujoco.mju_quat2Mat(Rt,q[i,3:7].copy()); Re=Re.reshape(3,3); Rt=Rt.reshape(3,3)
    # tilt of the estimated body z-axis relative to the true one, expressed in the true body frame (deg): [about body x = roll, about body y = pitch]
    ze=Rt.T@Re[:,2]; tilt=[float(np.degrees(np.arctan2(-ze[1],ze[2]))),float(np.degrees(np.arctan2(ze[0],ze[2])))]
    out.append(dict(fam=o['family'][:9],dst=o['destination'],kind='seated' if o['accepted'] else 'dropped' if o['drop'] else 'tilted' if o['in_assigned_pocket'] else 'other',err=np.round(err,1).tolist(),att_err=[round(v,2) for v in tilt],pelvis_z_err=round((e['pelvis_z_est']-q[i,2])*1000,1),place_z_minus_hand=round((e['hand_map'][2]-e['place_map'][2])*1000,1)))
Path(sys.argv[2],folder.name+'.json').write_text(json.dumps(out)); print(folder.name,len(out))
