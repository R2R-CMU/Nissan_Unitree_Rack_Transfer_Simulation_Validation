"""Replay a recorded run from its sensors only and log the controller's own belief about where the held part is
in the hand each time it plans a placement, then compare with the true pose from the recorded trajectory
(scorer-side, diagnosis only; nothing is written to the run folder)."""
import sys,json
from pathlib import Path
import numpy as np, mujoco
from sim_kitting.fullstack import onboard_replay, onboard_control
log=[]
P=onboard_control.OnboardPolicy; inner=P._placement_from_observation
def hook(self,pose):
    origin,orient=pose; tool=self.data.site_xpos[self.tool_id]; F=self.data.site_xmat[self.tool_id].reshape(3,3)
    log.append(dict(t=float(self.clock),phase=self.phase,off=(F.T@(np.asarray(origin)-tool)).tolist(),rot=(F.T@np.asarray(orient)).tolist(),method=str(getattr(self.vision,'last_part_method',''))))
    return inner(self,pose)
P._placement_from_observation=hook
onboard_replay.dark_camera_check=lambda *a,**k: None
folder=Path(sys.argv[1]); onboard_replay.replay(folder)
tr=np.load(folder/'trajectory.npz',allow_pickle=True); q=tr['qpos']; t=tr['time']
m=mujoco.MjModel.from_xml_path(str(folder/'scene.xml')); d=mujoco.MjData(m); s=m.site('grasp_center').id
sc=json.load(open(folder/'onboard-score.json'))['by_order'][0]; b=m.body('part_%02d'%sc['source']).id
ang=lambda A,B: float(np.degrees(np.arccos(np.clip((np.trace(A.T@B)-1)/2,-1,1))))
out=[]
for e in log:
    i=int(np.searchsorted(t,e['t'])); i=min(i,len(t)-1); d.qpos[:]=q[i]; mujoco.mj_kinematics(m,d)
    F=d.site_xmat[s].reshape(3,3); true=F.T@(d.xpos[b]-d.site_xpos[s]); Rt=F.T@d.xmat[b].reshape(3,3)
    err=(np.array(e['off'])-true)*1000
    out.append(dict(t=round(e['t'],2),phase=e['phase'],method=e['method'],believed_mm=np.round(np.array(e['off'])*1000).tolist(),true_mm=np.round(true*1000).tolist(),err_mm=np.round(err).tolist(),err_norm=round(float(np.linalg.norm(err))),rot_err_deg=round(ang(np.array(e['rot']),Rt),1)))
print(json.dumps(dict(run=folder.name,src=sc['source'],dst=sc['destination'],fam=sc['family'][:9],stop=sc['stop'][:26],seated=bool(sc['accepted']),obs=out)))
