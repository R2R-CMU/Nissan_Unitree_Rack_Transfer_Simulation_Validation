"""Per lane run: part pose in the grasp_center frame over the order, the phase/time where it first moves >25 mm or
>20 deg relative to its close-end hold, and where that falls relative to the failure / abandon. Uses recorded
trajectories only (evaluation, not policy)."""
import sys, json, numpy as np, mujoco
from scipy.spatial.transform import Rotation as Rot
run=sys.argv[1]
m=mujoco.MjModel.from_xml_path(run+'/scene.xml'); d=mujoco.MjData(m); tr=np.load(run+'/trajectory.npz',allow_pickle=True)
q=tr['qpos']; ph=tr['phase']; t=tr['time'] if 'time' in tr else np.arange(len(q))*.004
g=m.site('grasp_center').id
# moving part = body with the largest displacement over the run
parts=[m.body(i).name for i in range(m.nbody) if m.body(i).name.startswith('part_')]
def pose(i):
    d.qpos[:]=q[i]; mujoco.mj_kinematics(m,d); return d
d.qpos[:]=q[0]; mujoco.mj_kinematics(m,d); p0={n:d.body(n).xpos.copy() for n in parts}
d.qpos[:]=q[-1]; mujoco.mj_kinematics(m,d); p1={n:d.body(n).xpos.copy() for n in parts}
part=max(parts,key=lambda n:np.linalg.norm(p1[n]-p0[n])); b=m.body(part).id
idx=np.flatnonzero(ph=='close'); 
if not len(idx): print(run.split('/')[-1][:40],'no close'); sys.exit()
ce=idx[-1]
def rel(i):
    pose(i); Rg=d.site_xmat[g].reshape(3,3); pg=d.site_xpos[g]
    return Rg.T@(d.xpos[b]-pg), Rg.T@d.xmat[b].reshape(3,3)
p_c,R_c=rel(ce)
first=None; seq=[]
step=max(1,int(.02/ (t[1]-t[0]) if len(t)>1 else 5))
for i in range(ce,len(q),step):
    p,R=rel(i); dp=1000*np.linalg.norm(p-p_c); da=np.degrees(Rot.from_matrix(R_c.T@R).magnitude())
    if not seq or seq[-1][0]!=ph[i]: seq.append([str(ph[i]),round(float(t[i]),2),round(dp,1),round(da,1)])
    else: seq[-1][2:]=[round(dp,1),round(da,1)]
    if first is None and (dp>25 or da>20): first=(str(ph[i]),round(float(t[i]),2),round(dp,1),round(da,1))
print(run.split('/')[-1][:40],part,'first>25mm/20deg:',first)
print('  phase end values (phase, t_start, dmm, ddeg):',seq)
