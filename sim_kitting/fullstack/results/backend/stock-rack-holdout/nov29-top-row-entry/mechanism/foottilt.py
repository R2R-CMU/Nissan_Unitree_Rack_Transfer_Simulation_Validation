import sys,json,glob
import numpy as np, mujoco
R='/home/r2r/.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard/'
f=sorted(glob.glob(R+'stock-opentop-fi-[0-9]*-shipment'))[0]
tr=np.load(f+'/trajectory.npz',allow_pickle=True); q=tr['qpos']; ph=np.array([str(v) for v in tr['phase']])
m=mujoco.MjModel.from_xml_path(f+'/scene.xml'); d=mujoco.MjData(m); L=m.body('left_ankle_roll_link').id; Rr=m.body('right_ankle_roll_link').id
for group,phases in (('hand work at a rack',('insert','lower','open','reach','close','lift')),('walking',('carry','walk_to_source','return_to_aisle'))):
    idx=np.where(np.isin(ph,phases))[0][::7]; low=[];high=[];best=[];dz=[]
    for i in idx:
        d.qpos[:]=q[i]; mujoco.mj_kinematics(m,d)
        z=[d.xpos[L][2],d.xpos[Rr][2]]; t=[np.degrees(np.arccos(np.clip(d.xmat[b].reshape(3,3)[2,2],-1,1))) for b in (L,Rr)]
        k=int(np.argmin(z)); low.append(t[k]); high.append(t[1-k]); best.append(min(t)); dz.append(abs(z[0]-z[1])*1000)
    low=np.array(low); print('%-20s n=%d | lowest foot tilt from flat: median %.2f deg, 75th %.2f, 90th %.2f, 99th %.2f | other foot median %.2f | feet height difference median %.1f mm'%(group,len(idx),np.median(low),*np.percentile(low,[75,90,99]),np.median(high),np.median(dz)))
