"""Scorer-side: during insert, how much does the pelvis sway and how much of that reaches the hand?
Rack frame (x into rack, y lateral, z up), mm. Per run: peak-to-peak and std of pelvis and hand lateral position after
removing a linear trend, their correlation, and the same for height. From recorded plant states."""
import json,math,collections,sys
import numpy as np, mujoco
from sim_kitting.fullstack.compact_cell import YAW
from sim_kitting.fullstack.physics import rz
A=rz(YAW['target'])
H='/home/r2r/.local/share/reel-to-real/exam-2026-validation/sim_kitting/fullstack/results/backend/stock-rack-holdout/nov30-rack-fit-holdout/'
R='/home/r2r/.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard/'
p=json.load(open(H+'protocol.json')); rows=[]
for arm in ('control','rack'):
    for c in p['cases']:
        f=R+f"{p['arms'][arm]}-{c['seed']}-head-wrist-rgbd-s{c['source']:02d}"
        s=json.load(open(f+'/onboard-score.json')); o=s['by_order'][0]
        tr=np.load(f+'/trajectory.npz',allow_pickle=True); ph=np.array([str(v) for v in tr['phase']])
        idx=np.flatnonzero(ph=='insert')
        if len(idx)<60: continue
        idx=idx[:int(3.6/0.02)] if len(idx)>180 else idx
        m=mujoco.MjModel.from_xml_path(f+'/scene.xml'); d=mujoco.MjData(m); tool=m.site('grasp_center').id; pel=m.body('pelvis').id
        P=[];Hh=[]
        for i in idx:
            d.qpos[:]=tr['qpos'][i]; mujoco.mj_kinematics(m,d); P.append(A.T@d.xpos[pel]); Hh.append(A.T@d.site_xpos[tool])
        P=1000*np.array(P); Hh=1000*np.array(Hh); t=np.arange(len(idx))
        def det(v): return v-np.polyval(np.polyfit(t,v,2),t)
        py,hy,pz,hz=det(P[:,1]),det(Hh[:,1]),det(P[:,2]),det(Hh[:,2])
        rows.append((arm,o['family'][:9],(o['destination']-1)//5,bool(s['accepted']),np.ptp(py),np.ptp(hy),np.corrcoef(py,hy)[0,1],np.ptp(pz),np.ptp(hz),np.ptp(det(P[:,0])),np.ptp(det(Hh[:,0]))))
print('per group: n | pelvis lateral p-p | hand lateral p-p | corr | pelvis z p-p | hand z p-p | pelvis x p-p | hand x p-p (medians, mm)')
g=collections.defaultdict(list)
for r in rows: g[r[0],r[1],r[2]].append(r[4:]); g[r[0],'ALL','seated' if r[3] else 'not'].append(r[4:])
for k in sorted(g,key=str): 
    a=np.median(np.array(g[k]),0); print('  %-8s %-10s %-6s n=%2d | %4.0f | %4.0f | %4.2f | %4.0f | %4.0f | %4.0f | %4.0f'%(*k,len(g[k]),*a))
