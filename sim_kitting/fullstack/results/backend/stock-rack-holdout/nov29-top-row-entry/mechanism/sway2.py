"""Scorer-side: hand and pelvis lateral excursion during insert (first 3.6 s), for run folders matching a glob."""
import json,sys,glob,os,collections
import numpy as np, mujoco
from sim_kitting.fullstack.compact_cell import YAW
from sim_kitting.fullstack.physics import rz
A=rz(YAW['target']); R='/home/r2r/.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard/'
g=collections.defaultdict(list)
for f in sorted(glob.glob(R+sys.argv[1])):
    if not os.path.exists(f+'/onboard-score.json'): continue
    s=json.load(open(f+'/onboard-score.json')); o=s['by_order'][0]
    tr=np.load(f+'/trajectory.npz',allow_pickle=True); ph=np.array([str(v) for v in tr['phase']]); idx=np.flatnonzero(ph=='insert')
    row=(o['destination']-1)//5; g['runs',row].append(int(bool(s['accepted'])))
    if len(idx)<60: continue
    idx=idx[:180]; m=mujoco.MjModel.from_xml_path(f+'/scene.xml'); d=mujoco.MjData(m); tool=m.site('grasp_center').id; pel=m.body('pelvis').id; P=[];Hh=[]
    for i in idx:
        d.qpos[:]=tr['qpos'][i]; mujoco.mj_kinematics(m,d); P.append(A.T@d.xpos[pel]); Hh.append(A.T@d.site_xpos[tool])
    P=1000*np.array(P); Hh=1000*np.array(Hh); t=np.arange(len(idx)); det=lambda v: v-np.polyval(np.polyfit(t,v,2),t)
    g['m',row].append((np.ptp(det(P[:,1])),np.ptp(det(Hh[:,1])),np.ptp(det(Hh[:,2])),np.corrcoef(det(P[:,1]),det(Hh[:,1]))[0,1]))
for row in (0,1,2):
    if ('runs',row) not in g: continue
    a=np.array(g['m',row]) if g['m',row] else np.zeros((0,4))
    print('dest row %d: runs %d seated %d | with insert n=%d: pelvis lateral p-p median %.0f, hand lateral p-p median %.0f (all: %s), hand z p-p %.0f, corr %.2f'%(row,len(g['runs',row]),sum(g['runs',row]),len(a),*(np.median(a,0)[[0,1]] if len(a) else (0,0)),sorted(np.round(a[:,1]).astype(int).tolist()) if len(a) else [],np.median(a[:,2]) if len(a) else 0,np.median(a[:,3]) if len(a) else 0))
