"""Scorer-side diagnostic only (plant truth, never fed to the controller): how far has the held part rotated and
shifted in the hand, relative to its pose just after lift, at the start of each later phase?"""
import sys,json,math,collections
from pathlib import Path
import numpy as np, mujoco
def ang(A,B): return math.degrees(math.acos(np.clip((np.trace(A.T@B)-1)/2,-1,1)))
H=Path('/home/r2r/.local/share/reel-to-real/exam-2026-validation/sim_kitting/fullstack/results/backend/stock-rack-holdout')
RUNS=Path('/home/r2r/.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard')
res=json.load(open(H/sys.argv[1]/'results.json')); arm=sys.argv[2]
out=[]
for x in res['rows']:
    if x['arm']!=arm: continue
    f=RUNS/x['run']; tr=np.load(f/'trajectory.npz',allow_pickle=True)
    if len(out)==0: print(sorted(tr.files))
    plant=mujoco.MjModel.from_xml_path(str(f/'scene.xml')); pd=mujoco.MjData(plant)
    body=plant.body(str(tr['active_part'][0])).id; tool=plant.site('grasp_center').id
    ph=[str(v) for v in tr['phase']]
    def rel(i):
        pd.qpos[:]=tr['qpos'][i]; mujoco.mj_kinematics(plant,pd); T=pd.site_xmat[tool].reshape(3,3)
        return T.T@(pd.xpos[body]-pd.site_xpos[tool]), T.T@pd.xmat[body].reshape(3,3)
    first={}
    for i,p in enumerate(ph): first.setdefault(p,i)
    if 'extract' not in first: out.append((x,None)); continue
    o0,R0=rel(first['extract']); row={}
    for p in ('carry','orient_payload','preinsert','insert','lower','open'):
        if p in first:
            o,R=rel(first[p]); row[p]=(round(ang(R0,R),1),round(1000*float(np.linalg.norm(o-o0)),1))
    out.append((x,row))
def b(x): 
    g=x['grip_lost_phase']; s=x['final_state']
    return 'seated' if x['seated'] else 'held' if s=='held' else 'source' if (s=='source_rack' or g in ('close','lift','extract',None)) else 'insertion' if g in ('preinsert','insert') else 'rel-unseated' if g in ('lower','open','withdraw') else 'carry'
for fam in ('B-pillar','Back door','Hatch'):
    print('==',fam)
    for x,row in out:
        if x['family']!=fam: continue
        print('  S%02d>D%02d %-12s %-26s'%(x['source'],x['destination'],b(x),x['stop'][:26]),' '.join(f"{k[:6]}:{v[0]:.0f}°/{v[1]:.0f}mm" for k,v in (row or {}).items()))
