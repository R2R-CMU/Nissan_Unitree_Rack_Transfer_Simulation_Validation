"""Scorer-side/offline: the volume swept inside the destination pocket by the robot's right arm and hand and by the held
part, in pocket coordinates (x into the rack from the seat point, y lateral, z above the shelf), accumulated over recorded
runs on the 250 mm rack. Conservative: each collision geom is treated as its bounding sphere. Used to place fixed cameras."""
import sys,json,math,os
from pathlib import Path
import numpy as np, mujoco
from sim_kitting.fullstack.compact_cell import YAW, cell, world
from sim_kitting.fullstack.physics import rz
H=Path('/home/r2r/.local/share/reel-to-real/exam-2026-validation/sim_kitting/fullstack/results/backend/stock-rack-holdout')
RUNS=Path('/home/r2r/.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard')
A=rz(YAW['target']); V=.01
lo=np.array([-.12,-.115,0.]); hi=np.array([.29,.115,.245]); shape=np.ceil((hi-lo)/V).astype(int)
grid={}
plan=json.load(open(H/'nov30-rack-fit-holdout/protocol.json')); n=0
centres=lo+(np.stack(np.meshgrid(*[np.arange(s) for s in shape],indexing='ij'),-1)+.5)*V
for arm in ('rack','candidate'):
    co=plan['arms'][arm]
    for c in plan['cases']:
        f=RUNS/f"{co}-{c['seed']}-head-wrist-rgbd-s{c['source']:02d}"
        if not (f/'onboard-score.json').exists(): continue
        o=json.load(open(f/'onboard-score.json'))['by_order'][0]; tr=np.load(f/'trajectory.npz',allow_pickle=True); ph=[str(v) for v in tr['phase']]
        idx=[i for i,p in enumerate(ph) if p in ('preinsert','insert','lower','open','withdraw','verify_placement')]
        if not idx: continue
        m=mujoco.MjModel.from_xml_path(str(f/'scene.xml')); d=mujoco.MjData(m); body=m.body(str(tr['active_part'][0])).id
        geoms=[g for g in range(m.ngeom) if m.geom_contype[g]|m.geom_conaffinity[g] and (m.geom_bodyid[g]==body or any(k in m.body(m.geom_bodyid[g]).name for k in ('right_hand','right_wrist','right_elbow','right_shoulder')))]
        seat=world('target',cell('target',o['destination']-1)); g=grid.setdefault(o['family'],np.zeros(shape,bool)); n+=1
        for i in idx[::4]:
            d.qpos[:]=tr['qpos'][i]; mujoco.mj_kinematics(m,d)
            for q in geoms:
                p=A.T@(d.geom_xpos[q]-seat); r=m.geom_rbound[q]
                if np.any(p<lo-r) or np.any(p>hi+r): continue
                a=np.maximum(((p-r-lo)/V).astype(int),0); b=np.minimum(((p+r-lo)/V).astype(int)+1,shape)
                sub=centres[a[0]:b[0],a[1]:b[1],a[2]:b[2]]
                g[a[0]:b[0],a[1]:b[1],a[2]:b[2]]|=np.linalg.norm(sub-p,axis=-1)<=r
np.savez('swept.npz',lo=lo,V=V,**grid); print('runs used',n)
for fam,g in grid.items():
    print('==',fam,'occupied fraction %.2f'%g.mean())
    for z0 in (.20,.16,.12,.08):
        k=int((z0-lo[2])/V); layer=g[:,:,k:].any(2)   # anything at or above this height
        print('  swept at or above z=%.2f m: x from %s, |y| up to %s'%(z0,(np.round(lo[0]+V*np.flatnonzero(layer.any(1))[[0,-1]],2).tolist() if layer.any() else None),(np.round(np.abs(lo[1]+V*(np.flatnonzero(layer.any(0))[[0,-1]]+.5)).max(),2) if layer.any() else None)))
