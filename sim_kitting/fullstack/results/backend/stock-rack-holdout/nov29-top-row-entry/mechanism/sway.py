"""Scorer-side: true pelvis motion and tilt during hand-work phases. Diagnostic only."""
import sys,json,glob
from pathlib import Path
import numpy as np
P=('reach','close','lift','lower','open','verify_placement')
for pat in sys.argv[1:]:
    acc={p:[] for p in P}; n=0
    for f in sorted(glob.glob(pat)):
        if not Path(f+'/trajectory.npz').exists(): continue
        tr=np.load(f+'/trajectory.npz'); ph=tr['phase']; q=tr['qpos']; v=tr['qvel']; n+=1
        for p in P:
            i=np.flatnonzero(ph==p)
            if len(i)>5:
                xy=q[i,:2]; acc[p].append((1000*np.sqrt(((xy-xy.mean(0))**2).sum(1).mean()), 1000*np.abs(v[i,:2]).max(), 1000*(q[i,2].max()-q[i,2].min())))
    print(pat.split('onboard/')[-1],'runs',n)
    for p in P:
        if acc[p]: a=np.array(acc[p]); print(f'   {p:17s} n={len(a):2d} pelvis xy RMS about mean {np.median(a[:,0]):5.1f} mm (max {a[:,0].max():5.1f}) | peak pelvis speed {np.median(a[:,1]):5.0f} mm/s | height excursion {np.median(a[:,2]):4.1f} mm')
