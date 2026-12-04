"""Carry phase duration (s) per S11 pilot lane, seeds 411-422, from trajectory phase labels. Scorer-side."""
import numpy as np,sys,statistics as st
R='/home/r2r/.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard/'
for c in sys.argv[1:]:
    v=[]
    for s in range(411,423):
        t=np.load(R+f'stock-{c}-s11lane-{s}-head-wrist-rgbd-lane/trajectory.npz',allow_pickle=True)
        ph=np.array([str(x) for x in t['phase']]); tm=t['time'][ph=='carry']
        if len(tm): v.append(tm[-1]-tm[0])
    print(c,'carry duration median %.1f s (n=%d, range %.1f..%.1f)'%(st.median(v),len(v),min(v),max(v)))
