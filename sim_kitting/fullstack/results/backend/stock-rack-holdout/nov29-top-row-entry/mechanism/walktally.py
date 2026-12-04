"""Tally harness runs of a cohort: robot left the cell, peak smoothed pelvis speed, peak tilt, parts seated."""
import sys,glob,json,os
import numpy as np
R='/home/r2r/.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard/'
for co in sys.argv[1:]:
    rows=[]
    for f in sorted(glob.glob(R+f'stock-{co}-walk-*-shipment')):
        if not os.path.exists(f+'/onboard-score.json'): continue
        s=json.load(open(f+'/onboard-score.json')); tr=np.load(f+'/trajectory.npz',allow_pickle=True); q=tr['qpos']; t=tr['time']
        v=np.r_[0,np.linalg.norm(np.diff(q[:,:2],axis=0),axis=1)/np.maximum(np.diff(t),1e-6)]; vs=np.convolve(v,np.ones(25)/25,'same')
        x,y=q[:,4],q[:,5]; tilt=np.degrees(np.arccos(np.clip(1-2*(x*x+y*y),-1,1)))
        away=bool(q[-1,0]<-1.6 or q[-1,0]>1.2 or q[-1,1]<-1.6 or q[-1,1]>3.2 or q[-1,2]<.6 or q[:,0].min()<-1.7)
        rows.append((away,float(vs.max()),float(tilt.max()),s['attempted'],s['accepted'],s['sim_seconds'],s['stop'][:30]))
    if not rows: print(co,'no runs'); continue
    a=np.array([r[:6] for r in rows],float)
    print('%s: n=%d left the cell %d | peak speed median %.2f, max %.2f, runs over 0.5 m/s: %d | peak tilt median %.0f max %.0f | attempted %d seated %d | sim s median %.0f'%(co,len(a),int(a[:,0].sum()),np.median(a[:,1]),a[:,1].max(),int((a[:,1]>.5).sum()),np.median(a[:,2]),a[:,2].max(),int(a[:,3].sum()),int(a[:,4].sum()),np.median(a[:,5])))
    import collections; print('   stops',dict(collections.Counter(r[6] for r in rows)))
