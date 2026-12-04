"""Walking phases (walk_to_source, carry, return_to_aisle), 16 adopted orders: per phase, time with base planar speed
< 0.05 m/s (standing/stepping in place), 0.05-0.15, > 0.15 m/s; mean speed while moving; path length per visit; and the
time spent within 0.3 m of the phase's final position (docking). True base velocity, scorer-side."""
import json,numpy as np,collections
R='/home/r2r/.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard/'
d=json.load(open('/home/r2r/.local/share/reel-to-real/exam-2026-validation/sim_kitting/fullstack/results/backend/stock-rack-holdout/dec03-s11-pillar-drag/mechanism/gh-where.json'))
A=collections.defaultdict(lambda: collections.Counter())
for run in sorted({r['run'] for r in d}):
    t=np.load(R+run+'/trajectory.npz',allow_pickle=True); tm=t['time']; ph=np.array([str(v) for v in t['phase']]); oi=t['order_index']; q=t['qpos']; v=t['qvel']
    dt=np.diff(tm,append=tm[-1]); sp=np.linalg.norm(v[:,:2],axis=1)
    for p in ('walk_to_source','carry','return_to_aisle'):
        for n in set(oi.tolist()):
            s=np.where((oi==n)&(ph==p))[0]
            if len(s)<2: continue
            a=A[p]; a['visits']+=1; a['t']+=dt[s].sum()
            a['slow']+=dt[s][sp[s]<.05].sum(); a['mid']+=dt[s][(sp[s]>=.05)&(sp[s]<.15)].sum(); a['fast']+=dt[s][sp[s]>=.15].sum()
            a['path']+=np.linalg.norm(np.diff(q[s,:2],axis=0),axis=1).sum()
            end=q[s[-1],:2]; near=np.linalg.norm(q[s,:2]-end,axis=1)<.3; a['dock']+=dt[s][near].sum()
            a['straight']+=np.linalg.norm(q[s[-1],:2]-q[s[0],:2])
for p,a in A.items():
    n=a['visits']
    print('%-16s visits %3d | %.1f s each | standing/in place %.1f s, slow %.1f s, moving >0.15 m/s %.1f s | path %.2f m (start-end %.2f m) | mean speed %.2f m/s | last 0.3 m: %.1f s'%(
        p,n,a['t']/n,a['slow']/n,a['mid']/n,a['fast']/n,a['path']/n,a['straight']/n,a['path']/a['t'],a['dock']/n))
