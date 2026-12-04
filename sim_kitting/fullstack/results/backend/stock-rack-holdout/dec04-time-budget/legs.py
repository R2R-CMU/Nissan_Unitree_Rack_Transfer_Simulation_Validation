"""Walking legs, 16 adopted orders: per leg (walk_to_source, carry, return_to_aisle): heading change (deg, true base yaw),
share of ticks at the commanded turn cap (|ctrl yaw cmd| unknown -> use true yaw rate >= 0.20 rad/s) and planar speed;
excess time over the path covered at the leg's own cruise speed (90th percentile speed) = 'slow time'.
return_to_aisle: per-visit duration distribution."""
import json,numpy as np,collections,statistics as st
R='/home/r2r/.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard/'
d=json.load(open('/home/r2r/.local/share/reel-to-real/exam-2026-validation/sim_kitting/fullstack/results/backend/stock-rack-holdout/dec03-s11-pillar-drag/mechanism/gh-where.json'))
def yaw(qw): return np.arctan2(2*(qw[:,0]*qw[:,3]+qw[:,1]*qw[:,2]),1-2*(qw[:,2]**2+qw[:,3]**2))
A=collections.defaultdict(list)
for run in sorted({r['run'] for r in d}):
    t=np.load(R+run+'/trajectory.npz',allow_pickle=True); tm=t['time']; ph=np.array([str(v) for v in t['phase']]); oi=t['order_index']; q=t['qpos']; v=t['qvel']
    dt=np.diff(tm,append=tm[-1]); y=np.unwrap(yaw(q[:,3:7])); sp=np.linalg.norm(v[:,:2],axis=1); wr=np.abs(v[:,5])
    for p in ('walk_to_source','carry','return_to_aisle'):
        for n in set(oi.tolist()):
            s=np.where((oi==n)&(ph==p))[0]
            if len(s)<3: continue
            T=dt[s].sum(); path=np.linalg.norm(np.diff(q[s,:2],axis=0),axis=1).sum(); cruise=max(np.percentile(sp[s],90),1e-3)
            A[p].append(dict(T=T,turn=float(np.degrees(abs(y[s[-1]]-y[s[0]]))),turnmax=float(np.degrees(np.ptp(y[s]))),rate=float((dt[s]*(wr[s]>=.18)).sum()),excess=T-path/cruise,cruise=cruise))
for p,L in A.items():
    T=[x['T'] for x in L]
    print('%-16s n=%3d | time median %.1f (p10 %.1f, p90 %.1f, max %.1f) | net heading change median %.0f deg, swing range median %.0f | time turning >=0.18 rad/s median %.1f s | cruise %.2f m/s | time beyond path/cruise median %.1f s'%(
        p,len(L),st.median(T),np.percentile(T,10),np.percentile(T,90),max(T),st.median([x['turn'] for x in L]),st.median([x['turnmax'] for x in L]),st.median([x['rate'] for x in L]),st.median([x['cruise'] for x in L]),st.median([x['excess'] for x in L])))
