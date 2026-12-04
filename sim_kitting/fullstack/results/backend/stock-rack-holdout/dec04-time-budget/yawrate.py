"""walk_to_source, 16 adopted orders: true base yaw rate (rad/s) while turning (|rate| > 0.05): percentiles; and the time
from the start of the leg until the heading is within 0.13 rad (7.4 deg) of its final value."""
import json,numpy as np,statistics as st
R='/home/r2r/.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard/'
d=json.load(open('/home/r2r/.local/share/reel-to-real/exam-2026-validation/sim_kitting/fullstack/results/backend/stock-rack-holdout/dec03-s11-pillar-drag/mechanism/gh-where.json'))
def yaw(qw): return np.arctan2(2*(qw[:,0]*qw[:,3]+qw[:,1]*qw[:,2]),1-2*(qw[:,2]**2+qw[:,3]**2))
rates=[];tt=[];legs=[]
for run in sorted({r['run'] for r in d}):
    t=np.load(R+run+'/trajectory.npz',allow_pickle=True); tm=t['time']; ph=np.array([str(v) for v in t['phase']]); oi=t['order_index']; q=t['qpos']; v=t['qvel']
    y=np.unwrap(yaw(q[:,3:7]))
    for n in set(oi.tolist()):
        s=np.where((oi==n)&(ph=='walk_to_source'))[0]
        if len(s)<3: continue
        w=np.abs(v[s,5]); rates+=list(w[w>.05])
        k=np.where(np.abs(y[s]-y[s[-1]])>.13)[0]; tt.append(tm[s[k[-1]]]-tm[s[0]] if len(k) else 0.); legs.append(tm[s[-1]]-tm[s[0]])
r=np.array(rates); print('true yaw rate while turning: p50 %.2f p75 %.2f p90 %.2f p99 %.2f rad/s'%tuple(np.percentile(r,[50,75,90,99])))
print('time until heading within 0.13 rad of final: median %.1f s (p90 %.1f) of leg median %.1f s'%(st.median(tt),np.percentile(tt,90),st.median(legs)))
