"""Post hoc: truth pelvis pose at the end of carry in the target-rack (dock) frame, and time to reach y 1.10, per arm,
for S11 confirmation lanes (431-454) and the guard sources. Placed share split by end lateral. Scorer-side."""
import json,numpy as np,statistics as st
from sim_kitting.fullstack import compact_cell as C, compact_cell
R='/home/r2r/.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard/'
sets={'S11':('s11lane-{s}',range(431,455))}
for K in (1,5,8,12,15): sets['S%02d'%K]=('guard-s%d-{s}'%K,range(461,467))
for name,(pat,seeds) in sets.items():
    for c in ('posture3-gh','uniformleg-gq'):
        ys=[];xs=[];ok=[]
        for s in seeds:
            f=R+f'stock-{c}-'+pat.format(s=s)+'-head-wrist-rgbd-lane'
            o=json.load(open(f+'/onboard-score.json'))['by_order'][0]
            t=np.load(f+'/trajectory.npz',allow_pickle=True); ph=np.array([str(v) for v in t['phase']]); q=t['qpos']
            ca=np.where(ph=='carry')[0]
            if not len(ca) or ph[min(ca[-1]+1,len(ph)-1)] not in ('orient_payload','preinsert'): continue
            dest=o.get('destination') or o.get('target')
            e=C.local('target',q[ca[-1],:3]); g=C.cell('target',dest) if dest else (0,0,0)
            ys.append(e[1]-g[1]); xs.append(e[0]); ok.append(bool(o['accepted'] and not (o.get('robot_requested_help') or o.get('operator_intervention'))))
        if ys: print(name,c[:13],'n=%2d carry-end vs cell: lateral median %+.3f (%+.3f..%+.3f), depth median %+.3f; placed %d'%(len(ys),st.median(ys),min(ys),max(ys),st.median(xs),sum(ok)))
