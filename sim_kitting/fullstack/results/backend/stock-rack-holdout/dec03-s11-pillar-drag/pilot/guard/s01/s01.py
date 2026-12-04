"""Post hoc: S01 guard runs, gh v gq. At the moment the pelvis passes y 1.10 in carry: time into carry, pelvis x,
heading (deg); at the end of carry: pelvis-to-dock offset; at placement: pos_mm/ang from the score part rows."""
import json,numpy as np,collections
from sim_kitting.fullstack import compact_cell as C
R='/home/r2r/.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard/'
for K in (1,15):
  for c in ('posture3-gh','uniformleg-gq'):
    for s in range(461,467):
        f=R+f'stock-{c}-guard-s{K}-{s}-head-wrist-rgbd-lane'
        sc=json.load(open(f+'/onboard-score.json')); o=sc['by_order'][0]
        t=np.load(f+'/trajectory.npz',allow_pickle=True); ph=np.array([str(v) for v in t['phase']]); q=t['qpos']; tm=t['time']
        ca=np.where(ph=='carry')[0]; x=ca[q[ca,1]>=1.10]
        yaw=lambda j: np.degrees(2*np.arctan2(q[j,6],q[j,3]))
        a='y1.10 at %4.1fs x%+.3f yaw%+5.0f'%(tm[x[0]]-tm[ca[0]],q[x[0],0],yaw(x[0])) if len(x) else 'never'
        e=C.local('target',q[ca[-1],:3])
        ph_after=[p for p in dict.fromkeys(ph[ca[-1]:])][:8]
        print(f'S{K:02d}',c[:13],s,'ok ' if o['accepted'] else 'LOST',a,'| carry %.1fs | end dock-local x%+.3f y%+.3f'%(tm[ca[-1]]-tm[ca[0]],e[0],e[1]),'| pos_mm',o.get('pos_mm'),'ang',o.get('ang'),o['stop'][:20])
