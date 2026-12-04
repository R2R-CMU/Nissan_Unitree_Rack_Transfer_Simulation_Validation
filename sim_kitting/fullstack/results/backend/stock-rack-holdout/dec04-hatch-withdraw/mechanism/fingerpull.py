"""Hatches, 16 adopted orders: during 'open', per placement, which robot links touch the part (share of ticks), and for
each touching link its depth motion (target-local x, mm, + into the pocket) from first to last open tick, next to the
part's own depth motion. Also part tilt change (deg) during 'open'. Scorer-side, kinematic contacts."""
import json,numpy as np,mujoco,collections,statistics as st
from sim_kitting.fullstack import compact_cell as C
R='/home/r2r/.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard/'
rows=[r for r in json.load(open('/home/r2r/.local/share/reel-to-real/exam-2026-validation/sim_kitting/fullstack/results/backend/stock-rack-holdout/dec03-s11-pillar-drag/mechanism/gh-where.json')) if r['family']=='upper_hatch_finisher']
cache={};agg={True:collections.Counter(),False:collections.Counter()};n={True:0,False:0}
for r in rows:
    f=R+r['run']
    if f not in cache:
        t=np.load(f+'/trajectory.npz',allow_pickle=True); cache={f:(t,mujoco.MjModel.from_xml_path(f+'/scene.xml'))}
    t,m=cache[f]; d=mujoco.MjData(m); ph=np.array([str(v) for v in t['phase']]); oi=t['order_index']; q=t['qpos']
    op=np.where((oi==r['n'])&(ph=='open'))[0]
    if not len(op) or not np.any((oi==r['n'])&(ph=='withdraw')): continue
    ok=bool(r['accepted'] and not r['help']); n[ok]+=1
    b=m.body(r['part']).id; root=m.body_rootid[m.jnt_bodyid[0]]
    touch=collections.Counter(); pos={}
    for k,i in enumerate(op):
        d.qpos[:]=q[i]; mujoco.mj_forward(m,d)
        if k==0: R0=d.xmat[b].reshape(3,3).copy(); p0=C.local('target',d.xpos[b])
        for c in d.contact[:d.ncon]:
            b1,b2=m.geom_bodyid[c.geom1],m.geom_bodyid[c.geom2]
            o=b2 if b1==b else (b1 if b2==b else None)
            if o is not None and m.body_rootid[o]==root:
                nm=m.body(o).name.replace('right_hand_','').replace('_link',''); touch[nm]+=1
                pos.setdefault(nm,[]).append(1000*C.local('target',d.xpos[o])[0])
    p1=C.local('target',d.xpos[b]); tilt=np.degrees(np.arccos(np.clip((np.trace(R0.T@d.xmat[b].reshape(3,3))-1)/2,-1,1)))
    for nm in touch: agg[ok][nm]+=1
    links=' '.join('%s %d%% (x%+.0f)'%(nm,100*c/len(op),pos[nm][-1]-pos[nm][0]) for nm,c in touch.most_common(3))
    print('ok  ' if ok else 'LOST','D%02d'%r['destination'],'part x%+5.0f tilt %4.1f | %s'%(1000*(p1-p0)[0],tilt,links or '-'))
for ok in (True,False): print('PLACED' if ok else 'LOST','n=%d links touching at any open tick:'%n[ok],dict(agg[ok].most_common(6)))
