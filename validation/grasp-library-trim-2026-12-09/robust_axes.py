"""Split robust.jsonl failures by cause, and position errors by their direction relative to each grasp's own axes
(closing X, lateral Y, approach Z) at gravity pose 0."""
import json,collections,numpy as np,mujoco
import candidates as C,validate as V
v=C.load('trim_s1.00'); S=C.stable_poses(v); P=S[0][0]
CANDS={'own':C.own(v,n_points=200,angles=12,seed=0),'ggx':C.ggx('ggx/trim_g1_all.npz',v),'ggxpalm':C.ggx_palm('ggx/trim_g1_all.npz')}
lab=V.Lab('trim_s1.00',table=False); m=lab.build(P); d=mujoco.MjData(m); h=V.Hand(m,d)
F={q:V.pinch_frame(m,d,h,V.POSTURES[q]()[0],site=V.SITE[q]) for q in ('pinch','wrap')}
R=[json.loads(l) for l in open('robust.jsonl')]
out=collections.defaultdict(collections.Counter)
for r in R:
    if not r['kind'].startswith('pos'): continue
    c=CANDS[r['src']][r['i']]; T=c['T'] if not c.get('wrist') else c['T']@F[r['posture']]
    Rw=P[:3,:3]@T[:3,:3]; e=np.array(r['dpos']); ax='XYZ'[int(np.argmax(np.abs(Rw.T@e)))]
    out[(r['src']+'/'+r['posture'],r['kind'],ax)]['secure' if r.get('secure') else r['why']]+=1
for k in sorted(out): print(k,dict(out[k]))
print('by cause, all pos trials:',collections.Counter(('secure' if r.get('secure') else r['why']) for r in R if r['kind'].startswith('pos')))
