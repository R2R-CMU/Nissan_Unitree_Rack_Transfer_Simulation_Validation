"""Part 7 (S11 pillar): which source-cart geoms the held pillar touches in the first 4 s of carry, when, and the
robot's pelvis motion (rack-local of the source station) at that time. Scorer-side."""
import json,glob,numpy as np,mujoco,collections
from sim_kitting.fullstack import compact_cell as C
R='/home/r2r/.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard/'
for f in sorted(glob.glob(R+'stock-posture3-gh-[0-9]*-shipment'))[:8]:
    o=json.load(open(f+'/onboard-score.json'))['by_order'][6]
    t=np.load(f+'/trajectory.npz',allow_pickle=True); ph=np.array([str(v) for v in t['phase']]); oi=t['order_index']; q=t['qpos']; ap=np.array([str(v) for v in t['active_part']]); tm=t['time']
    m=mujoco.MjModel.from_xml_path(f+'/scene.xml'); d=mujoco.MjData(m)
    b=m.body(collections.Counter(ap[oi==6]).most_common(1)[0][0]).id
    ca=np.where((oi==6)&(ph=='carry'))[0]; c0=ca[0]
    hits=[]
    for i in ca[:200:2]:
        d.qpos[:]=q[i]; mujoco.mj_forward(m,d)
        for c in d.contact[:d.ncon]:
            g=c.geom2 if m.geom_bodyid[c.geom1]==b else (c.geom1 if m.geom_bodyid[c.geom2]==b else None)
            if g is not None and m.body(m.geom_bodyid[g]).name=='source_cart':
                hits.append((round(float(tm[i]-tm[c0]),2),m.geom(g).name or str(g)))
    p0=C.local('source',q[c0,:3]); pe=C.local('source',q[ca[min(len(ca)-1,150)],:3])
    print(f.split('gh-')[1][:10],'ok' if o['accepted'] else 'FAIL','hits (s, geom):',sorted(set(h[1] for h in hits)),'span %.2f-%.2f s'%(hits[0][0],hits[-1][0]) if hits else '', '| pelvis 3 s into carry moved (depth, lateral) %s mm'%np.round((pe-p0)[:2]*1000))
