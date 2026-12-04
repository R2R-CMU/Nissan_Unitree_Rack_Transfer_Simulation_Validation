import json,glob,collections,numpy as np,mujoco
R='/home/r2r/.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard/'
run='stock-posture3-gh-1373938591-head-wrist-rgbd-shipment'
m=mujoco.MjModel.from_xml_path(R+run+'/scene.xml')
names=[m.geom(g).name for g in range(m.ngeom)]
dn=[g for g in range(m.ngeom) if 'dunnage' in names[g]]
print(len(dn),'dunnage geoms; sample names',sorted(set(names[g] for g in dn))[:40])
print('margins',set(m.geom_margin[dn]),'gap',set(m.geom_gap[dn]), 'contype',set(m.geom_contype[dn]),'conaff',set(m.geom_conaffinity[dn]))
print('dunnage bodies',sorted(set(m.body(m.geom_bodyid[g]).name for g in dn))[:20])
t=np.load(R+run+'/trajectory.npz',allow_pickle=True); ap=sorted(set(str(v) for v in t['active_part']))
print('active parts',ap[:12])
for p in ap[:12]:
    try: b=m.body(p).id
    except Exception: continue
    kids=[j for j in range(m.nbody) if m.body_parentid[j]==b and j!=b]
    print(p,'geoms on body',int(m.body_geomnum[b]),'child bodies',[m.body(k).name for k in kids], 'margins',set(m.geom_margin[m.geom_bodyid==b]))
