"""Scorer-side: every order (development and registered, row-per-family lineage) that ended with the robot tilting
over. When the fall began, what phase the controller was in, what the previous event was, and what the legs or
arm were touching in the 4 s before. Ground truth, diagnosis only."""
import json,glob,os,collections
import numpy as np, mujoco
R='/home/r2r/.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard/'
runs=[f for co in ('opentop-fi','settle-fk','guarded-fl','stallguard-fm','tightdock-fn','placeanyway-fo') for f in glob.glob(R+f'stock-{co}-*-shipment')]
n=0; summary=collections.Counter(); total=0
for f in sorted(runs):
    if not os.path.exists(f+'/onboard-score.json'): continue
    total+=1; sc=json.load(open(f+'/onboard-score.json'))
    if 'imu_tilt' not in sc['stop']: continue
    tr=np.load(f+'/trajectory.npz',allow_pickle=True); q=tr['qpos']; ph=np.array([str(v) for v in tr['phase']]); t=tr['time']; oi=tr['order_index']
    up=1-2*(q[:,4]**2+q[:,5]**2)       # body z-axis dot world z
    tilt=np.degrees(np.arccos(np.clip(up,-1,1)))
    bad=np.where(tilt>25)[0]
    if not len(bad): continue
    i0=bad[0]; j=max(0,i0-200)
    m=mujoco.MjModel.from_xml_path(f+'/scene.xml'); d=mujoco.MjData(m); touch=collections.Counter()
    for i in range(j,i0,4):
        d.qpos[:]=q[i]; mujoco.mj_forward(m,d)
        for k in d.contact[:d.ncon]:
            if k.dist>0: continue
            b1,b2=m.geom_bodyid[k.geom1],m.geom_bodyid[k.geom2]; n1,n2=m.body(b1).name,m.body(b2).name
            r1,r2=m.body(m.body_rootid[b1]).name,m.body(m.body_rootid[b2]).name
            if r1==r2: continue
            for a,b,rb in ((n1,n2,r2),(n2,n1,r1)):
                if m.body(m.body_rootid[m.body(a).id]).name=='pelvis':
                    other='floor' if b=='world' else b if b.startswith('part_') else rb
                    if other=='floor' and 'ankle' in a: continue
                    touch[(a.replace('_link','').replace('right_','R ').replace('left_','L '),other)]+=1
    phases=[ph[j]]; 
    for i in range(j,i0):
        if ph[i]!=phases[-1]: phases.append(ph[i])
    o=sc['by_order'][int(oi[i0])]; held='?'
    v=np.linalg.norm(tr['qvel'][j:i0,:2],axis=1)
    print('%s part %d (%s S%02d->D%02d, %s) | tilt passed 25 deg at %.0f s in %s | phases in the 4 s before: %s | pelvis speed then %.2f m/s (max %.2f)'%(f.split('stock-')[1][:22],int(oi[i0])+1,o['family'][:9],o['source'],o['destination'],o['stop'][:22],t[i0],ph[i0],' > '.join(phases[-4:]),np.median(v),v.max()))
    print('     touching:',dict(touch.most_common(5)) or 'nothing but the floor under the feet')
    summary[ph[i0]]+=1; n+=1
    summary['touched a part' if any(k[1].startswith('part_') for k in touch) else 'touched a rack' if any('cart' in k[1] or 'rack' in k[1] for k in touch) else 'touched nothing']+=1
print('orders',total,'tilt endings',n,dict(summary))
