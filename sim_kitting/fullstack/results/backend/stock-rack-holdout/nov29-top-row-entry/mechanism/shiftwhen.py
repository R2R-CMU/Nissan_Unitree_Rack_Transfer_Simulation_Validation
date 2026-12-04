import json,glob,os,collections,sys
import numpy as np, mujoco
R='/home/r2r/.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard/'
yawq=lambda qq: np.arctan2(2*(qq[0]*qq[3]+qq[1]*qq[2]),1-2*(qq[2]**2+qq[3]**2))
rows=collections.defaultdict(list)
for co in sys.argv[1:]:
    for f in glob.glob(R+f'stock-{co}-*-shipment'):
        if not os.path.exists(f+'/onboard-score.json') or not os.path.exists(f+'/trajectory.npz'): continue
        sc=json.load(open(f+'/onboard-score.json')); tr=np.load(f+'/trajectory.npz',allow_pickle=True); q=tr['qpos']; ph=np.array([str(v) for v in tr['phase']]); oi=tr['order_index']
        m=mujoco.MjModel.from_xml_path(f+'/scene.xml'); d=mujoco.MjData(m); mujoco.mj_forward(m,d); rack=yawq(d.xquat[m.body('source_cart').id]); c,sn=np.cos(-rack),np.sin(-rack)
        for n,o in enumerate(sc['by_order']):
            if not o['attempted']: continue
            idx=np.where(oi==n)[0]; b=m.body('part_%02d'%o['source']).id
            d.qpos[:]=q[idx[0]]; mujoco.mj_kinematics(m,d); p0=d.xpos[b][:2].copy()   # the part's place in the source rack
            def along(i): dv=p0-q[i,:2]; return (sn*dv[0]+c*dv[1])*1000, (c*dv[0]-sn*dv[1])*1000
            out={}
            for name in ('walk_to_source','reach_pre','enter','reach','close','lift'):
                w=idx[ph[idx]==name]
                if len(w): out[name]=along(w[-1])
            if 'lift' in out and 'walk_to_source' in out: rows['first part of the order' if n==0 else 'later parts'].append(out)
for k,v in rows.items():
    print(k,'n=%d'%len(v))
    for name in ('walk_to_source','reach_pre','enter','reach','close','lift'):
        a=np.array([x[name] for x in v if name in x])
        if len(a): print('   at the end of %-15s part along the rack from the pelvis %6.1f mm (%6.1f to %6.1f) | distance out from the rack %6.1f mm'%(name,np.median(a[:,0]),*np.percentile(a[:,0],[25,75]),np.median(a[:,1])))
