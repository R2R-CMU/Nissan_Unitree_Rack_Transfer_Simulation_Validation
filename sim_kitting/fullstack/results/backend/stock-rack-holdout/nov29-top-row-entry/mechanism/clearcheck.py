import json,numpy as np,mujoco
Hd='/home/r2r/.local/share/reel-to-real/exam-2026-validation/sim_kitting/fullstack/results/backend/stock-rack-holdout/'
R='/home/r2r/.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard/'
boxes=[(.273,-.80,.65,.80),(-.71,1.973,.47,2.35)]
p=json.load(open(Hd+'dec02-orders-row-families/protocol.json')); res={}
for thr in (.45,.55,.65,.75): res[thr]=[]
fo=[]
for c in p['cases']:
    f=R+f"{p['arms']['rowfamily']}-{c['seed']}-head-wrist-rgbd-shipment"; tr=np.load(f+'/trajectory.npz',allow_pickle=True); q=tr['qpos']; t=tr['time']; ph=np.array([str(v) for v in tr['phase']]); oi=tr['order_index']
    m=mujoco.MjModel.from_xml_path(f+'/scene.xml'); fj=[int(m.jnt_qposadr[m.actuator(a).trnid[0]]) for a in range(m.nu) if m.actuator(a).name.startswith('right_hand_')]
    dist=np.min([np.hypot(np.maximum(np.maximum(l-q[:,0],0),q[:,0]-r),np.maximum(np.maximum(b-q[:,1],0),q[:,1]-tp)) for l,b,r,tp in boxes],axis=0)
    for n in sorted(set(oi))[1:]:
        a=np.where((oi==n-1)&(ph=='return_to_aisle'))[0]; b=np.where((oi==n)&(ph=='walk_to_source'))[0]
        if len(a): a=a[t[a]-t[a[0]]>=1.7]
        idx=np.r_[a,b].astype(int)
        if not len(idx): continue
        dt=np.median(np.diff(t[idx])) if len(idx)>2 else .02
        for thr in res: res[thr].append((dist[idx]>=thr).sum()*dt)
        fo.append(np.abs(q[idx][:,fj]).max())
for thr,v in res.items():
    v=np.array(v); print('pelvis >= %.2f m from both racks: median %.1f s per gap, gaps with >= 2 s: %d/%d, with none: %d'%(thr,np.median(v),(v>=2).sum(),len(v),(v==0).sum()))
print('largest finger joint angle while empty between racks (rad): median %.3f, 90th pct %.3f, max %.3f'%(np.median(fo),np.percentile(fo,90),max(fo)))
