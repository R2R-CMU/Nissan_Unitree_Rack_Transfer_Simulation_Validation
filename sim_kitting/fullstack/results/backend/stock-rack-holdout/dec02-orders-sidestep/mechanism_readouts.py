import json,os,collections
import numpy as np, mujoco
H='/home/r2r/.local/share/reel-to-real/exam-2026-validation/sim_kitting/fullstack/results/backend/stock-rack-holdout/dec02-orders-sidestep/'
R='/home/r2r/.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard/'
p=json.load(open(H+'protocol.json')); yawq=lambda qq: np.arctan2(2*(qq[0]*qq[3]+qq[1]*qq[2]),1-2*(qq[2]**2+qq[3]**2))
q3=lambda a:'%6.1f (%6.1f to %6.1f)'%(np.median(a),*np.percentile(a,[25,75])) if len(a) else '-'
per={}
for arm,co in p['arms'].items():
    rows=[]; per[arm]=[]; rep=0; ends=collections.Counter(); stops=collections.Counter(); src=[0,0]; fam=collections.defaultdict(lambda:[0,0,0])
    for c in p['cases']:
        f=R+f"{co}-{c['seed']}-head-wrist-rgbd-shipment"; sc=json.load(open(f+'/onboard-score.json')); per[arm].append((sc['attempted'],sc['completed_without_help'],sc['accepted'],sc['drops']))
        rep+=bool(json.load(open(f+'/sensor-replay.json')).get('passed')) if os.path.exists(f+'/sensor-replay.json') else 0; ends[sc['stop'][:30]]+=1
        tr=np.load(f+'/trajectory.npz',allow_pickle=True); q=tr['qpos']; ph=np.array([str(v) for v in tr['phase']]); oi=tr['order_index']
        m=mujoco.MjModel.from_xml_path(f+'/scene.xml'); d=mujoco.MjData(m); s=m.site('grasp_center').id; mujoco.mj_forward(m,d); rack=yawq(d.xquat[m.body('source_cart').id]); cc,sn=np.cos(-rack),np.sin(-rack)
        for n,o in enumerate(sc['by_order']):
            if not o['attempted']: continue
            u=o['accepted'] and not o['robot_requested_help']; k=o['family'][:9]; fam[k][0]+=1; fam[k][1]+=bool(o['accepted']); fam[k][2]+=bool(u)
            if not u: stops[o['stop'].replace('camera_timeout_','')[:26]]+=1
            if o['source'] in (1,2,4,5): src[0]+=1; src[1]+=o['stop'].replace('camera_timeout_','').startswith('source_observation')
            idx=np.where(oi==n)[0]; li=idx[ph[idx]=='lift']; ex=idx[ph[idx]=='extract']
            if not len(li): continue
            i=li[-1]; b=m.body('part_%02d'%o['source']).id; d.qpos[:]=q[idx[0]]; mujoco.mj_kinematics(m,d); p0=d.xpos[b][:2].copy()
            d.qpos[:]=q[i]; mujoco.mj_kinematics(m,d)
            if np.linalg.norm(d.xpos[b]-d.site_xpos[s])>.08: continue
            dv=p0-q[i,:2]; along=(sn*dv[0]+cc*dv[1])*1000; lost=False
            if len(ex):
                d.qpos[:]=q[ex[-1]]; mujoco.mj_kinematics(m,d); lost=np.linalg.norm(d.xpos[b]-d.site_xpos[s])>.12
            rows.append((n,k,along,bool(lost)))
    print('==',arm,co,'replay',rep,'/8 | attempted',[r[0] for r in per[arm]],'unaided',[r[1] for r in per[arm]],'drops',[r[3] for r in per[arm]])
    print('   unaided/seated/attempted by family',{k:'%d/%d/%d'%(v[2],v[1],v[0]) for k,v in fam.items()},'| endings',dict(ends))
    print('   not-unaided reasons',dict(stops.most_common(7)),'| top-row source not seen %d of %d'%(src[1],src[0]))
    later=[r for r in rows if r[0]>0]; first=[r for r in rows if r[0]==0]
    print('   STANCE along the rack at lift: first part %s mm (n=%d) | later parts %s mm (n=%d)'%(q3([r[2] for r in first]),len(first),q3([r[2] for r in later]),len(later)))
    for k in ('upper_hat','lh_upper_','back_door'):
        r=[x for x in later if x[1]==k]; print('      %-9s later parts %s mm, n=%d | lost during extraction %d'%(k,q3([x[2] for x in r]),len(r),sum(x[3] for x in r)))
    h=[x for x in rows if x[1]=='upper_hat']; print('   HATCH in the hand at lift: %d, lost during extraction %d'%(len(h),sum(x[3] for x in h)))
u={a:np.array([r[1] for r in per[a]]) for a in per}; d=u['candidate']-u['control']
print('candidate minus control, unaided by seed',d.tolist(),'sum',int(d.sum()),'W/T/L',int((d>0).sum()),int((d==0).sum()),int((d<0).sum()))
