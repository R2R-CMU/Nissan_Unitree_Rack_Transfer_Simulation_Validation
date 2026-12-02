import json,glob,os,collections
import numpy as np, mujoco
R='/home/r2r/.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard/'
ang=lambda A,B: float(np.degrees(np.arccos(np.clip((np.trace(A.T@B)-1)/2,-1,1))))
q3=lambda a:'%5.1f (%5.1f to %5.1f)'%(np.median(a),*np.percentile(a,[25,75])) if len(a) else '   -'
stats=collections.defaultdict(list); hatch=collections.defaultdict(lambda:[0,0]); look=collections.defaultdict(list)
for co in ('opentop-fi','tightdock-fn','lookwait-fq','settle-fk','guarded-fl','stallguard-fm','placeanyway-fo','nodrop-fp'):
    for f in glob.glob(R+f'stock-{co}-*'):
        if not os.path.exists(f+'/onboard-score.json') or not os.path.exists(f+'/trajectory.npz'): continue
        ctx='order' if f.endswith('shipment') else 'single'
        sc=json.load(open(f+'/onboard-score.json')); tr=np.load(f+'/trajectory.npz',allow_pickle=True); q=tr['qpos']; ph=np.array([str(v) for v in tr['phase']]); oi=tr['order_index']
        m=mujoco.MjModel.from_xml_path(f+'/scene.xml'); d=mujoco.MjData(m); s=m.site('grasp_center').id
        wq=[m.joint(n).qposadr[0] for n in ('waist_yaw_joint','waist_roll_joint','waist_pitch_joint')]
        for n,o in enumerate(sc['by_order']):
            if not o['attempted']: continue
            idx=np.where(oi==n)[0]; fam=o['family'][:9]; b=m.body('part_%02d'%o['source']).id
            def S(i):
                d.qpos[:]=q[i]; mujoco.mj_kinematics(m,d); F=d.site_xmat[s].reshape(3,3); return F.T@d.xmat[b].reshape(3,3), d.xpos[b].copy(), np.linalg.norm(d.xpos[b]-d.site_xpos[s])
            li=idx[ph[idx]=='lift']; ex=idx[ph[idx]=='extract']; ca=idx[ph[idx]=='carry']
            if len(li) and co in ('opentop-fi','tightdock-fn') and ctx=='order':
                R0,p0,_=S(li[-1]); i=li[-1]; yaw=np.arctan2(2*(q[i,3]*q[i,6]+q[i,4]*q[i,5]),1-2*(q[i,5]**2+q[i,6]**2)); dv=p0[:2]-q[i,:2]; lat=(np.sin(-yaw)*dv[0]+np.cos(-yaw)*dv[1])*1000
                rot=ang(R0,S(ex[-1])[0]) if len(ex) else np.nan
                stats[(co,fam)].append((lat,rot))
            if fam=='upper_hat' and len(ex):
                # hatch lost during extraction: in hand at lift end, more than 12 cm away by the end of extract
                held0=S(li[-1])[2]<.08 if len(li) else False
                if held0: hatch[ctx][0]+=1; hatch[ctx][1]+=S(ex[-1])[2]>.12
            if len(ca) and co in ('opentop-fi','lookwait-fq') and ctx=='order':
                i=ca[-1]; w=np.abs(np.degrees(q[i][wq])).max(); held=S(i)[2]<.08
                miss=o['stop'].replace('camera_timeout_','').startswith('load_observation_missing')
                look[co].append((w,held,miss,len(ca)*.02))
for k,v in sorted(stats.items()):
    a=np.array(v); print('%-13s %-9s n=%3d | part to the side of the pelvis at lift %s mm | turned in the hand during extraction %s deg'%(*k,len(v),q3(a[:,0]),q3(a[:,1][~np.isnan(a[:,1])])))
print('hatch held at lift then lost during extraction:',{k:'%d of %d'%(v[1],v[0]) for k,v in hatch.items()})
for co,v in look.items():
    w=np.array([x[0] for x in v]); held=np.array([x[1] for x in v]); miss=np.array([x[2] for x in v]); dur=np.array([x[3] for x in v])
    print('%-12s destination arrivals n=%3d | largest waist angle at end of carry: median %.1f deg, under 3 deg in %d | "not seen in hand" %d, of which truly held %d | carry duration median %.1f s'%(co,len(v),np.median(w),(w<3).sum(),miss.sum(),(miss&held).sum(),np.median(dur)))
    if miss.sum(): print('     waist angle in the not-seen cases:',np.round(w[miss]).tolist(),'held:',held[miss].tolist())
