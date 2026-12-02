import json,glob,os,collections
import numpy as np, mujoco
R='/home/r2r/.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard/'
rows=[]
yawq=lambda qq: np.arctan2(2*(qq[0]*qq[3]+qq[1]*qq[2]),1-2*(qq[2]**2+qq[3]**2))
for co in ('opentop-fi','settle-fk','guarded-fl','tightdock-fn','lookwait-fq','nowindup-fr','centred-fu','stance2-fw','bundle2-ft','nodrop-fp','placeanyway-fo'):
    for f in glob.glob(R+f'stock-{co}-*'):
        if not os.path.exists(f+'/onboard-score.json') or not os.path.exists(f+'/trajectory.npz'): continue
        ctx='order' if f.endswith('shipment') else 'single'
        sc=json.load(open(f+'/onboard-score.json')); tr=np.load(f+'/trajectory.npz',allow_pickle=True); q=tr['qpos']; ph=np.array([str(v) for v in tr['phase']]); oi=tr['order_index']
        m=mujoco.MjModel.from_xml_path(f+'/scene.xml'); d=mujoco.MjData(m); s=m.site('grasp_center').id
        mujoco.mj_forward(m,d); rack=yawq(d.xquat[m.body('source_cart').id])
        for n,o in enumerate(sc['by_order']):
            if not o['attempted']: continue
            idx=np.where(oi==n)[0]; li=idx[ph[idx]=='lift']; ex=idx[ph[idx]=='extract']
            if not len(li): continue
            i=li[-1]; b=m.body('part_%02d'%o['source']).id
            d.qpos[:]=q[i]; mujoco.mj_kinematics(m,d)
            if np.linalg.norm(d.xpos[b]-d.site_xpos[s])>.08: continue
            lost=False
            if len(ex):
                d.qpos[:]=q[ex[-1]]; mujoco.mj_kinematics(m,d); lost=np.linalg.norm(d.xpos[b]-d.site_xpos[s])>.12
            rel=np.degrees((yawq(q[i,3:7])-rack+np.pi)%(2*np.pi)-np.pi)
            # pelvis position in the rack frame (along the rack) relative to the part
            d.qpos[:]=q[i]; mujoco.mj_kinematics(m,d); dv=d.xpos[b][:2]-q[i,:2]; c,sn=np.cos(-rack),np.sin(-rack); along=(sn*dv[0]+c*dv[1])*1000
            rows.append(dict(ctx=ctx,fam=o['family'][:9],yaw=rel,along=along,lost=bool(lost),seated=bool(o['accepted'])))
ref={}
for fam in ('upper_hat','lh_upper_','back_door'):
    s_=[x for x in rows if x['fam']==fam and x['ctx']=='single']
    if s_: ref[fam]=(np.median([x['yaw'] for x in s_]),np.median([x['along'] for x in s_]))
q3=lambda a:'%6.1f (%6.1f to %6.1f)'%(np.median(a),*np.percentile(a,[25,75]))
for fam in ('upper_hat','lh_upper_','back_door'):
    for ctx in ('single','order'):
        r=[x for x in rows if x['fam']==fam and x['ctx']==ctx]
        if len(r)<3: continue
        print('%-9s %-6s n=%3d | pelvis heading relative to the rack at lift %s deg | part along the rack from the pelvis %s mm'%(fam,ctx,len(r),q3([x['yaw'] for x in r]),q3([x['along'] for x in r])))
o=[x for x in rows if x['fam']=='upper_hat' and x['ctx']=='order']
dy=np.array([x['yaw']-ref['upper_hat'][0] for x in o]); da=np.array([x['along']-ref['upper_hat'][1] for x in o]); lost=np.array([x['lost'] for x in o])
print('hatch in orders, relative to the single-transfer stance:')
for lo,hi in ((-90,-6),(-6,-2),(-2,2),(2,6),(6,90)):
    k=(dy>=lo)&(dy<hi); print('   heading off by %3d to %3d deg: lost %2d of %3d'%(lo,hi,lost[k].sum(),k.sum()))
for lo,hi in ((-500,-40),(-40,-15),(-15,15),(15,40),(40,500)):
    k=(da>=lo)&(da<hi); print('   position along the rack off by %4d to %4d mm: lost %2d of %3d'%(lo,hi,lost[k].sum(),k.sum()))
print('corr(heading offset, along offset) %.2f'%np.corrcoef(dy,da)[0,1])
