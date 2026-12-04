import json,glob,os,collections
import numpy as np, mujoco
R='/home/r2r/.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard/'
rows=[]
for co in ('opentop-fi','settle-fk','guarded-fl','stallguard-fm','tightdock-fn','placeanyway-fo','nodrop-fp','lookwait-fq','nowindup-fr','bundle2-ft'):
    for f in glob.glob(R+f'stock-{co}-*'):
        if not os.path.exists(f+'/onboard-score.json') or not os.path.exists(f+'/trajectory.npz'): continue
        ctx='order' if f.endswith('shipment') else 'single'
        sc=json.load(open(f+'/onboard-score.json')); tr=np.load(f+'/trajectory.npz',allow_pickle=True); q=tr['qpos']; ph=np.array([str(v) for v in tr['phase']]); oi=tr['order_index']
        m=mujoco.MjModel.from_xml_path(f+'/scene.xml'); d=mujoco.MjData(m); s=m.site('grasp_center').id
        wq=[m.joint(n).qposadr[0] for n in ('waist_yaw_joint','waist_roll_joint','waist_pitch_joint')]
        for n,o in enumerate(sc['by_order']):
            if not o['attempted'] or o['family'][:9]!='upper_hat': continue
            idx=np.where(oi==n)[0]; li=idx[ph[idx]=='lift']; ex=idx[ph[idx]=='extract']
            if not len(li) or not len(ex): continue
            b=m.body('part_%02d'%o['source']).id
            def S(i):
                d.qpos[:]=q[i]; mujoco.mj_kinematics(m,d); return np.linalg.norm(d.xpos[b]-d.site_xpos[s]), d.xpos[b].copy(), d.site_xpos[s].copy()
            d0,p0,h0=S(li[-1])
            if d0>.08: continue
            lost=S(ex[-1])[0]>.12; i=li[-1]; yaw=np.arctan2(2*(q[i,3]*q[i,6]+q[i,4]*q[i,5]),1-2*(q[i,5]**2+q[i,6]**2)); dv=p0[:2]-q[i,:2]
            lat=(np.sin(-yaw)*dv[0]+np.cos(-yaw)*dv[1])*1000; fwd=(np.cos(-yaw)*dv[0]-np.sin(-yaw)*dv[1])*1000
            # pelvis motion during extraction (how far and how straight the robot backs out)
            j=ex[-1]; back=np.linalg.norm(q[j,:2]-q[ex[0],:2])*1000; turn=np.degrees(abs(np.arctan2(2*(q[j,3]*q[j,6]+q[j,4]*q[j,5]),1-2*(q[j,5]**2+q[j,6]**2))-yaw))
            rows.append(dict(ctx=ctx,lost=lost,lat=lat,fwd=fwd,row=(o['source']-1)//5,pos=n+1,back=back,turn=turn,waist=np.abs(np.degrees(q[i][wq])).max(),grip=d0*1000))
q3=lambda a:'%6.1f (%6.1f to %6.1f)'%(np.median(a),*np.percentile(a,[25,75])) if len(a) else '   -'
for ctx,lost in (('single',False),('order',False),('order',True)):
    r=[x for x in rows if x['ctx']==ctx and x['lost']==lost]
    print('%-6s %-9s n=%3d | hatch to the side of the pelvis at lift %s mm, ahead %s mm | pelvis moved during extraction %s mm, turned %s deg | waist at lift %s deg'%(ctx,'LOST' if lost else 'kept',len(r),q3([x['lat'] for x in r]),q3([x['fwd'] for x in r]),q3([x['back'] for x in r]),q3([x['turn'] for x in r]),q3([x['waist'] for x in r])))
o=[x for x in rows if x['ctx']=='order']
print('orders, loss by source row (0 top):',{k:'%d of %d'%(sum(x['lost'] for x in o if x['row']==k),sum(1 for x in o if x['row']==k)) for k in (0,1,2)})
print('orders, loss by position in the order:',{k:'%d/%d'%(sum(x['lost'] for x in o if x['pos']==k),sum(1 for x in o if x['pos']==k)) for k in sorted(set(x['pos'] for x in o))})
lat=np.array([x['lat'] for x in o]); lost=np.array([x['lost'] for x in o])
for lo,hi in ((-400,-110),(-110,-80),(-80,-40),(-40,400)):
    k=(lat>=lo)&(lat<hi); print('   side offset %4d to %4d mm: lost %d of %d'%(lo,hi,lost[k].sum(),k.sum()))
