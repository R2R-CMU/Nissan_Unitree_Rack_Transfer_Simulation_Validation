import json,collections
import numpy as np, mujoco
H='/home/r2r/.local/share/reel-to-real/exam-2026-validation/sim_kitting/fullstack/results/backend/stock-rack-holdout/dec02-orders-row-families/'
R='/home/r2r/.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard/'
p=json.load(open(H+'protocol.json')); rows=[]
ang=lambda A,B: float(np.degrees(np.arccos(np.clip((np.trace(A.T@B)-1)/2,-1,1))))
for k in p['cases']:
    f=R+f"stock-opentop-fi-{k['seed']}-head-wrist-rgbd-shipment"; sc=json.load(open(f+'/onboard-score.json'))
    tr=np.load(f+'/trajectory.npz',allow_pickle=True); q=tr['qpos']; ph=np.array([str(v) for v in tr['phase']]); oi=tr['order_index']; t=tr['time']
    m=mujoco.MjModel.from_xml_path(f+'/scene.xml'); d=mujoco.MjData(m); s=m.site('grasp_center').id
    for n,o in enumerate(sc['by_order']):
        if not o['attempted'] or o['family'][:9]!='back_door' or not o['physically_released']: continue
        idx=np.where(oi==n)[0]; w=idx[ph[idx]=='open']; li=idx[ph[idx]=='lift']; ins=idx[ph[idx]=='insert']; wd=idx[ph[idx]=='withdraw']
        if not len(w) or not len(li) or not len(ins): continue
        b=m.body('part_%02d'%o['source']).id; sh=m.geom('target_cell%02d_shelf'%o['destination']).id
        def P(i):
            d.qpos[:]=q[i]; mujoco.mj_forward(m,d); return d.xpos[b]-d.geom_xpos[sh], d.xmat[b].reshape(3,3).copy(), d.site_xmat[s].reshape(3,3).copy()
        p0,R0,F0=P(li[-1]); pi,Ri,Fi=P(ins[0]); po,Ro,Fo=P(w[0]); pc,Rc,Fc=P(w[-1]); pe,Re,_=P(idx[-1])
        kind='seated' if o['accepted'] else 'dropped' if o['drop'] else 'tilted in pocket' if o['in_assigned_pocket'] else 'other'
        rows.append(dict(kind=kind,po=po,Ro=Ro,pe=pe,Re=Re,inhand_before=ang(F0.T@R0,Fi.T@Ri),inhand_insert=ang(Fi.T@Ri,Fo.T@Ro),during_open=ang(Ro,Rc),after=ang(Rc,Re),insert_s=(ins[-1]-ins[0])*.02))
seat=[r for r in rows if r['kind']=='seated']; zs=np.median([r['pe'] for r in seat],axis=0); Rs=seat[0]['Re']
q3=lambda a:'%4.0f (%3.0f to %3.0f)'%(np.median(a),*np.percentile(a,[25,75]))
for kind in ('seated','tilted in pocket','dropped'):
    r=[x for x in rows if x['kind']==kind]
    if not r: continue
    print('%-17s n=%2d | at hand-open: height above rest %s mm, depth short of rest %s mm, sideways %s mm, attitude off %s deg | turned in hand: before insert %s, during insert %s | part turned while hand opens %s, after hand open %s deg'%(kind,len(r),q3([(x['po'][2]-zs[2])*1000 for x in r]),q3([(zs[1]-x['po'][1])*1000 for x in r]),q3([abs(x['po'][0]-zs[0])*1000 for x in r]),q3([ang(x['Ro'],Rs) for x in r]),q3([x['inhand_before'] for x in r]),q3([x['inhand_insert'] for x in r]),q3([x['during_open'] for x in r]),q3([x['after'] for x in r])))
