import json,glob,os,collections
import numpy as np, mujoco
R='/home/r2r/.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard/'
rows=[]
for f in glob.glob(R+'stock-opentop-fi-*')+glob.glob(R+'stock-settle-fk-*')+glob.glob(R+'stock-guarded-fl-*'):
    if not os.path.exists(f+'/onboard-score.json') or not os.path.exists(f+'/trajectory.npz'): continue
    sc=json.load(open(f+'/onboard-score.json')); tr=np.load(f+'/trajectory.npz',allow_pickle=True); q=tr['qpos']; ph=np.array([str(v) for v in tr['phase']]); oi=tr['order_index']
    m=mujoco.MjModel.from_xml_path(f+'/scene.xml'); d=mujoco.MjData(m); s=m.site('grasp_center').id; ctx='order' if f.endswith('shipment') else 'single'
    for n,o in enumerate(sc['by_order']):
        if not o['attempted'] or o['family'][:9]!='back_door' or (o['destination']-1)//5!=0: continue
        idx=np.where(oi==n)[0]; li=idx[ph[idx]=='lift']; w=idx[ph[idx]=='open']; ins=idx[ph[idx]=='insert']
        if not len(li): rows.append(dict(ctx=ctx,stage='no lift',pos=n+1)); continue
        b=m.body('part_%02d'%o['source']).id; sh=m.geom('target_cell%02d_shelf'%o['destination']).id
        def P(i):
            d.qpos[:]=q[i]; mujoco.mj_forward(m,d); F=d.site_xmat[s].reshape(3,3)
            return F.T@(d.xpos[b]-d.site_xpos[s]), d.site_xpos[s]-d.geom_xpos[sh], d.xpos[b]-d.geom_xpos[sh], F.T@d.xmat[b].reshape(3,3)
        g0,_,_,R0=P(li[-1])
        r=dict(ctx=ctx,pos=n+1,grasp=g0*1000,kind='seated' if o['accepted'] else 'dropped' if o['drop'] else 'tilted' if o['in_assigned_pocket'] else 'other',stage='released' if len(w) else 'not released: '+o['stop'][:22])
        if len(w):
            g1,h1,p1,R1=P(w[0]); r.update(hand=h1*1000,part=p1*1000,shift=(g1-g0)*1000,rot=float(np.degrees(np.arccos(np.clip((np.trace(R0.T@R1)-1)/2,-1,1)))))
        rows.append(r)
rel=[r for r in rows if r['stage']=='released']
ref_h=np.median([r['hand'] for r in rel if r['kind']=='seated'],axis=0); ref_p=np.median([r['part'] for r in rel if r['kind']=='seated'],axis=0)
q3=lambda a:'%4.0f (%3.0f to %3.0f)'%(np.median(a),*np.percentile(a,[25,75]))
print('stage reached, top-row back doors:'); 
for ctx in ('single','order'):
    c=collections.Counter(r['stage'] if r['stage']!='released' else 'released -> '+r['kind'] for r in rows if r['ctx']==ctx); print('  ',ctx,sum(c.values()),dict(c.most_common()))
for ctx in ('single','order'):
    for kind in ('seated','tilted','dropped'):
        r=[x for x in rel if x['ctx']==ctx and x['kind']==kind]
        if len(r)<2: continue
        print('%-6s %-7s n=%2d | HAND height vs seated-hand %s mm | PART height vs seated %s mm | part shift in hand since lift: up %s mm, total %s mm, rotation %s deg | grasp offset at lift (hand frame) x %s y %s z %s'%(ctx,kind,len(r),q3([x['hand'][2]-ref_h[2] for x in r]),q3([x['part'][2]-ref_p[2] for x in r]),q3([ (x['part'][2]-ref_p[2])-(x['hand'][2]-ref_h[2]) for x in r]),q3([np.linalg.norm(x['shift']) for x in r]),q3([x['rot'] for x in r]),q3([x['grasp'][0] for x in r]),q3([x['grasp'][1] for x in r]),q3([x['grasp'][2] for x in r])))
g=np.array([r['grasp'] for r in rows if 'grasp' in r]); ctxs=np.array([r['ctx'] for r in rows if 'grasp' in r])
modeB=g[:,1]>20
for ctx in ('single','order'): print(ctx,'grasp mode (hand-frame y > 20 mm):',int(modeB[ctxs==ctx].sum()),'of',int((ctxs==ctx).sum()))
for mode,name in ((True,'y>20'),(False,'y<=20')):
    r=[x for x in rel if (x['grasp'][1]>20)==mode]; print('grasp',name,'released',len(r),'seated',sum(x['kind']=='seated' for x in r))
