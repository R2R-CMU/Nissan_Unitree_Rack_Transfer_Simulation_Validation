import json,glob,os,collections
import numpy as np, mujoco
R='/home/r2r/.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard/'
def allev(j,acc):
    if isinstance(j,dict):
        for v in j.values(): allev(v,acc)
    elif isinstance(j,list):
        for e in j:
            if isinstance(e,dict) and 'event' in e: acc.append(e)
            else: allev(e,acc)
REST={'back_door':71.,'lh_upper_':None,'upper_hat':None}
rows=[]; ev_all=collections.defaultdict(list)
for co in ('opentop-fi','stallguard-fm','bundle2-ft'):
    for f in glob.glob(R+f'stock-{co}-*'):
        if not os.path.exists(f+'/onboard-score.json') or not os.path.exists(f+'/trajectory.npz'): continue
        ctx='order' if f.endswith('shipment') else 'single'
        sc=json.load(open(f+'/onboard-score.json')); tr=np.load(f+'/trajectory.npz',allow_pickle=True); q=tr['qpos']; ph=np.array([str(v) for v in tr['phase']]); oi=tr['order_index']
        m=mujoco.MjModel.from_xml_path(f+'/scene.xml'); d=mujoco.MjData(m)
        ev=[]; allev(sc,ev)
        for e in ev:
            if e['event']=='guarded_descent_end': ev_all[co].append((e['stopped_by'],e.get('descended_mm')))
        for n,o in enumerate(sc['by_order']):
            if not o['attempted'] or not o['physically_released'] or o['family'][:9]=='upper_hat': continue
            idx=np.where(oi==n)[0]; w=idx[ph[idx]=='open']
            if not len(w): continue
            b=m.body('part_%02d'%o['source']).id; sh=m.geom('target_cell%02d_shelf'%o['destination']).id
            def z(i):
                d.qpos[:]=q[i]; mujoco.mj_forward(m,d); return (d.xpos[b]-d.geom_xpos[sh])[2]*1000
            rows.append(dict(co=co,ctx=ctx,fam=o['family'][:9],seated=bool(o['accepted']),z0=z(w[0]),z1=z(w[-1]),ze=z(idx[-1])))
rest={fam:np.median([r['ze'] for r in rows if r['fam']==fam and r['seated']]) for fam in ('back_door','lh_upper_')}
for fam in ('back_door','lh_upper_'):
    for co in ('opentop-fi','stallguard-fm','bundle2-ft'):
        for ctx in ('single','order'):
            r=[x for x in rows if x['co']==co and x['fam']==fam and x['ctx']==ctx]
            if len(r)<3: continue
            a=np.array([x['z0']-rest[fam] for x in r]); b=np.array([x['z1']-rest[fam] for x in r])
            print('%-9s %-13s %-6s n=%3d seated %3d (%2.0f%%) | height above rest: when the hand starts to open %5.1f mm (%5.1f to %5.1f) | when it has opened %5.1f mm (%5.1f to %5.1f), still over 12 mm: %d'%(fam,co,ctx,len(r),sum(x['seated'] for x in r),100*np.mean([x['seated'] for x in r]),np.median(a),*np.percentile(a,[25,75]),np.median(b),*np.percentile(b,[25,75]),(b>12).sum()))
for co,v in ev_all.items(): print(co,'guard stops',dict(collections.Counter(x[0] for x in v)),'descended mm',sorted(round(x[1]) for x in v if x[1] is not None))
