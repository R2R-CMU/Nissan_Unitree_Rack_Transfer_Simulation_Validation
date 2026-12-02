import json,glob,os,collections
import numpy as np, mujoco
R='/home/r2r/.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard/'
rows=[]
ang=lambda A,B: float(np.degrees(np.arccos(np.clip((np.trace(A.T@B)-1)/2,-1,1))))
for f in glob.glob(R+'stock-opentop-fi-*')+glob.glob(R+'stock-settle-fk-*')+glob.glob(R+'stock-guarded-fl-*')+glob.glob(R+'stock-stallguard-fm-*'):
    if not os.path.exists(f+'/onboard-score.json') or not os.path.exists(f+'/trajectory.npz'): continue
    sc=json.load(open(f+'/onboard-score.json')); tr=np.load(f+'/trajectory.npz',allow_pickle=True); q=tr['qpos']; ph=np.array([str(v) for v in tr['phase']]); oi=tr['order_index']
    m=mujoco.MjModel.from_xml_path(f+'/scene.xml'); d=mujoco.MjData(m); ctx='order' if f.endswith('shipment') else 'single'
    for n,o in enumerate(sc['by_order']):
        if not o['attempted'] or not o['physically_released']: continue
        idx=np.where(oi==n)[0]; w=idx[ph[idx]=='open']; pre=idx[ph[idx]=='preinsert']; ins=idx[ph[idx]=='insert']
        if not len(w) or not len(ins): continue
        b=m.body('part_%02d'%o['source']).id
        def Rm(i):
            d.qpos[:]=q[i]; mujoco.mj_kinematics(m,d); return d.xmat[b].reshape(3,3).copy()
        rows.append(dict(ctx=ctx,fam=o['family'][:9],dst=o['destination'],seated=bool(o['accepted']),Ri=Rm(ins[0]),Ro=Rm(w[0]),Re=Rm(idx[-1])))
ref={}
for fam in set(r['fam'] for r in rows):
    s=[r for r in rows if r['fam']==fam and r['seated']]
    if s: ref[fam]=s[0]['Re']
q3=lambda a:'%4.0f (%3.0f to %3.0f)'%(np.median(a),*np.percentile(a,[25,75]))
for fam in ('back_door','lh_upper_','upper_hat'):
    for ctx in ('single','order'):
        for seated in (True,False):
            r=[x for x in rows if x['fam']==fam and x['ctx']==ctx and x['seated']==seated]
            if len(r)<3: continue
            print('%-9s %-6s %-10s n=%3d | part attitude away from its seated attitude: at start of insertion %s deg, when the hand opens %s deg'%(fam,ctx,'seated' if seated else 'not seated',len(r),q3([ang(x['Ri'],ref[fam]) for x in r]),q3([ang(x['Ro'],ref[fam]) for x in r])))
