"""Scorer-side: where is the part when the hand starts to open, relative to where seated parts of the same
destination pocket come to rest? Ground truth, diagnosis only."""
import json,sys,collections
import numpy as np, mujoco
R='/home/r2r/.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard/'
H='/home/r2r/.local/share/reel-to-real/exam-2026-validation/sim_kitting/fullstack/results/backend/stock-rack-holdout/'
rows=[]
for st in sys.argv[1:]:
    p=json.load(open(H+st+'/protocol.json'))
    for arm,co in p['arms'].items():
        for k in p['cases']:
            f=R+f"{co}-{k['seed']}-head-wrist-rgbd-shipment"
            try: sc=json.load(open(f+'/onboard-score.json'))
            except Exception: continue
            tr=np.load(f+'/trajectory.npz',allow_pickle=True); q=tr['qpos']; ph=np.array([str(v) for v in tr['phase']]); oi=tr['order_index']; t=tr['time']
            m=mujoco.MjModel.from_xml_path(f+'/scene.xml'); d=mujoco.MjData(m)
            for n,o in enumerate(sc['by_order']):
                if not o['attempted'] or not o['physically_released']: continue
                kind='seated' if o['accepted'] else 'dropped' if o['drop'] else 'crooked' if o['in_assigned_pocket'] else None
                idx=np.where(oi==n)[0]; w=idx[ph[idx]=='open']; ins=idx[ph[idx]=='insert']
                if kind is None or not len(w) or not len(ins): continue
                b=m.body('part_%02d'%o['source']).id
                def pose(i):
                    d.qpos[:]=q[i]; mujoco.mj_kinematics(m,d); return d.xpos[b].copy(),d.xmat[b].reshape(3,3).copy()
                x0,R0=pose(w[0]); xe,Re=pose(idx[-1])
                rows.append(dict(fam=o['family'][:9],kind=kind,dest=o['destination'],x0=x0,R0=R0,xe=xe,Re=Re,ins=t[ins[-1]]-t[ins[0]]))
ref={}
for dst in set(r['dest'] for r in rows):
    s=[r for r in rows if r['dest']==dst and r['kind']=='seated']
    if s: ref[dst]=(np.median([r['xe'] for r in s],axis=0),s[0]['Re'])
def ang(A,B): return np.degrees(np.arccos(np.clip((np.trace(A.T@B)-1)/2,-1,1)))
for fam in ('lh_upper_','upper_hat','back_door'):
    for kind in ('seated','crooked','dropped'):
        r=[x for x in rows if x['fam']==fam and x['kind']==kind and x['dest'] in ref]
        if not r: continue
        dz=np.array([x['x0'][2]-ref[x['dest']][0][2] for x in r])*1000; dxy=np.array([np.linalg.norm((x['x0']-ref[x['dest']][0])[:2]) for x in r])*1000; a=np.array([ang(x['R0'],ref[x['dest']][1]) for x in r]); ti=np.array([x['ins'] for x in r])
        print('%-9s %-8s n=%3d | at hand-open: height above seated rest %4.0f mm (%4.0f-%4.0f), horizontal offset %4.0f mm (%4.0f-%4.0f), attitude off %4.0f deg (%3.0f-%3.0f) | insert took %4.1f s'%(fam,kind,len(r),np.median(dz),*np.percentile(dz,[25,75]),np.median(dxy),*np.percentile(dxy,[25,75]),np.median(a),*np.percentile(a,[25,75]),np.median(ti)))
