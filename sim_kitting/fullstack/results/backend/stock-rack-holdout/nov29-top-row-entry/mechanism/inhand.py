"""Scorer-side: for parts released in the assigned pocket but not seated (and, for contrast, seated parts), how much
did the part rotate relative to the hand between the end of lift and the start of release, and how much did it
rotate in the world after release? Ground truth, diagnosis only."""
import json,sys,collections
import numpy as np, mujoco
R='/home/r2r/.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard/'
H='/home/r2r/.local/share/reel-to-real/exam-2026-validation/sim_kitting/fullstack/results/backend/stock-rack-holdout/'
def ang(Ra,Rb): return np.degrees(np.arccos(np.clip((np.trace(Ra.T@Rb)-1)/2,-1,1)))
rows=[]
for st in sys.argv[1:]:
    p=json.load(open(H+st+'/protocol.json'))
    for arm,co in p['arms'].items():
        for k in p['cases']:
            f=R+f"{co}-{k['seed']}-head-wrist-rgbd-shipment"
            try: sc=json.load(open(f+'/onboard-score.json'))
            except Exception: continue
            tr=np.load(f+'/trajectory.npz',allow_pickle=True); q=tr['qpos']; ph=np.array([str(v) for v in tr['phase']]); oi=tr['order_index']
            m=mujoco.MjModel.from_xml_path(f+'/scene.xml'); d=mujoco.MjData(m)
            hand=m.body('right_wrist_yaw_link').id
            def pose(i,b):
                d.qpos[:]=q[i]; mujoco.mj_kinematics(m,d); return d.xmat[b].reshape(3,3).copy(),d.xmat[hand].reshape(3,3).copy()
            for n,o in enumerate(sc['by_order']):
                if not o['attempted'] or not o['physically_released']: continue
                kind='seated' if o['accepted'] else 'dropped' if o['drop'] else 'in pocket, crooked' if o['in_assigned_pocket'] else None
                if kind is None: continue
                idx=np.where(oi==n)[0]
                def first(name):
                    w=idx[ph[idx]==name]; return (w[0],w[-1]) if len(w) else None
                li,ca,ins,op=first('lift'),first('carry'),first('insert'),first('open')
                if not (li and op): continue
                b=m.body('part_%02d'%o['source']).id
                P0,H0=pose(li[1],b); P1,H1=pose(op[0],b); Pe,_=pose(idx[-1],b)
                rel0=H0.T@P0; rel1=H1.T@P1
                mid=None
                if ins: Pi,Hi=pose(ins[0],b); mid=ang(rel0,Hi.T@Pi)
                rows.append((o['family'][:9],kind,ang(rel0,rel1),mid,ang(P1,Pe),o['angular_error_deg'],o['destination']))
for fam in ('lh_upper_','upper_hat','back_door'):
    for kind in ('seated','in pocket, crooked','dropped'):
        r=[x for x in rows if x[0]==fam and x[1]==kind]
        if not r: continue
        a=np.array([x[2] for x in r]); mi=np.array([x[3] for x in r if x[3] is not None]); c=np.array([x[4] for x in r]); e=np.array([x[5] for x in r])
        print('%-9s %-18s n=%3d | turned in hand lift->release: median %5.1f (quartiles %5.1f-%5.1f) deg, of which by insert start %5.1f | turned after release %5.1f (%5.1f-%5.1f) | final error %5.1f'%(fam,kind,len(r),np.median(a),*np.percentile(a,[25,75]),np.median(mi) if len(mi) else -1,np.median(c),*np.percentile(c,[25,75]),np.median(e)))
