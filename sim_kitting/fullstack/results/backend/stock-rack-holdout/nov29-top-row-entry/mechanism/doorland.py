"""Scorer-side: where released top-row back doors come to rest in the registered orders of the current cohort -
what they rest on, and how they sit relative to the pocket's guide rails. Ground truth, diagnosis only."""
import json,os,collections
import numpy as np, mujoco
Hd='/home/r2r/.local/share/reel-to-real/exam-2026-validation/sim_kitting/fullstack/results/backend/stock-rack-holdout/'
R='/home/r2r/.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard/'
runs=[]
for st,arm in (('dec02-orders-row-families','rowfamily'),('dec02-orders-sidestep','control')):
    p=json.load(open(Hd+st+'/protocol.json'))
    for c in p['cases']: runs.append(R+f"{p['arms'][arm]}-{c['seed']}-head-wrist-rgbd-shipment")
rows=[]
for f in runs:
    sc=json.load(open(f+'/onboard-score.json')); tr=np.load(f+'/trajectory.npz',allow_pickle=True); q=tr['qpos']; ph=np.array([str(v) for v in tr['phase']]); oi=tr['order_index']
    m=mujoco.MjModel.from_xml_path(f+'/scene.xml'); d=mujoco.MjData(m)
    for n,o in enumerate(sc['by_order']):
        if not o['attempted'] or o['family'][:9]!='back_door' or not o['physically_released'] or o['drop']: continue
        idx=np.where(oi==n)[0]; b=m.body('part_%02d'%o['source']).id; dst=o['destination']; pre='target_cell%02d_'%dst
        d.qpos[:]=q[idx[-1]]; mujoco.mj_forward(m,d)
        sup=collections.Counter()
        for k in d.contact[:d.ncon]:
            if k.dist>0.001: continue
            for a,bb in ((k.geom1,k.geom2),(k.geom2,k.geom1)):
                if m.geom_bodyid[a]==b and m.geom_bodyid[bb]!=b:
                    nm=m.geom(bb).name or m.body(m.geom_bodyid[bb]).name
                    sup[nm.replace(pre,'') if nm.startswith(pre) else ('OTHER POCKET '+nm if nm.startswith('target_cell') else nm)]+=1
        sh=m.geom(pre+'shelf').id; rel=d.xpos[b]-d.geom_xpos[sh]; Rp=d.xmat[b].reshape(3,3)
        rails=[d.geom_xpos[m.geom(pre+'dunnage%d'%k).id][0]-d.geom_xpos[sh][0] for k in (0,1)]
        rows.append(dict(seated=bool(o['accepted']),on=tuple(sorted(sup)),x=rel[0]*1000,y=rel[1]*1000,z=rel[2]*1000,roll=float(np.degrees(np.arcsin(np.clip(Rp[2,2],-1,1)))),pitch=float(np.degrees(np.arcsin(np.clip(Rp[2,0],-1,1)))),yaw=float(np.degrees(np.arctan2(Rp[0,0],Rp[1,0]))),ang=o['angular_error_deg'],pos=o['position_error_mm'],rails=rails))
print('released top-row back doors that did not fall:',len(rows),'seated',sum(r['seated'] for r in rows),'| rail positions sideways from the shelf centre (mm):',np.round(np.array(rows[0]['rails'])*1000).tolist())
for seated in (True,False):
    r=[x for x in rows if x['seated']==seated]; c=collections.Counter(x['on'] for x in r)
    f=lambda k:'%5.0f (%4.0f to %4.0f)'%(np.median([x[k] for x in r]),*np.percentile([x[k] for x in r],[25,75]))
    print('seated' if seated else 'NOT seated','n=%d'%len(r),'| sideways %s mm, depth %s mm, height %s mm | roll %s, nose pitch %s, yaw %s deg | scorer errors: position %s mm, angle %s deg'%(f('x'),f('y'),f('z'),f('roll'),f('pitch'),f('yaw'),f('pos'),f('ang')))
    for k,v in c.most_common(6): print('     rests on',list(k),v)
