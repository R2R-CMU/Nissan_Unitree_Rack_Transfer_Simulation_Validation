"""Scorer-side: at the moment the hand opens at the destination, where the robot stands and where the hand is
relative to the pocket, single transfers against orders, seated against not. Also the outcome split by family."""
import json,os,collections,numpy as np,mujoco
Hd='/home/r2r/.local/share/reel-to-real/exam-2026-validation/sim_kitting/fullstack/results/backend/stock-rack-holdout/'
R='/home/r2r/.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard/'
def rows_of(f,sc,label):
    tr=np.load(f+'/trajectory.npz',allow_pickle=True); q=tr['qpos']; ph=np.array([str(v) for v in tr['phase']]); oi=tr['order_index']
    m=mujoco.MjModel.from_xml_path(f+'/scene.xml'); d=mujoco.MjData(m); out=[]
    for n,o in enumerate(sc['by_order']):
        if not o['attempted']: continue
        idx=np.where((oi==n)&(ph=='open'))[0]
        if not len(idx): continue
        d.qpos[:]=q[idx[0]]; mujoco.mj_kinematics(m,d)
        sh=m.geom('target_cell%02d_shelf'%o['destination']).id; S=d.geom_xmat[sh].reshape(3,3); c=d.geom_xpos[sh]
        pel=S.T@(d.xpos[m.body('pelvis').id]-c); hand=S.T@(d.xpos[m.body('right_wrist_yaw_link').id]-c); part=S.T@(d.xpos[m.body('part_%02d'%o['source']).id]-c)
        Rp=d.xmat[m.body('pelvis').id].reshape(3,3); yaw=np.degrees(np.arctan2((S.T@Rp)[1,0],(S.T@Rp)[0,0]))
        out.append(dict(set=label,fam=o['family'][:4],first=n==0,seated=bool(o['accepted']),drop=bool(o['drop']),pel=pel*1000,hand=hand*1000,part=part*1000,yaw=yaw,dst=o['destination']))
    return out
rows=[]
for l in open(Hd+'nov29-top-row-entry/pilots.jsonl'):
    r=json.loads(l)
    if 'shipment' in r['run'] or not any(k in r['run'] for k in ('opentop-fi','settle-fk','guarded-fl','stallguard-fm')): continue
    f=R+r['run']
    if os.path.exists(f+'/trajectory.npz'): rows+=rows_of(f,json.load(open(f+'/onboard-score.json')),'singles')
for st in ('dec03-orders-arm-posture','dec03-orders-posture-trim'):
    p=json.load(open(Hd+st+'/protocol.json'))
    for arm,c in p['arms'].items():
        for k in p['cases']:
            f=R+f"{c}-{k['seed']}-head-wrist-rgbd-shipment"; rows+=rows_of(f,json.load(open(f+'/onboard-score.json')),'orders '+c.replace('stock-',''))
ax=np.argmax(np.abs(np.array([r['pel'] for r in rows]).mean(0)))  # axis pointing out of the rack = largest mean pelvis offset
print('shelf-frame axes: pelvis mean offset (mm)',np.round(np.array([r['pel'] for r in rows]).mean(0)).tolist(),'-> out-of-rack axis',ax)
side=[a for a in (0,1) if a!=ax][0]
for fam in ('back','uppe','lh_u'):
    print('==',fam,'(sideways = shelf axis %d; values mm: median [10..90th pct])'%side)
    for s in sorted(set(r['set'] for r in rows)):
        for lab,sel in (('seated',lambda r:r['seated']),('not seated',lambda r:not r['seated'])):
            k=[r for r in rows if r['set']==s and r['fam']==fam and sel(r)]
            if len(k)<3: continue
            g=lambda key,a: '%4.0f [%4.0f..%4.0f]'%(np.median([r[key][a] for r in k]),*np.percentile([r[key][a] for r in k],[10,90]))
            print('  %-28s %-10s n=%3d | pelvis sideways %s out %s | hand sideways %s depth %s height %s | part sideways %s | pelvis yaw %4.1f (sd %.1f)'%(s,lab,len(k),g('pel',side),g('pel',ax),g('hand',side),g('hand',ax),g('hand',2),g('part',side),np.median([r['yaw'] for r in k]),np.std([r['yaw'] for r in k])))
