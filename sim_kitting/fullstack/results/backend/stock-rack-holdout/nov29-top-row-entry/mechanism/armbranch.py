"""Scorer-side diagnosis: the right arm's joint configuration at fixed moments of each transfer (end of the walk to
the source, hand closing on the part, start of insertion), for every attempted part of the registered fi orders,
against the outcome. Tests whether the arm reaches the same hand pose in different joint configurations in orders."""
import json,sys,collections
import numpy as np, mujoco
Hd='/home/r2r/.local/share/reel-to-real/exam-2026-validation/sim_kitting/fullstack/results/backend/stock-rack-holdout/'
R='/home/r2r/.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard/'
runs=[]
for st,arm in (('dec02-orders-row-families','rowfamily'),('dec02-orders-sidestep','control')):
    p=json.load(open(Hd+st+'/protocol.json'))
    for c in p['cases']: runs.append(R+f"{p['arms'][arm]}-{c['seed']}-head-wrist-rgbd-shipment")
J=['right_shoulder_pitch_joint','right_shoulder_roll_joint','right_shoulder_yaw_joint','right_elbow_joint','right_wrist_roll_joint','right_wrist_pitch_joint','right_wrist_yaw_joint','waist_yaw_joint','waist_roll_joint','waist_pitch_joint']
rows=[];adr=None
for f in runs:
    sc=json.load(open(f+'/onboard-score.json')); tr=np.load(f+'/trajectory.npz',allow_pickle=True); q=tr['qpos']; ph=np.array([str(v) for v in tr['phase']]); oi=tr['order_index']
    if adr is None:
        m=mujoco.MjModel.from_xml_path(f+'/scene.xml'); adr=[int(m.jnt_qposadr[m.joint(n).id]) for n in J]
        print('score keys',sorted(sc['by_order'][0])[:40])
    for n,o in enumerate(sc['by_order']):
        if not o['attempted']: continue
        r=dict(n=n,fam=o['family'][:4],row=o['source']//5,ok=bool(o.get('unaided',o['accepted'])),seated=bool(o['accepted']))
        for key,phase,where in (('walk','walk_to_source','end'),('close','close','start'),('insert','insert','start'),('carry','carry','end')):
            idx=np.where((oi==n)&(ph==phase))[0]
            r[key]=None if len(idx)==0 else np.degrees(q[idx[-1] if where=='end' else idx[0]][adr])
        rows.append(r)
print('parts',len(rows))
for key in ('walk','close','insert'):
    print('=== arm at',key,'(deg): median [10th..90th percentile] per joint, by family; first part of an order shown separately')
    for fam in ('lh_u','uppe','back'):
        for label,sel in (('first',lambda r:r['n']==0),('later',lambda r:r['n']>0)):
            A=np.array([r[key] for r in rows if r['fam']==fam and sel(r) and r[key] is not None])
            if len(A)<3: continue
            print('  %s %-5s n=%3d '%(fam,label,len(A))+' '.join('%s %4.0f[%4.0f..%4.0f]'%(J[i].replace('right_','').replace('_joint','')[:9],np.median(A[:,i]),*np.percentile(A[:,i],[10,90])) for i in range(7)))
# outcome against distance from the family's typical configuration at the grasp
print('=== outcome against how far the arm configuration at hand-close is from the family median (largest joint deviation, deg)')
for fam in ('lh_u','uppe','back'):
    S=[r for r in rows if r['fam']==fam and r['close'] is not None]; A=np.array([r['close'][:7] for r in S]); med=np.median(A,0); dev=np.abs(A-med).max(1)
    for lo,hi in ((0,8),(8,20),(20,45),(45,400)):
        k=[S[i] for i in range(len(S)) if lo<=dev[i]<hi]
        if k: print('  %s deviation %3d-%3d: n=%3d seated %2d unaided %2d'%(fam,lo,hi,len(k),sum(r['seated'] for r in k),sum(r['ok'] for r in k)))
np.save('armbranch_rows.npy',np.array(rows,dtype=object),allow_pickle=True)
