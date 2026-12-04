"""Scorer-side diagnosis: what is different about the robot at the end of walk_to_source for the first part of an
order versus later parts (posture, pelvis attitude, leg commands)? Registered orders of stock-opentop-fi."""
import json,sys
import numpy as np, mujoco
Hd='/home/r2r/.local/share/reel-to-real/exam-2026-validation/sim_kitting/fullstack/results/backend/stock-rack-holdout/'
R='/home/r2r/.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard/'
runs=[]
for st,arm in (('dec02-orders-row-families','rowfamily'),('dec02-orders-sidestep','control')):
    p=json.load(open(Hd+st+'/protocol.json'))
    for c in p['cases']: runs.append(R+f"{p['arms'][arm]}-{c['seed']}-head-wrist-rgbd-shipment")
first=[];later=[];names=None;an=None
for f in runs:
    tr=np.load(f+'/trajectory.npz',allow_pickle=True); q=tr['qpos']; c=tr['ctrl']; ph=np.array([str(v) for v in tr['phase']]); oi=tr['order_index']
    if names is None:
        m=mujoco.MjModel.from_xml_path(f+'/scene.xml')
        names=[(m.joint(j).name,int(m.jnt_qposadr[j])) for j in range(m.njnt) if m.jnt_type[j]==3 and not m.joint(j).name.startswith(('part','source','target'))]
        an=[(m.actuator(a).name,a) for a in range(m.nu)]
        root=[int(m.jnt_qposadr[j]) for j in range(m.njnt) if m.jnt_type[j]==0][0]
    for n in sorted(set(oi)):
        idx=np.where((oi==n)&(ph=='walk_to_source'))[0]
        if len(idx)<50: continue
        w=idx[-25:]   # last half second or so of the walk
        quat=q[w,root+3:root+7].mean(0); quat/=np.linalg.norm(quat); a,b,cq,d=quat
        roll=np.degrees(np.arctan2(2*(a*b+cq*d),1-2*(b*b+cq*cq))); pitch=np.degrees(np.arcsin(np.clip(2*(a*cq-d*b),-1,1)))
        row=dict(j=np.array([q[w,adr].mean() for _,adr in names]),c=np.array([c[w,a_].mean() for _,a_ in an]),roll=roll,pitch=pitch,z=q[w,root+2].mean())
        (first if n==0 else later).append(row)
print('first parts',len(first),'later parts',len(later))
for k in ('roll','pitch','z'):
    a=np.array([r[k] for r in first]); b=np.array([r[k] for r in later]); print('pelvis %-5s first %7.3f +- %.3f | later %7.3f +- %.3f'%(k,a.mean(),a.std(),b.mean(),b.std()))
J1=np.array([r['j'] for r in first]); J2=np.array([r['j'] for r in later])
d=J2.mean(0)-J1.mean(0); s=np.sqrt((J1.var(0)+J2.var(0))/2)+1e-4
print('joints with the largest first-vs-later difference (deg; difference / pooled spread):')
for i in np.argsort(-np.abs(d))[:16]: print('  %-34s first %7.2f later %7.2f diff %6.2f  (%.1f sd; later spread %.2f)'%(names[i][0],np.degrees(J1[:,i].mean()),np.degrees(J2[:,i].mean()),np.degrees(d[i]),d[i]/s[i],np.degrees(J2[:,i].std())))
C1=np.array([r['c'] for r in first]); C2=np.array([r['c'] for r in later]); dc=C2.mean(0)-C1.mean(0)
print('commands with the largest difference:')
for i in np.argsort(-np.abs(dc))[:10]: print('  %-34s first %7.3f later %7.3f'%(an[i][0],C1[:,i].mean(),C2[:,i].mean()))
