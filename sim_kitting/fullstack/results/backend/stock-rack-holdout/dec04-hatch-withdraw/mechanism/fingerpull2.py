"""Hatches, 16 adopted orders, corrected: per placement, the share of 'open' TICKS with any middle_0 contact (raw counts,
all links), part pose in the grasp_center frame at the first 'open' tick (mm, deg v placed median), and a per-tick
time course for hooked placements: part depth change, middle-finger joint angle, middle_0 contact. Thresholds
(40% of ticks, 15 mm) were chosen after seeing the earlier rows. Scorer-side."""
import json,numpy as np,mujoco,collections,statistics as st
from sim_kitting.fullstack import compact_cell as C
R='/home/r2r/.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard/'
rows=[r for r in json.load(open('/home/r2r/.local/share/reel-to-real/exam-2026-validation/sim_kitting/fullstack/results/backend/stock-rack-holdout/dec03-s11-pillar-drag/mechanism/gh-where.json')) if r['family']=='upper_hatch_finisher']
cache={};out=[]
for r in rows:
    f=R+r['run']
    if f not in cache:
        t=np.load(f+'/trajectory.npz',allow_pickle=True); cache={f:(t,mujoco.MjModel.from_xml_path(f+'/scene.xml'))}
    t,m=cache[f]; d=mujoco.MjData(m); ph=np.array([str(v) for v in t['phase']]); oi=t['order_index']; q=t['qpos']; tm=t['time']
    op=np.where((oi==r['n'])&(ph=='open'))[0]
    if not len(op) or not np.any((oi==r['n'])&(ph=='withdraw')): continue
    b=m.body(r['part']).id; root=m.body_rootid[m.jnt_bodyid[0]]; sid=m.site('grasp_center').id
    mj=[m.jnt_qposadr[j] for j in range(m.njnt) if m.joint(j).name.startswith('right_hand_middle')]
    ticks=collections.Counter(); course=[]
    for k,i in enumerate(op):
        d.qpos[:]=q[i]; mujoco.mj_forward(m,d); here=set()
        for c in d.contact[:d.ncon]:
            b1,b2=m.geom_bodyid[c.geom1],m.geom_bodyid[c.geom2]
            o=b2 if b1==b else (b1 if b2==b else None)
            if o is not None and m.body_rootid[o]==root: here.add(m.body(o).name.replace('right_hand_','').replace('_link',''))
        for nm in here: ticks[nm]+=1
        if k==0:
            S=d.site_xmat[sid].reshape(3,3); inhand=1000*S.T@(d.xpos[b]-d.site_xpos[sid]); Rh=S.T@d.xmat[b].reshape(3,3); x0=C.local('target',d.xpos[b])[0]
        course.append((round(float(tm[i]-tm[op[0]]),2),round(1000*float(C.local('target',d.xpos[b])[0]-x0)),round(float(np.abs(q[i,mj]).sum()),2),'middle_0' in here))
    out.append(dict(ok=bool(r['accepted'] and not r['help']),dst=r['destination'],m0=ticks['middle_0']/len(op),inhand=inhand.tolist(),Rh=Rh.tolist(),course=course,
                    links={k:round(v/len(op),2) for k,v in ticks.items()}))
ref=np.array([o['Rh'] for o in out if o['ok']]).mean(0); U,_,Vt=np.linalg.svd(ref); ref=U@Vt
for o in out: o['rot_dev']=float(np.degrees(np.arccos(np.clip((np.trace(ref.T@np.array(o['Rh']))-1)/2,-1,1))))
json.dump(out,open('fingerpull2.json','w'),indent=1)
for hooked in (True,False):
  for ok in (True,False):
    g=[o for o in out if (o['m0']>=.4)==hooked and o['ok']==ok]
    if g: print('hooked' if hooked else 'not hooked','placed' if ok else 'LOST','n=%d | part in hand at first open tick (grasp frame, mm) median x%+.0f y%+.0f z%+.0f | rotation from placed mean, median %.1f deg'%(len(g),*np.median([o['inhand'] for o in g],0),st.median([o['rot_dev'] for o in g])))
print('ticks with middle_0, all placements: placed',sorted(round(o['m0'],2) for o in out if o['ok'])[-12:],'lost',sorted(round(o['m0'],2) for o in out if not o['ok']))
for o in [o for o in out if o['m0']>=.4 and not o['ok']][:4]:
    print('course D%02d'%o['dst'],o['course'][::4])
