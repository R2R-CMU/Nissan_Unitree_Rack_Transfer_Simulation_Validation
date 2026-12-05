"""Unified readout, hatches and back doors, adopted controller, 16 orders + single transfers on disk. Per placement
that reached 'open': release state at the first open tick (height above the cell reference, lateral, mm); robot contact
on the last open tick; outward displacement (toward the pocket mouth, target-local -x, mm) from the first open tick to
the end of withdraw; the first tick after the first open tick where the part is > 30 mm from its open position
('leave'): phase there, whether the robot touched the part within 0.2 s before; outcome and scorer pos_mm/ang.
Same sampling everywhere (every tick for contact checks in 'open'; every 2nd tick for leave search). Scorer-side."""
import json,glob,numpy as np,mujoco,collections,statistics as st
from sim_kitting.fullstack import compact_cell as C
R='/home/r2r/.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard/'
FAM={'upper_hatch_finisher':'hatch','back_door_finisher':'backdoor'}
cases=[]
for r in json.load(open('/home/r2r/.local/share/reel-to-real/exam-2026-validation/sim_kitting/fullstack/results/backend/stock-rack-holdout/dec03-s11-pillar-drag/mechanism/gh-where.json')):
    if r['family'] in FAM: cases.append(('order',R+r['run'],r['n'],r['destination'],FAM[r['family']],bool(r['accepted'] and not r['help']),r['pos_mm'],r['ang'],r['stop'],r['part']))
for f in sorted(glob.glob(R+'stock-posture3-gh-*-lane')):
    try: o=json.load(open(f+'/onboard-score.json'))['by_order'][0]
    except Exception: continue
    fam={3:'hatch',6:'hatch',9:'hatch',12:'hatch',15:'hatch',1:'backdoor',4:'backdoor',7:'backdoor',10:'backdoor',13:'backdoor'}.get(o.get('source'))
    if fam: cases.append(('lane',f,0,o.get('destination'),fam,bool(o['accepted'] and not (o.get('robot_requested_help') or o.get('operator_intervention'))),o.get('pos_mm'),o.get('ang'),o['stop'],None))
out=[];cache={}
for kind,f,n,dest,fam,ok,pm,an,stop,part in cases:
    if f not in cache:
        t=np.load(f+'/trajectory.npz',allow_pickle=True); cache={f:(t,mujoco.MjModel.from_xml_path(f+'/scene.xml'))}
    t,m=cache[f]; d=mujoco.MjData(m); ph=np.array([str(v) for v in t['phase']]); oi=t['order_index']; q=t['qpos']; tm=t['time']
    sel=oi==n; op=np.where(sel&(ph=='open'))[0]; wd=np.where(sel&(ph=='withdraw'))[0]
    if not len(op) or not len(wd): continue
    if part is None:
        ap=np.array([str(v) for v in t['active_part']]); part=collections.Counter(ap[sel]).most_common(1)[0][0]
    b=m.body(part).id; root=m.body_rootid[m.jnt_bodyid[0]]
    def at(i,contact=False):
        d.qpos[:]=q[i]; (mujoco.mj_forward if contact else mujoco.mj_kinematics)(m,d)
        hit=contact and any(b in (m.geom_bodyid[c.geom1],m.geom_bodyid[c.geom2]) and m.body_rootid[m.geom_bodyid[c.geom1] if m.geom_bodyid[c.geom2]==b else m.geom_bodyid[c.geom2]]==root for c in d.contact[:d.ncon])
        return d.xpos[b].copy(),hit
    p0,_=at(op[0]); dst=(dest-1) if kind=='order' else dest
    rel=1000*(C.local('target',p0)-C.cell('target',dst)) if dst is not None else np.full(3,np.nan)
    _,last=at(op[-1],True); pe,_=at(wd[-1])
    outward=-1000*(C.local('target',pe)-C.local('target',p0))[0]
    leave=None
    for i in range(op[0],len(q),2):
        if oi[i]!=n and kind=='order': break
        p,_=at(i)
        if np.linalg.norm(p-p0)>.03:
            touched=any(at(j,True)[1] for j in range(max(op[0],i-10),i+1,2))
            leave=(str(ph[i]),touched,round(float(tm[i]-tm[op[0]]),2)); break
    out.append(dict(kind=kind,fam=fam,ok=ok,stop=stop,pos_mm=pm,ang=an,h=float(rel[2]),lat=float(rel[1]),last=bool(last),outward=float(outward),leave=leave))
json.dump(out,open('leave.json','w'),indent=1)
for fam in ('hatch','backdoor'):
  for kind in ('order','lane'):
    s=[o for o in out if o['fam']==fam and o['kind']==kind]
    for ok in (True,False):
        g=[o for o in s if o['ok']==ok]
        if not g: continue
        lv=collections.Counter((o['leave'][0],'touched' if o['leave'][1] else 'untouched') if o['leave'] else ('stayed',) for o in g)
        print(f"{fam:8s} {kind:5s} {'PLACED' if ok else 'LOST  '} n={len(g):2d} | on part at last open {sum(o['last'] for o in g):2d} | outward >20 mm {sum(o['outward']>20 for o in g):2d} | release height median {st.median([o['h'] for o in g]):+.0f} | left its spot: {dict(lv.most_common(6))}")
