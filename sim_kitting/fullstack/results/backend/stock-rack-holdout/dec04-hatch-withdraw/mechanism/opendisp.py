"""During 'open' (orders + lanes, hatches and back doors, adopted controller): per-axis displacement in target-rack-local
coordinates (mm; x = depth into the pocket, + deeper; y lateral; z up) of the part and of the hand site grasp_center, from
the first 'open' tick to the last 'open' tick; plus release height h (from leave.json). Scorer-side."""
import json,glob,numpy as np,mujoco,collections,statistics as st
from sim_kitting.fullstack import compact_cell as C
L=json.load(open('leave.json'))
R='/home/r2r/.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard/'
FAM={'upper_hatch_finisher':'hatch','back_door_finisher':'backdoor'}
cases=[]
for r in json.load(open('/home/r2r/.local/share/reel-to-real/exam-2026-validation/sim_kitting/fullstack/results/backend/stock-rack-holdout/dec03-s11-pillar-drag/mechanism/gh-where.json')):
    if r['family'] in FAM: cases.append(('order',R+r['run'],r['n'],FAM[r['family']],bool(r['accepted'] and not r['help']),r['part'],r['destination']))
for f in sorted(glob.glob(R+'stock-posture3-gh-*-lane')):
    try: o=json.load(open(f+'/onboard-score.json'))['by_order'][0]
    except Exception: continue
    fam={3:'hatch',6:'hatch',9:'hatch',12:'hatch',15:'hatch',1:'backdoor',4:'backdoor',7:'backdoor',10:'backdoor',13:'backdoor'}.get(o.get('source'))
    if fam: cases.append(('lane',f,0,fam,bool(o['accepted'] and not (o.get('robot_requested_help') or o.get('operator_intervention'))),None,None))
out=[];cache={}
for kind,f,n,fam,ok,part,dest in cases:
    if f not in cache:
        t=np.load(f+'/trajectory.npz',allow_pickle=True); cache={f:(t,mujoco.MjModel.from_xml_path(f+'/scene.xml'))}
    t,m=cache[f]; d=mujoco.MjData(m); ph=np.array([str(v) for v in t['phase']]); oi=t['order_index']; q=t['qpos']
    sel=oi==n; op=np.where(sel&(ph=='open'))[0]; wd=np.where(sel&(ph=='withdraw'))[0]
    if not len(op) or not len(wd): continue
    if part is None:
        ap=np.array([str(v) for v in t['active_part']]); part=collections.Counter(ap[sel]).most_common(1)[0][0]
    b=m.body(part).id; s=m.site('grasp_center').id
    def at(i):
        d.qpos[:]=q[i]; mujoco.mj_kinematics(m,d); return C.local('target',d.xpos[b]),C.local('target',d.site_xpos[s])
    p0,h0=at(op[0]); p1,h1=at(op[-1])
    out.append(dict(kind=kind,fam=fam,ok=ok,dest=dest,part=1000*(p1-p0),hand=1000*(h1-h0)))
assert len(out)==len(L),(len(out),len(L))
for o,l in zip(out,L): o['h']=l['h']
json.dump(out,open('opendisp.json','w'),indent=1,default=lambda a:[round(float(v),1) for v in a])
for fam in ('hatch','backdoor'):
  for kind in ('order','lane'):
    for ok in (True,False):
        g=[o for o in out if o['fam']==fam and o['kind']==kind and o['ok']==ok]
        if not g: continue
        med=lambda k,i: st.median([o[k][i] for o in g])
        print(f"{fam:8s} {kind:5s} {'PLACED' if ok else 'LOST  '} n={len(g):2d} | hand x{med('hand',0):+5.0f} y{med('hand',1):+4.0f} z{med('hand',2):+4.0f} | part x{med('part',0):+5.0f} y{med('part',1):+4.0f} z{med('part',2):+4.0f} | part out >20 mm {sum(o['part'][0]<-20 for o in g):2d} (hand out >20 among them {sum(o['part'][0]<-20 and o['hand'][0]<-20 for o in g)}) | hand out >20 {sum(o['hand'][0]<-20 for o in g)}")
# release height v outward, back doors, orders
bd=[o for o in out if o['fam']=='backdoor' and o['kind']=='order']
for lo,hi in ((-99,80),(80,90),(90,100),(100,999)):
    g=[o for o in bd if lo<=o['h']<hi]
    print('backdoor orders h %d..%d: n=%d placed %d, part out>20 %d'%(lo,hi,len(g),sum(o['ok'] for o in g),sum(o['part'][0]<-20 for o in g)))
