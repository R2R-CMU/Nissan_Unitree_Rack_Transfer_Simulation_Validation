"""Hatch placements (16 adopted orders): per placement that reached 'open': part height above its cell (mm, cell index
fixed to 0-based) and tilt at the first tick of open; finger opening (sum of |right-hand joint angles|, rad) at the first
withdraw tick; robot contact with the part on the last open tick; time into withdraw and link of the first contact;
part displacement during withdraw (mm); scorer pos_mm/ang and outcome. Scorer-side."""
import json,numpy as np,mujoco,collections,statistics as st
from sim_kitting.fullstack import compact_cell as C
R='/home/r2r/.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard/'
rows=[r for r in json.load(open('/home/r2r/.local/share/reel-to-real/exam-2026-validation/sim_kitting/fullstack/results/backend/stock-rack-holdout/dec03-s11-pillar-drag/mechanism/gh-where.json')) if r['family']==__import__('sys').argv[1]]
cache={}; out=[]
for r in rows:
    f=R+r['run']
    if f not in cache:
        t=np.load(f+'/trajectory.npz',allow_pickle=True); cache={f:(t,mujoco.MjModel.from_xml_path(f+'/scene.xml'))}
    t,m=cache[f]; d=mujoco.MjData(m); ph=np.array([str(v) for v in t['phase']]); oi=t['order_index']; q=t['qpos']; tm=t['time']
    sel=oi==r['n']; op=np.where(sel&(ph=='open'))[0]; wd=np.where(sel&(ph=='withdraw'))[0]
    if not len(op) or not len(wd): continue
    b=m.body(r['part']).id; root=m.body_rootid[m.jnt_bodyid[0]]
    hj=[j for j in range(m.njnt) if m.joint(j).name.startswith('right_hand_')]; adr=[m.jnt_qposadr[j] for j in hj]
    g=C.cell('target',r['destination']-1)
    def state(i):
        d.qpos[:]=q[i]; mujoco.mj_forward(m,d)
        p=1000*(C.local('target',d.xpos[b])-g); z=d.xmat[b].reshape(3,3)
        touch=[m.body(m.geom_bodyid[c.geom1] if m.geom_bodyid[c.geom2]==b else m.geom_bodyid[c.geom2]).name for c in d.contact[:d.ncon]
               if b in (m.geom_bodyid[c.geom1],m.geom_bodyid[c.geom2]) and m.body_rootid[m.geom_bodyid[c.geom1] if m.geom_bodyid[c.geom2]==b else m.geom_bodyid[c.geom2]]==root]
        return p,touch
    p0,_=state(op[0]); _,tl=state(op[-1]); open_sum=float(np.abs(q[wd[0],adr]).sum())
    first=None
    for i in wd[::2]:
        _,tt=state(i)
        if tt: first=(tm[i]-tm[wd[0]],tt[0]); break
    p1,_=state(wd[-1])
    out.append(dict(ok=bool(r['accepted'] and not r['help']),dst=r['destination'],h_open=p0[2],x_open=p0[0],y_open=p0[1],fingers=open_sum,touch_last_open=bool(tl),
                    first=first,disp=float(np.linalg.norm(p1-p0)),pos_mm=r['pos_mm'],ang=r['ang'],stop=r['stop']))
json.dump(out,open('hw2-'+__import__('sys').argv[1]+'.json','w'),indent=1,default=str)
for o in sorted(out,key=lambda o:(o['ok'],o['disp'])):
    print('ok ' if o['ok'] else 'LOST','D%02d'%o['dst'],'open z%+4.0f x%+4.0f y%+4.0f | fingers %.2f | touch@last-open %d | first contact %s | moved %4.0f mm | pos %s ang %s'%(o['h_open'],o['x_open'],o['y_open'],o['fingers'],o['touch_last_open'],('%.2fs %s'%(o['first'][0],o['first'][1][11:])) if o['first'] else '-',o['disp'],o['pos_mm'],o['ang']))
for k in (True,False):
    s=[o for o in out if o['ok']==k]
    print('PLACED' if k else 'LOST','n=%d: open height median %+.0f; fingers median %.2f; touched on last open tick %d; first contact in withdraw %d; moved >20 mm %d'%(len(s),st.median([o['h_open'] for o in s]),st.median([o['fingers'] for o in s]),sum(o['touch_last_open'] for o in s),sum(o['first'] is not None for o in s),sum(o['disp']>20 for o in s)))
