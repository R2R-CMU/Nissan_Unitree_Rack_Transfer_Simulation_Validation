"""Hatch placements in the 16 adopted-controller orders (gh-where.json rows, family upper_hatch_finisher, reached
'open'): part position relative to its target cell (target-rack local, mm: depth x, lateral y, height z) at the first
tick of open and at the end of withdraw; robot-part contact (any robot body) during withdraw (share of sampled ticks,
and the robot bodies touched); outcome. Scorer-side."""
import json,numpy as np,mujoco,collections
from sim_kitting.fullstack import compact_cell as C
R='/home/r2r/.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard/'
rows=[r for r in json.load(open('/home/r2r/.local/share/reel-to-real/exam-2026-validation/sim_kitting/fullstack/results/backend/stock-rack-holdout/dec03-s11-pillar-drag/mechanism/gh-where.json')) if r['family']=='upper_hatch_finisher']
cache={}; out=[]
for r in rows:
    f=R+r['run']
    if f not in cache:
        t=np.load(f+'/trajectory.npz',allow_pickle=True)
        cache={f:(t,mujoco.MjModel.from_xml_path(f+'/scene.xml'))}
    t,m=cache[f]; d=mujoco.MjData(m); ph=np.array([str(v) for v in t['phase']]); oi=t['order_index']; q=t['qpos']
    sel=oi==r['n']; op=np.where(sel&(ph=='open'))[0]; wd=np.where(sel&(ph=='withdraw'))[0]
    if not len(op): continue
    b=m.body(r['part']).id; robot_root=m.body_rootid[m.jnt_bodyid[0]]
    g=C.cell('target',r['destination'])
    def pos(i):
        d.qpos[:]=q[i]; mujoco.mj_kinematics(m,d); return 1000*(C.local('target',d.xpos[b])-np.asarray(g))
    p0=pos(op[0]); p1=pos(wd[-1]) if len(wd) else p0*np.nan
    touch=0;n=0;bodies=collections.Counter()
    for i in wd[::5]:
        d.qpos[:]=q[i]; mujoco.mj_forward(m,d); n+=1; hit=False
        for c in d.contact[:d.ncon]:
            b1,b2=m.geom_bodyid[c.geom1],m.geom_bodyid[c.geom2]
            other=b2 if b1==b else (b1 if b2==b else None)
            if other is not None and m.body_rootid[other]==robot_root: hit=True; bodies[m.body(other).name]+=1
        touch+=hit
    ok=r['accepted'] and not r['help']
    out.append((ok,r['stop'],r['destination'],p0,p1,touch/max(n,1),bodies.most_common(2)))
for ok,stop,dst,p0,p1,tf,bd in sorted(out,key=lambda x:(x[0],x[2])):
    print('ok ' if ok else 'LOST','D%02d'%dst,'open x%+5.0f y%+5.0f z%+5.0f | after withdraw x%+5.0f y%+5.0f z%+5.0f | robot touch %3.0f%% %s | %s'%(*p0,*p1,100*tf,[b for b,_ in bd],stop[:24]))
for k in (True,False):
    s=[o for o in out if o[0]==k]
    print('PLACED' if k else 'LOST','n=%d'%len(s),'median at open x%+.0f y%+.0f z%+.0f'%tuple(np.median([o[3] for o in s],0)),'touch median %.0f%%'%(100*np.median([o[5] for o in s])))
