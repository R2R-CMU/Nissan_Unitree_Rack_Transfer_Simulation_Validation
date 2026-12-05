"""Single transfers (glob of run dirs): per run whose hatch reached 'open' and 'withdraw': part and hand (grasp_center)
depth change during 'open' (target-local x, mm, + into the pocket; first to last 'open' tick), share of 'open' ticks with
any robot-hand contact on the target rack (not the part), and outcome. Definition as mechanism/opendisp.py. Scorer-side.
Usage: lanedisp.py '<glob>' [out.json]"""
import sys,json,glob,numpy as np,mujoco,collections,statistics as st
from sim_kitting.fullstack import compact_cell as C
rows=[]
for f in sorted(glob.glob(sys.argv[1])):
    try: o=json.load(open(f+'/onboard-score.json'))['by_order'][0]
    except Exception as e: rows.append(dict(run=f.split('/')[-1],error='no score')); continue
    t=np.load(f+'/trajectory.npz',allow_pickle=True); ph=np.array([str(v) for v in t['phase']]); q=t['qpos']
    op=np.where(ph=='open')[0]; wd=np.where(ph=='withdraw')[0]
    base=dict(run=f.split('/')[-1],ok=bool(o['accepted'] and not (o.get('robot_requested_help') or o.get('operator_intervention'))),stop=o['stop'])
    if not len(op) or not len(wd): rows.append(dict(base,reached_open=False)); continue
    m=mujoco.MjModel.from_xml_path(f+'/scene.xml'); d=mujoco.MjData(m)
    ap=np.array([str(v) for v in t['active_part']]); b=m.body(collections.Counter(ap).most_common(1)[0][0]).id
    root=m.body_rootid[m.jnt_bodyid[0]]; sid=m.site('grasp_center').id; tc=m.body('target_cart').id
    def at(i,contact=False):
        d.qpos[:]=q[i]; (mujoco.mj_forward if contact else mujoco.mj_kinematics)(m,d)
        rack=False
        if contact:
            for c in d.contact[:d.ncon]:
                b1,b2=m.geom_bodyid[c.geom1],m.geom_bodyid[c.geom2]
                if (m.body_rootid[b1]==root and m.body_rootid[b2]==m.body_rootid[tc]) or (m.body_rootid[b2]==root and m.body_rootid[b1]==m.body_rootid[tc]): rack=True
        return C.local('target',d.xpos[b])[0],C.local('target',d.site_xpos[sid])[0],rack
    p0,h0,_=at(op[0]); p1,h1,_=at(op[-1]); rk=np.mean([at(i,True)[2] for i in op])
    rows.append(dict(base,reached_open=True,part_dx=1000*(p1-p0),hand_dx=1000*(h1-h0),rack_touch=float(rk)))
if len(sys.argv)>2: json.dump(rows,open(sys.argv[2],'w'),indent=1)
r=[x for x in rows if x.get('reached_open')]
for x in rows: print(x['run'][:48],x.get('ok'),x.get('stop','')[:24],*(('part %+5.0f hand %+5.0f rack %3.0f%%'%(x['part_dx'],x['hand_dx'],100*x['rack_touch']),) if x.get('reached_open') else ('-',)))
if r: print('n=%d reached open of %d; placed %d of %d; part dx median %+.1f; outward>20 %d; hand dx median %+.1f; rack touch median %.0f%%'%(len(r),len(rows),sum(bool(x.get('ok')) for x in rows),len(rows),st.median([x['part_dx'] for x in r]),sum(x['part_dx']<-20 for x in r),st.median([x['hand_dx'] for x in r]),100*st.median([x['rack_touch'] for x in r])))
