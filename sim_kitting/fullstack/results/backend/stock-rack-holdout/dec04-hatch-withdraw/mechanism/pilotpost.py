"""POST HOC on the registered pilot and the test bed (not part of any test). Per single transfer that reached 'open':
right hand/wrist links (not other robot bodies) touching the target cart during 'open' (share of ticks); part depth change
from first 'open' tick to end of withdraw and to the last tick of the run; part tilt change over the same span (deg); score
pos_mm/ang; outward>20 mm during 'open' v placed. Usage: pilotpost.py '<glob>'"""
import sys,json,glob,numpy as np,mujoco,collections,statistics as st
from sim_kitting.fullstack import compact_cell as C
rows=[]
for f in sorted(glob.glob(sys.argv[1])):
    try: o=json.load(open(f+'/onboard-score.json'))['by_order'][0]
    except Exception: continue
    t=np.load(f+'/trajectory.npz',allow_pickle=True); ph=np.array([str(v) for v in t['phase']]); q=t['qpos']
    op=np.where(ph=='open')[0]; wd=np.where(ph=='withdraw')[0]
    if not len(op) or not len(wd): continue
    m=mujoco.MjModel.from_xml_path(f+'/scene.xml'); d=mujoco.MjData(m)
    ap=np.array([str(v) for v in t['active_part']]); b=m.body(collections.Counter(ap).most_common(1)[0][0]).id
    tc=m.body_rootid[m.body('target_cart').id]
    hand={i for i in range(m.nbody) if m.body(i).name.startswith(('right_hand_','right_wrist'))}
    def at(i,contact=False):
        d.qpos[:]=q[i]; (mujoco.mj_forward if contact else mujoco.mj_kinematics)(m,d); hit=False
        if contact:
            for c in d.contact[:d.ncon]:
                b1,b2=m.geom_bodyid[c.geom1],m.geom_bodyid[c.geom2]
                if (b1 in hand and m.body_rootid[b2]==tc) or (b2 in hand and m.body_rootid[b1]==tc): hit=True
        return C.local('target',d.xpos[b])[0],d.xmat[b].reshape(3,3).copy(),hit
    x0,R0,_=at(op[0]); xo,_,_=at(op[-1]); xw,Rw,_=at(wd[-1]); xe,Re,_=at(len(q)-1)
    ang=lambda R:float(np.degrees(np.arccos(np.clip((np.trace(R0.T@R)-1)/2,-1,1))))
    rows.append(dict(run=f.split('/')[-1][:44],ok=bool(o['accepted'] and not (o.get('robot_requested_help') or o.get('operator_intervention'))),open_dx=1000*(xo-x0),wd_dx=1000*(xw-x0),end_dx=1000*(xe-x0),wd_tilt=ang(Rw),end_tilt=ang(Re),
                     hand_rack=float(np.mean([at(i,True)[2] for i in op])),pos_mm=o.get('pos_mm'),ang=o.get('ang')))
for k in (True,False):
    g=[r for r in rows if r['ok']==k]
    if not g: continue
    print('PLACED' if k else 'LOST  ','n=%2d | out>20 in open %2d | depth change to end of withdraw median %+.0f (out>20: %d) | tilt by end of withdraw median %.1f deg (>10: %d) | hand-rack contact in open median %.0f%%'%(
        len(g),sum(r['open_dx']<-20 for r in g),st.median([r['wd_dx'] for r in g]),sum(r['wd_dx']<-20 for r in g),st.median([r['wd_tilt'] for r in g]),sum(r['wd_tilt']>10 for r in g),100*st.median([r['hand_rack'] for r in g])))
