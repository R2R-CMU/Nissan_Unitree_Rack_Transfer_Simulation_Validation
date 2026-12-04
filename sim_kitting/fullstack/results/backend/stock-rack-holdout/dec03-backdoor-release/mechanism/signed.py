"""Signed breakdown of the door's miss at the first tick of hand-open, rack frame (depth, lateral, height), mm:
door - pocket centre = (sensed hand - goal) + (true hand - sensed hand) + (door - true hand) + rest,
rest = goal relative to the pocket centre less the nominal grip offset. Sensed hand and goal are both in the robot's
map frame (assumed axis-aligned with the world; differences only). Placements with the door >100 mm from the pocket
are dropped. Usage: signed.py <stall glob> <label>"""
import json,glob,sys,collections,numpy as np,mujoco
sys.path.insert(0,'/home/r2r/.local/share/reel-to-real/onboard-frozen-stock-posture3-gh')
from sim_kitting.fullstack import compact_cell as C
R='/home/r2r/.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard/'
Rk=C.rz(C.YAW['target']); vec=lambda v: np.asarray(v)@Rk
rows=[]; dropped=[]
for f in sorted(glob.glob(sys.argv[1])):
    D=json.load(open(f)); L=D['log']; run=D['run']; sc=json.load(open(R+run+'/onboard-score.json'))
    t=np.load(R+run+'/trajectory.npz',allow_pickle=True); tm=t['time']; Q=t['qpos']; ap=np.array([str(v) for v in t['active_part']]); oi=t['order_index']
    m=mujoco.MjModel.from_xml_path(R+run+'/scene.xml'); d=mujoco.MjData(m); sid=m.site('grasp_center').id
    adr={m.body(m.jnt_bodyid[j]).name:int(m.jnt_qposadr[j]) for j in range(m.njnt) if m.jnt_type[j]==0}
    for n in sorted({e['order'] for e in L}):
        o=sc['by_order'][n]
        if o['family']!='back_door_finisher' or o['destination']>5: continue
        op=[e for e in L if e['order']==n and e['phase']=='open']
        if not op: continue
        e=op[0]; i=int(np.argmin(abs(tm-e['simtime']))); part=collections.Counter(ap[oi==n]).most_common(1)[0][0]; a=adr[part]
        d.qpos[:]=Q[i]; mujoco.mj_kinematics(m,d); ht=d.site_xpos[sid].copy()
        q4=Q[i].copy(); q4[:7]=e['base']; d.qpos[:]=q4; mujoco.mj_kinematics(m,d); hs=d.site_xpos[sid].copy()
        cen=C.world('target',C.cell('target',o['destination']-1))
        door=vec(Q[i,a:a+3]-cen)*1000
        if np.abs(door).max()>100: dropped.append((run[-30:],n)); continue
        A=(np.array(e['hand'])-np.array(e['place'])-[0,0,.003])*1000   # both already rack-local (_in_map = local(station))
        B=vec(ht-hs)*1000; G=vec(Q[i,a:a+3]-ht)*1000
        goal=(np.array(e['place'])+[0,0,.003]-C.cell('target',o['destination']-1))*1000
        rows.append(dict(dest=o['destination'],acc=bool(o['accepted']),door=door,A=A,B=B,G=G,goal=goal,rest=door-A-B-G-goal))
print(sys.argv[2],'dropped',dropped)
for dst in (1,2,3,4,5):
    for acc in (True,False):
        X=[r for r in rows if r['dest']==dst and r['acc']==acc]
        if not X: continue
        md=lambda k: np.median(np.array([r[k] for r in X]),0)
        print('%s D%d %-6s n=%2d door %s = goal-centre %s + sensed-goal %s + true-sensed %s + door-hand %s'%(sys.argv[2],dst,'seated' if acc else 'lost',len(X),*(np.round(md(k),1) for k in ('door','goal','A','B','G'))))
