"""Ceiling for any localization fix (scorer-side): door position at the first tick of hand-open, in the target-rack
frame relative to the pocket centre; with perfect localization the controller would have put the true hand where it
believed it was, so the door would have been at (true + (sensed hand - true hand)). Count lost doors whose corrected
position falls inside the box spanned (10th-90th percentile) by seated doors' actual positions."""
import json,glob,sys,collections,numpy as np,mujoco
sys.path.insert(0,'/home/r2r/.local/share/reel-to-real/onboard-frozen-stock-posture3-gh')
from sim_kitting.fullstack import compact_cell as C
R='/home/r2r/.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard/'
rows=[]
for f in sorted(glob.glob(sys.argv[1])):
    D=json.load(open(f)); L=D['log']; run=D['run']; sc=json.load(open(R+run+'/onboard-score.json'))
    t=np.load(R+run+'/trajectory.npz',allow_pickle=True); tm=t['time']; Q=t['qpos']; ap=np.array([str(v) for v in t['active_part']]); oi=t['order_index']
    m=mujoco.MjModel.from_xml_path(R+run+'/scene.xml'); d=mujoco.MjData(m); sid=m.site('grasp_center').id
    adr={m.body(m.jnt_bodyid[j]).name:int(m.jnt_qposadr[j]) for j in range(m.njnt) if m.jnt_type[j]==0}
    for n in sorted({e['order'] for e in L}):
        o=sc['by_order'][n]
        if o['family']!='back_door_finisher': continue
        op=[e for e in L if e['order']==n and e['phase']=='open']
        if not op: continue
        e=op[0]; i=int(np.argmin(abs(tm-e['simtime'])))
        part=collections.Counter(ap[oi==n]).most_common(1)[0][0]; a=adr[part]
        d.qpos[:]=Q[i]; mujoco.mj_kinematics(m,d); ht=d.site_xpos[sid].copy()
        q4=Q[i].copy(); q4[:7]=e['base']; d.qpos[:]=q4; mujoco.mj_kinematics(m,d); hs=d.site_xpos[sid].copy()
        cen=C.local('target',C.world('target',C.cell('target',o['destination']-1)))
        door=C.local('target',Q[i,a:a+3])-cen
        err=C.local('target',hs)-C.local('target',ht)
        rows.append(dict(dest=o['destination'],acc=bool(o['accepted']),door=door*1000,fixed=(door+err)*1000))
import json as _j
_j.dump([dict(dest=r['dest'],acc=r['acc'],door=list(map(float,r['door'])),fixed=list(map(float,r['fixed']))) for r in rows],open(sys.argv[2],'w'))
for d_ in (1,3,5):
    for a in (True,False):
        X=np.array([r['door'] for r in rows if r['dest']==d_ and r['acc']==a])
        if len(X): print('D%d %-6s n=%2d door offset at hand-open (depth, lateral, height mm) median %s  sd %s'%(d_,'seated' if a else 'lost',len(X),np.median(X,0).round(1),X.std(0).round(1)))
