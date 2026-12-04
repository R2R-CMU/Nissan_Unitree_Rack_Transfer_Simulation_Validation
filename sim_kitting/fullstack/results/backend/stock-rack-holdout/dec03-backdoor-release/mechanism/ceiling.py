"""Ceiling for any localization fix (scorer-side): door position at the first tick of hand-open, in the target-rack
frame relative to the pocket centre; with perfect localization the controller would have put the true hand where it
believed it was, so the door would have been at (true + (sensed hand - true hand)). Count lost doors whose corrected
position falls inside the box spanned (10th-90th percentile) by seated doors' actual positions."""
import json,glob,sys,collections,numpy as np,mujoco
sys.path.insert(0,'/home/r2r/.local/share/reel-to-real/onboard-frozen-stock-posture3-gh')
from sim_kitting.fullstack import compact_cell as C
R='/home/r2r/.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard/'
rows=[]
for f in sorted(glob.glob('stock-posture3-gh-*.json')):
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
S=np.array([r['door'] for r in rows if r['acc']]); lo,hi=np.percentile(S,10,0),np.percentile(S,90,0)
print('seated doors at hand-open, 10-90%% box (depth, lateral, height mm): %s .. %s'%(lo.round(0),hi.round(0)))
inside=lambda p: bool(np.all(p>=lo) and np.all(p<=hi))
inside2=lambda p: bool(np.all(p[:2]>=lo[:2]) and np.all(p[:2]<=hi[:2]))
for d_ in (1,2,3,4,5,'all'):
    L=[r for r in rows if not r['acc'] and (d_=='all' or r['dest']==d_)]; Sd=[r for r in rows if r['acc'] and (d_=='all' or r['dest']==d_)]
    print('D%s lost %2d: inside box now %2d, after perfect localization %2d (planar only: now %2d, after %2d) | seated %2d: inside now %2d, after %2d'%(d_,len(L),sum(inside(r['door']) for r in L),sum(inside(r['fixed']) for r in L),sum(inside2(r['door']) for r in L),sum(inside2(r['fixed']) for r in L),len(Sd),sum(inside(r['door']) for r in Sd),sum(inside(r['fixed']) for r in Sd)))
