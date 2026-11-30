"""Scorer-side/offline kinematic study: (a) the hatch's in-hand orientation at extract in each run (euler xyz deg in hand frame);
(b) for runs that stopped with orientation_not_reached, does ANY right-arm + waist configuration within joint limits reach
the required hand orientation at the hand position used by successful runs (relative to the pelvis)? Multi-start damped IK."""
import sys,json,math
from pathlib import Path
import numpy as np, mujoco
def euler(R):
    return np.degrees([math.atan2(R[2,1],R[2,2]),-math.asin(np.clip(R[2,0],-1,1)),math.atan2(R[1,0],R[0,0])])
from sim_kitting.fullstack.compact_job import placement_rotation
from sim_kitting.fullstack.compact_cell import YAW
from sim_kitting.fullstack.physics import rz
H=Path('/home/r2r/.local/share/reel-to-real/exam-2026-validation/sim_kitting/fullstack/results/backend/stock-rack-holdout')
RUNS=Path('/home/r2r/.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard')
res=json.load(open(H/sys.argv[1]/'results.json')); arm=sys.argv[2]
A=rz(YAW['target']); rng=np.random.default_rng(0)
def ang(A_,B): return math.degrees(math.acos(np.clip((np.trace(A_.T@B)-1)/2,-1,1)))
cases=[]
for x in res['rows']:
    if x['arm']!=arm or x['family']!='Hatch': continue
    f=RUNS/x['run']; tr=np.load(f/'trajectory.npz',allow_pickle=True); ph=[str(v) for v in tr['phase']]
    first={}; last={}
    for i,p in enumerate(ph): first.setdefault(p,i); last[p]=i
    if 'extract' not in first: continue
    m=mujoco.MjModel.from_xml_path(str(f/'scene.xml')); d=mujoco.MjData(m)
    body=m.body(str(tr['active_part'][0])).id; tool=m.site('grasp_center').id; pel=m.body('pelvis').id
    def st(i):
        d.qpos[:]=tr['qpos'][i]; mujoco.mj_kinematics(m,d)
        return d.site_xmat[tool].reshape(3,3).copy(), d.xmat[body].reshape(3,3).copy(), d.site_xpos[tool].copy(), d.xpos[pel].copy(), d.xmat[pel].reshape(3,3).copy()
    T,P,_,_,_=st(first['extract']); inhand=T.T@P
    row=dict(x=x,inhand=inhand,euler=euler(inhand))
    if 'orient_payload' in last:
        i=last['orient_payload']; T,P,tp,pp,PR=st(i)
        target=A@placement_rotation('upper_hatch_finisher'); need=target@(T.T@P).T   # required hand rotation (world)
        row.update(i=i,need_local=PR.T@need,hand_local=PR.T@(tp-pp),m=m,qpos=tr['qpos'][i].copy(),left=ang(need,T))
    if 'preinsert' in first:
        T,P,tp,pp,PR=st(first['preinsert']); row['pre_local']=PR.T@(tp-pp)
    cases.append(row)
for c in cases:
    print('S%02d>D%02d %-24s in-hand euler xyz %s'%(c['x']['source'],c['x']['destination'],('SEATED' if c['x']['seated'] else c['x']['stop'])[:24],np.round(c['euler'])), ' hand rel pelvis at preinsert', np.round(c.get('pre_local',np.full(3,np.nan)),2))
good=np.array([c['pre_local'] for c in cases if 'pre_local' in c]); print('successful-run preinsert hand positions rel pelvis: mean',np.round(good.mean(0),3),'min',np.round(good.min(0),3),'max',np.round(good.max(0),3))
for c in cases:
    if not c['x']['stop'].startswith('orientation_not_reached'): continue
    m=c['m']; d=mujoco.MjData(m); tool=m.site('grasp_center').id; pel=m.body('pelvis').id
    js=[j for j in range(m.njnt) if any(k in m.joint(j).name for k in ('right_shoulder','right_elbow','right_wrist','waist'))]
    qa=[m.jnt_qposadr[j] for j in js]; da=[m.jnt_dofadr[j] for j in js]; lim=m.jnt_range[js]
    best=None
    for trial in range(60):
        d.qpos[:]=c['qpos']
        if trial: d.qpos[qa]=lim[:,0]+rng.random(len(js))*(lim[:,1]-lim[:,0])
        for posref in (good.mean(0),):
            for it in range(250):
                mujoco.mj_kinematics(m,d); mujoco.mj_comPos(m,d)
                PR=d.xmat[pel].reshape(3,3); T=d.site_xmat[tool].reshape(3,3)
                ep=(d.xpos[pel]+PR@posref)-d.site_xpos[tool]
                q=np.empty(4); v=np.empty(3); mujoco.mju_mat2Quat(q,((PR@c['need_local'])@T.T).ravel()); mujoco.mju_quat2Vel(v,q,1.)
                jp=np.zeros((3,m.nv)); jr=np.zeros((3,m.nv)); mujoco.mj_jacSite(m,d,jp,jr,tool)
                J=np.vstack((jp[:,da],.25*jr[:,da])); e=np.r_[ep,.25*v]
                dq=J.T@np.linalg.solve(J@J.T+1e-4*np.eye(6),e)
                d.qpos[qa]=np.clip(d.qpos[qa]+np.clip(dq,-.15,.15),lim[:,0]+.03,lim[:,1]-.03)
            mujoco.mj_kinematics(m,d); PR=d.xmat[pel].reshape(3,3)
            eo=ang(PR@c['need_local'],d.site_xmat[tool].reshape(3,3)); epm=1000*np.linalg.norm((d.xpos[pel]+PR@posref)-d.site_xpos[tool])
            if best is None or eo+epm<best[0]+best[1]: best=(eo,epm,np.degrees(d.qpos[qa]).round())
    print('S%02d>D%02d left over in run %3.0f° | best IK over 60 starts: orientation error %4.1f° position error %4.0f mm | joints %s'%(c['x']['source'],c['x']['destination'],c['left'],best[0],best[1],dict(zip([m.joint(j).name.replace('right_','').replace('_joint','') for j in js],best[2]))))
