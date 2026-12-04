"""Scorer-side diagnostic: at the last instant of orient_payload, the remaining rotation the hand would need
(axis in rack frame: x into rack, y lateral, z up) and how close each right-arm and waist joint is to its limit."""
import sys,json,math
from pathlib import Path
import numpy as np, mujoco
from sim_kitting.fullstack.compact_job import placement_rotation
from sim_kitting.fullstack.compact_cell import YAW
from sim_kitting.fullstack.physics import rz
H=Path('/home/r2r/.local/share/reel-to-real/exam-2026-validation/sim_kitting/fullstack/results/backend/stock-rack-holdout')
RUNS=Path('/home/r2r/.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard')
res=json.load(open(H/sys.argv[1]/'results.json')); arm=sys.argv[2]
A=rz(YAW['target'])
for x in res['rows']:
    if x['arm']!=arm or x['family']!='Hatch': continue
    f=RUNS/x['run']; tr=np.load(f/'trajectory.npz',allow_pickle=True); ph=[str(v) for v in tr['phase']]
    idx=[i for i,p in enumerate(ph) if p=='orient_payload']
    if not idx: continue
    m=mujoco.MjModel.from_xml_path(str(f/'scene.xml')); d=mujoco.MjData(m)
    body=m.body(str(tr['active_part'][0])).id; tool=m.site('grasp_center').id
    family=json.load(open(f/'onboard-score.json'))['by_order'][0]['family']; target=A@placement_rotation(family)
    def state(i):
        d.qpos[:]=tr['qpos'][i]; mujoco.mj_kinematics(m,d); return d.site_xmat[tool].reshape(3,3).copy(), d.xmat[body].reshape(3,3).copy()
    T0,P0=state(idx[0]); T,P=state(idx[-1])
    resid=target@P.T  # rotation still needed, world
    v=np.empty(3); q=np.empty(4); mujoco.mju_mat2Quat(q,resid.ravel()); mujoco.mju_quat2Vel(v,q,1.)
    axis=A.T@v; deg=math.degrees(np.linalg.norm(v))
    need0=np.empty(3); mujoco.mju_mat2Quat(q,(target@P0.T).ravel()); mujoco.mju_quat2Vel(need0,q,1.)
    near=[]
    for j in range(m.njnt):
        n=m.joint(j).name
        if ('right_shoulder' in n or 'right_elbow' in n or 'right_wrist' in n or 'waist' in n):
            a=m.jnt_qposadr[j]; lo,hi=m.jnt_range[j]; val=tr['qpos'][idx[-1]][a]
            mg=min(val-lo,hi-val)
            near.append(f"{n.replace('right_','').replace('_joint','')}:{math.degrees(val):.0f}{'*' if mg<.06 else ''}")
    print('S%02d>D%02d %-23s turn needed at start %3.0f° axis(rack) %s | left over %3.0f° axis %s | %s'%(x['source'],x['destination'],('SEATED' if x['seated'] else x['stop'])[:23],math.degrees(np.linalg.norm(need0)),np.round((A.T@need0)/np.linalg.norm(need0),1),deg,np.round(axis/np.linalg.norm(axis),1),' '.join(near)))
