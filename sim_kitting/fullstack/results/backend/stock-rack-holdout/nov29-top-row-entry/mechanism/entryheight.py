"""Scorer-side: at the start and end of insert for top-row back-door runs: true hand height and part height above the seat (mm),
pelvis height, and right-arm joints near limits."""
import sys,json,math
from pathlib import Path
import numpy as np, mujoco
from sim_kitting.fullstack.onboard_score import target_point
from sim_kitting.fullstack.compact_cell import YAW
from sim_kitting.fullstack.physics import rz
from sim_kitting.fullstack.nissan_parts import register_nissan_parts
register_nissan_parts()
H=Path('/home/r2r/.local/share/reel-to-real/exam-2026-validation/sim_kitting/fullstack/results/backend/stock-rack-holdout')
RUNS=Path('/home/r2r/.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard')
A=rz(YAW['target'])
for study,arm in zip(sys.argv[1::2],sys.argv[2::2]):
  res=json.load(open(H/study/'results.json'))
  for x in sorted((x for x in res['rows'] if x['arm']==arm and x['family']=='Back door' and x['destination']<=5),key=lambda x:(x['destination'],-x['seated'])):
    f=RUNS/x['run']; tr=np.load(f/'trajectory.npz',allow_pickle=True); ph=[str(v) for v in tr['phase']]
    if 'insert' not in ph: continue
    m=mujoco.MjModel.from_xml_path(str(f/'scene.xml')); d=mujoco.MjData(m)
    body=m.body(str(tr['active_part'][0])).id; tool=m.site('grasp_center').id; o=json.load(open(f/'onboard-score.json'))['by_order'][0]
    seat,R=target_point(m,body,o['destination']-1,o['family'])
    out=[]
    for i in (ph.index('preinsert'),ph.index('insert'),ph.index('insert')+50,len(ph)-1-ph[::-1].index('insert')):
        d.qpos[:]=tr['qpos'][i]; mujoco.mj_kinematics(m,d)
        e=1000*(A.T@(d.site_xpos[tool]-seat)); pz=1000*(d.xpos[body][2]-seat[2]); 
        out.append('hand(%4.0f %4.0f %4.0f) part z %3.0f pelvis z %4.0f'%(*e,pz,1000*d.xpos[m.body('pelvis').id][2]))
    near=[]
    for j in range(m.njnt):
        n=m.joint(j).name
        if 'right_shoulder' in n or 'right_elbow' in n or 'waist' in n:
            a=m.jnt_qposadr[j]; near.append('%s %.0f'%(n.replace('right_','').replace('_joint','')[:10],math.degrees(tr['qpos'][ph.index('insert')][a])))
    print('D%02d %-6s %s || %s'%(x['destination'],'SEATED' if x['seated'] else x['final_state'][:6],' | '.join(out),' '.join(near)))
