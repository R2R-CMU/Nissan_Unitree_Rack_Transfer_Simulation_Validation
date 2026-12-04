"""Scorer-side diagnostic: true part pose relative to its scored seat (rack frame: x into rack, y lateral, z up, mm; tilt deg)
at the start of insert, lower and open, and 1 s after open. Never fed to the controller."""
import sys,json,math
from pathlib import Path
import numpy as np, mujoco
from sim_kitting.fullstack.onboard_score import target_point
from sim_kitting.fullstack.compact_cell import YAW
from sim_kitting.fullstack.physics import rz
from sim_kitting.fullstack.nissan_parts import register_nissan_parts
register_nissan_parts()
def ang(A,B): return math.degrees(math.acos(np.clip((np.trace(A.T@B)-1)/2,-1,1)))
H=Path('/home/r2r/.local/share/reel-to-real/exam-2026-validation/sim_kitting/fullstack/results/backend/stock-rack-holdout')
RUNS=Path('/home/r2r/.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard')
res=json.load(open(H/sys.argv[1]/'results.json')); arm=sys.argv[2]; fam=sys.argv[3]
A=rz(YAW['target'])
for x in sorted((x for x in res['rows'] if x['arm']==arm and x['family']==fam),key=lambda x:(x['destination'],-x['seated'])):
    f=RUNS/x['run']; tr=np.load(f/'trajectory.npz',allow_pickle=True); plant=mujoco.MjModel.from_xml_path(str(f/'scene.xml')); pd=mujoco.MjData(plant)
    body=plant.body(str(tr['active_part'][0])).id; o=json.load(open(f/'onboard-score.json'))['by_order'][0]
    seat,R=target_point(plant,body,o['destination']-1,o['family']); ph=[str(v) for v in tr['phase']]; first={}
    for i,p in enumerate(ph): first.setdefault(p,i)
    def at(i):
        pd.qpos[:]=tr['qpos'][i]; mujoco.mj_kinematics(plant,pd); e=1000*(A.T@(pd.xpos[body]-seat))
        return '(%4.0f %4.0f %4.0f) %3.0f°'%(*e,ang(R,pd.xmat[body].reshape(3,3)))
    s=' | '.join(f'{p}: {at(first[p])}' for p in ('insert','lower','open','withdraw') if p in first)
    print('D%02d %-6s %s'%(x['destination'],'SEATED' if x['seated'] else x['final_state'][:6],s))
