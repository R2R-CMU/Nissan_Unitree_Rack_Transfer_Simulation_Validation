"""Scorer-side diagnostic: during insert and lower, which fixture geometry does the held part first touch, where
(rack frame relative to the scored seat, mm), and how deep? From recorded plant states; never fed to the controller."""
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
res=json.load(open(H/sys.argv[1]/'results.json')); arm=sys.argv[2]; fam=sys.argv[3]; dests=[int(v) for v in sys.argv[4:]]
A=rz(YAW['target'])
for x in sorted((x for x in res['rows'] if x['arm']==arm and x['family']==fam and x['destination'] in dests),key=lambda x:(x['destination'],-x['seated'])):
    f=RUNS/x['run']; tr=np.load(f/'trajectory.npz',allow_pickle=True); m=mujoco.MjModel.from_xml_path(str(f/'scene.xml')); d=mujoco.MjData(m)
    body=m.body(str(tr['active_part'][0])).id; o=json.load(open(f/'onboard-score.json'))['by_order'][0]
    seat,R=target_point(m,body,o['destination']-1,o['family']); ph=[str(v) for v in tr['phase']]
    print('D%02d %s'%(x['destination'],'SEATED' if x['seated'] else x['final_state']))
    seen={}; rows=0
    for i,p in enumerate(ph):
        if p not in ('insert','lower'): continue
        d.qpos[:]=tr['qpos'][i]; mujoco.mj_forward(m,d)
        e=1000*(A.T@(d.xpos[body]-seat)); tilt=ang(R,d.xmat[body].reshape(3,3))
        for c in d.contact[:d.ncon]:
            b1,b2=m.geom_bodyid[c.geom1],m.geom_bodyid[c.geom2]
            if body not in (b1,b2) or c.dist>0: continue
            other=c.geom2 if b1==body else c.geom1; ob=m.geom_bodyid[other]
            name=m.body(ob).name
            if 'hand' in name or 'wrist' in name or 'thumb' in name or 'index' in name or 'middle' in name: continue
            key=(name,m.geom(other).name)
            if key not in seen:
                seen[key]=1; cp=1000*(A.T@(c.pos-seat))
                print(f"   {float(tr['time'][i]):6.2f} {p:6s} part at ({e[0]:4.0f} {e[1]:4.0f} {e[2]:4.0f}) tilt {tilt:3.0f}°  touches {name}/{m.geom(other).name or other} at ({cp[0]:4.0f} {cp[1]:4.0f} {cp[2]:4.0f}) depth {-1000*c.dist:.1f} mm")
