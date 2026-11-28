import json
from pathlib import Path
import numpy as np,mujoco
r=Path('sim_kitting/fullstack/results/onboard')
refs=[('receiver-l-1059548187-head-rgb-s03','top-combined-ag-1059548187-head-rgbd-s03'),('top-row-l-control-1939906775-head-rgb-s03','top-combined-ag-1939906775-head-rgbd-s03')]
def summary(f):
 s=json.load(open(f/'onboard-score.json'));item=s['by_order'][0];m=mujoco.MjModel.from_xml_path(str(f/'scene.xml'));d=mujoco.MjData(m);tr=np.load(f/'trajectory.npz');q=np.load(f/'robot-bus.npz');part=m.body('part_03').id; stages={}; prior=None;held=[];floor=[];n=0;nheld=0;a=[]
 for i,phase in enumerate(tr['phase']):
  if phase!=prior: a.append([str(phase),round(float(tr['time'][i]),3)]);prior=phase
  if phase not in ('close','lift','extract','inspect_load','carry'):continue
  d.qpos[:]=tr['qpos'][i];mujoco.mj_kinematics(m,d);mujoco.mj_comPos(m,d);mujoco.mj_collision(m,d);g=d.contact.geom[:d.ncon];ids=np.any(m.geom_bodyid[g]==part,axis=1)&(d.contact.dist[:d.ncon]<.0005);nbr=np.where(m.geom_bodyid[g[:,0]]==part,g[:,1],g[:,0])[ids];links=set(m.body(m.geom_bodyid[x]).name for x in nbr)
  pinch=any('thumb' in z for z in links) and any('middle' in z or 'index' in z for z in links)
  if pinch:held.append(float(tr['time'][i]))
  if m.geom('floor').id in nbr:floor.append(float(tr['time'][i]))
  if phase not in stages:stages[str(phase)]=[d.xpos[part].tolist(),None]
  stages[str(phase)][1]=d.xpos[part].tolist()
  nheld+=pinch;n+=1
 src=s['initial_pose'];return dict(run=f.name,phase_starts=a,scored_drop=item['drop'],okay=item['accepted'],status=s['stop'],lift_mm=round(1000*item['lift_m'],1),unsupported_descent_mm=round(1000*item['unsupported_descent_m'],1),first_two_digit_grasp_s=round(held[0],3) if held else None,last_two_digit_s=round(held[-1],3) if held else None,first_floor_s=round(floor[0],3) if floor else None,part_by_phase=stages,robot_start=src['robot'],part_start=src['parts']['part_03']),q,tr
out=[]
for v,w in refs:
 if not (r/w/'onboard-score.json').exists():continue
 o,b,t=summary(r/v);n,c,u=summary(r/w)
 N=min(len(b['time']),len(c['time']));report={};assert np.allclose(b['time'][:N],c['time'][:N])
 for key,a1,a2 in [('motor_target_rad',b['command'],c['command']),('encoders_rad',b['position'],c['position']),('actual_generalized_pos',t['qpos'],u['qpos'])]:
  dist=np.max(np.abs(a1[:N]-a2[:N]),axis=1);report[key]={str(e):round(float(b['time'][ix[0]]),4) if len(ix:=np.where(dist>e)[0]) else None for e in (1e-7,.001,.01)}
 out.append(dict(original=o,combined=n,identical_initial_robot=o['robot_start']==n['robot_start'],identical_initial_part=o['part_start']==n['part_start'],first_difference_by_threshold=report))
Path('/tmp/r2r-top-source-matches.json').write_text(json.dumps(out,indent=2)+'\n')
for d in out: print(d['original']['run'],d['combined']['run'],d['first_difference_by_threshold'],[(x['status'],x['first_two_digit_grasp_s'],x['last_two_digit_s'],x['first_floor_s']) for x in (d['original'],d['combined'])])
