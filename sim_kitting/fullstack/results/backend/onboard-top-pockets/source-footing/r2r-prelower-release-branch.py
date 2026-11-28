"""Counterfactual release inspection from the same held-run state. Diagnostics read physical truth only after each control tick."""
import argparse,json
from hashlib import sha256
from pathlib import Path
import numpy as np,mujoco
from sim_kitting.fullstack.onboard_trials import HERE,policy_options
from sim_kitting.fullstack.onboard_control import OnboardJob
from sim_kitting.fullstack.onboard_replay import camera_frame
from sim_kitting.fullstack.onboard_state import MotorSample


from sim_kitting.fullstack.onboard_score import target_point
from sim_kitting.fullstack.free_wrist_turn import rotation_error
from sim_kitting.fullstack.factory_cycle import factory_engine
p=argparse.ArgumentParser();p.add_argument('archive',type=Path);p.add_argument('out',type=Path);p.add_argument('--rack',action='store_true');p.add_argument('--warp',action='store_true');p.add_argument('--order',type=int,default=1);a=p.parse_args();folder=a.archive
recipe=json.loads((folder/'work-order.json').read_text())
orders=[(o['source'],o['target']) for o in recipe['orders']]
job=OnboardJob(orders=orders,seed=0,sensor_profile=recipe['profile'],gait=recipe['gait'],models=HERE/'.sonic-models',**policy_options())
m,d=job.model,job.data;m.opt.timestep=.004;job.upper=np.zeros(m.nu,dtype=bool)
bus=np.load(folder/'robot-bus.npz');tr=np.load(folder/'trajectory.npz')
i0=np.flatnonzero((tr['phase']=='lower')&(tr['order_index']==a.order))[0]-1
img=folder/'sensors';exp={(r['camera'],r['t']):r for r in json.loads((img/'exposures.json').read_text())}
last_camera=-np.inf
for i in range(i0+1):
 t=bus['time'][i];fs={k:camera_frame(img,exp[k,bus[k][i]]) for k in ('head','wrist') if bus[k][i]>=0}
 if fs:last_camera=t
 cmd=job.policy.update(MotorSample(t,*(bus[k][i] for k in ('position','velocity','gyro','acceleration'))),fs)
 assert np.max(abs(cmd-bus['command'][i]))<1e-7
p=job.policy
guard=getattr(job,'hatch_open_gate',None)
job.targetq[:]=cmd;job.kp[:]=p.kp;job.kd[:]=p.kd
job.last_capture_time=last_camera;job.next_frame=last_camera+.12;job.phase=p.phase
for k in ('qpos','qvel','ctrl'):getattr(d,k)[:]=tr[k][i0]
d.time=tr['time'][i0];t0=d.time;mujoco.mj_forward(m,d);engine=factory_engine(job) if a.warp else None
order=job.orders[a.order];body=m.body(order['unit']).id;goal,rot=target_point(m,body,order['target'],order['family'])
rows=[]; accepted=None;phase=p.phase;floor_hits=0;last_held=None
def healing():
 contacts=[]; hand_rack=[]
 for j,(g,h) in enumerate(d.contact.geom[:d.ncon]):
  A,B=m.geom(g).name,m.geom(h).name
  for hand,other in [(g,h),(h,g)]:
   link=m.body(m.geom_bodyid[hand]).name 
   if link.startswith(('right_hand','right_wrist')) and m.geom(other).name.startswith('source_') and d.contact.dist[j]<.0005:
    hand_rack.append((link,m.geom(other).name,round(1000*float(d.contact.dist[j]),2)))
  if m.geom_bodyid[g]==body:z=h
  elif m.geom_bodyid[h]==body:z=g
  else:continue
  if d.contact.dist[j]<.0005:
   contacts.append((m.body(m.geom_bodyid[z]).name,m.geom(z).name))
 digits=sorted(set(link for link,geo in contacts if link.startswith('right_hand_')))
 held=any('thumb' in n for n in digits) and any('index' in n or 'middle' in n for n in digits)
 floor=any('floor' in g for b,g in contacts)
 return dict(held=held,finger_links=digits,hand_rack=hand_rack,part_touch=contacts,part_xyz=d.xpos[body].tolist(),encoder_fingertips=p._bilateral(),raw_wrist_residual_mm=[],floor=floor,height=round(float(d.xpos[body][2]),4))
samples=[]; speeds=[]; times=[]; phases=[]; actions=[]; t_first_open=None
for i in range(750):
 if engine:engine.control_cycle(job)
 else:
  for _ in range(5):
   d.ctrl[:]=np.clip(job.kp*(job.targetq-d.qpos[job.qadr])-job.kd*d.qvel[job.dadr],*job.robot_limits.T);mujoco.mj_step(m,d)
  mujoco.mj_forward(m,d)
 job.control_tick();R=d.xmat[body].reshape(3,3)
 observed=healing();floor_hits+=int(observed["floor"])
 if observed["held"]:last_held=float(d.time)
 if i%2==0 or p.phase!=phase:
  rows.append(dict(t=round(d.time,3),phase=p.phase,source=p.source_slot+1,target_mm=round(1000*np.linalg.norm(d.xpos[body]-goal),2),angle=round(np.rad2deg(np.linalg.norm(rotation_error(R,rot))),2),evidence=len(p.release_samples),**observed))
 phase=p.phase
 if phase=='open' and t_first_open is None:t_first_open=float(d.time)
 if accepted is None and len(p.attempt_log)>a.order and p.attempt_log[a.order]['measured_success']:accepted=d.time
 samples.append(d.qpos.copy());speeds.append(d.qvel.copy());times.append(float(d.time));phases.append(p.phase);actions.append(d.ctrl.copy())
 if job.final_evaluated or (accepted is not None and d.time-accepted>2.8):break
trace=a.out.with_suffix('');trace.mkdir(exist_ok=True)
(trace/'scene.xml').write_text(job.xml)
np.savez_compressed(trace/'trajectory.npz',qpos=np.asarray(samples),qvel=np.asarray(speeds),time=np.asarray(times),ctrl=np.asarray(actions),phase=np.asarray(phases))
job.close()
out=dict(fixture='original long guides and continuous shelf' if getattr(job,'original_d03_receiver',False) else 'shortened guides and thumb recess',scope='Paired diagnostic restored 20 ms before lowering on the stock receiver. Robot motor, IMU and image bus prefix reproduced to below 1e-7. Both independent Warp restarts use identical free-body generalized positions, velocities and controls. Solver warmstart from archived source is unavailable. Reporting ends on success or requested operator intervention.',limit_seconds=15,backend='MuJoCo Warp' if a.warp else 'MuJoCo',rack=a.rack,restored_tick=int(i0),restored_time=t0,source_trace_sha256=sha256((folder/'trajectory.npz').read_bytes()).hexdigest(),accepted=accepted,checks=rows,decisions=p.attempt_log,phase=p.phase, preopen_measurements=guard.notes if guard else [],final_closure=p.closure, trigger_release=t_first_open, prefixes_reproduced=int(i0)+1, work_order_source_hash=sha256((folder/'work-order.json').read_bytes()).hexdigest(), root_state_sha256=sha256(tr['qpos'][i0].tobytes()+tr['qvel'][i0].tobytes()+tr['ctrl'][i0].tobytes()).hexdigest(), floor_ticks=floor_hits, last_physical_thumb_and_second_finger=last_held, last_physical_observation=observed)
a.out.write_text(json.dumps(out,indent=2,default=lambda value: value.item() if isinstance(value,np.generic) else str(value))+'\n');print(out['backend'],a.rack,p.phase,p.attempt_log,rows[-1])
