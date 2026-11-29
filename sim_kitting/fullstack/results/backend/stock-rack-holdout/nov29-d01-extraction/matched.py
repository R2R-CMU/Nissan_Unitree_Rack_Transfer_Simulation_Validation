"""Restore the existing physical pre-insertion pose. Scoring observes the plant after decisions."""
from pathlib import Path
import sys,json
from hashlib import sha256
import numpy as np,mujoco
from sim_kitting.fullstack.onboard_trials import HERE,policy_options
from sim_kitting.fullstack.onboard_control import OnboardJob
from sim_kitting.fullstack.onboard_replay import camera_frame
from sim_kitting.fullstack.onboard_state import MotorSample
from sim_kitting.fullstack.onboard_score import target_point
from sim_kitting.fullstack.factory_cycle import factory_engine
from sim_kitting.fullstack.interactive_budget import live_orders_active
import time
f=Path(sys.argv[1]);out=Path(sys.argv[2]);src=f/'sensors';work=json.load(open(f/'work-order.json'))
job=OnboardJob(orders=[(o['source'],o['target']) for o in work['orders']],seed=0,sensor_profile=work['profile'],gait=work['gait'],models=HERE/'.sonic-models',**policy_options())
m,d,p=job.model,job.data,job.policy;m.opt.timestep=.004;job.upper[:]=False
b=np.load(f/'robot-bus.npz');tr=np.load(f/'trajectory.npz');i0=int(np.flatnonzero(tr['phase']=='extract')[0]-1)
frames={(r['camera'],r['t']):r for r in json.load(open(src/'exposures.json'))}
last=-np.inf;largest=0.
for i,t in enumerate(b['time'][:i0+1]):
 fs={k:camera_frame(src,frames[k,b[k][i]]) for k in ('head','wrist') if b[k][i]>=0}
 if fs:last=t
 cmd=p.update(MotorSample(t,*(b[k][i] for k in ('position','velocity','gyro','acceleration'))),fs)
 largest=max(largest,float(np.max(abs(cmd-b['command'][i]))),float(np.max(abs(p.kp-b['kp'][i]))))
 assert largest<1e-7 and p.phase==b['phase'][i]
job.targetq[:]=cmd;job.kp[:]=p.kp;job.kd[:]=p.kd
job.last_capture_time=last;job.next_frame=last+.12;job.phase=p.phase
for k in ('qpos','qvel','ctrl'):getattr(d,k)[:]=tr[k][i0]
d.time=tr['time'][i0];start=float(d.time);mujoco.mj_forward(m,d)
engine=factory_engine(job);body=m.body('part_01').id;goal,R=target_point(m,body,0,'back_door_finisher')
pose=[];vel=[];clock=[];phase=[];rows=[];previous_part_position=None;previous_time=None;floor=None;last_grip=None;first_gap=None;terminal=None;contact_seen=False;ended=False
duration_s=float(sys.argv[3]) if len(sys.argv)>3 else 25.
for i in range(int(duration_s*60)+200):
 if i%50==0:
  while live_orders_active():time.sleep(.5)
 engine.control_cycle(job);job.control_tick()
 pair=d.contact.geom[:d.ncon]
 sel=m.geom_bodyid[pair]==body;valid=sel.any(1)&(d.contact.dist[:d.ncon]<=.0005)
 other=np.where(sel[valid,0],pair[valid,1],pair[valid,0]);links={m.body(m.geom_bodyid[g]).name for g in other}
 digits=sorted({v.split('_')[2] for v in links if v.startswith('right_hand_')})
 held='thumb' in digits and bool(set(digits)&{'index','middle'})
 record=dict(t=round(float(d.time),3),phase=p.phase,digits=digits,palm_mm=round(float(1000*np.linalg.norm(d.xpos[body]-d.site('grasp_center').xpos)),1),
             center_mm=round(float(1000*np.linalg.norm(d.xpos[body]-goal)),1),z=round(float(d.xpos[body][2]),4),
             floor=m.geom('floor').id in other, finger_kp=round(float(p.kp[p.fing_a[0]]),4))
 pos=d.xpos[body].copy()
 record['part_xyz_m']=pos.round(5).tolist()
 record['part_speed_m_s']=float(np.linalg.norm(pos-previous_part_position)/(float(d.time)-previous_time)) if previous_time is not None else None
 previous_part_position,previous_time=pos,float(d.time)
 if held:contact_seen=True;last_grip=record
 elif first_gap is None and contact_seen:first_gap=record
 if record['floor'] and floor is None:floor=record
 if job.final_evaluated and terminal is None:terminal=record
 rows.append(record)
 pose.append(d.qpos.copy());vel.append(d.qvel.copy());clock.append(float(d.time));phase.append(p.phase)
 if terminal is not None and d.time-terminal['t']>=.80:break
 if d.time-start>=duration_s:break
folder=out.with_suffix('');folder.mkdir(exist_ok=True);(folder/'scene.xml').write_text(job.xml)
np.savez_compressed(folder/'trajectory.npz',qpos=pose,qvel=vel,time=clock,phase=phase)
j=dict(source=f.name,backend='MuJoCo Warp',fixture='unmodified AM stock',full_source_attempt=False,initial_t=start,matched_ticks=i0+1,
       max_prefix_delta=largest,rate_limiter=getattr(job,'arm_rate',None).stats if hasattr(job,'arm_rate') else None,source_trajectory_sha256=sha256((f/'trajectory.npz').read_bytes()).hexdigest(),
       initial_state_sha256=sha256(tr['qpos'][i0].tobytes()+tr['qvel'][i0].tobytes()+tr['ctrl'][i0].tobytes()).hexdigest(),
       completed_orders=p.attempt_log,notes=job.door_grip.notes if hasattr(job,'door_grip') else [],first_gap=first_gap,
       last_opposed=last_grip,first_floor=floor,terminal=terminal,last_sample=record,data=rows,
       duration_limit_s=duration_s,scope='Continuation through first terminal decision plus 0.80 s, or specified duration maximum. Archived solver warmstart unavailable; both branches start from equal plant and controller state.')
out.write_text(json.dumps(j,indent=2,default=lambda v:v.item() if isinstance(v,np.generic) else str(v))+'\n')
job.close()
print(json.dumps({k:j[k] for k in ('initial_t','matched_ticks','first_gap','first_floor','last_opposed','terminal','last_sample')},default=str))
