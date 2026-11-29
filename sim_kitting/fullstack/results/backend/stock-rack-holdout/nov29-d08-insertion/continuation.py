"""Run a separately scored continuation from a retained, held B-pillar before insertion."""
from hashlib import sha256
from pathlib import Path
import json
import sys
import time
import mujoco
import numpy as np
from sim_kitting.fullstack.factory_cycle import factory_engine
from sim_kitting.fullstack.interactive_budget import live_orders_active
from sim_kitting.fullstack.onboard_capture import SensorRecorder
from sim_kitting.fullstack.onboard_control import OnboardJob
from sim_kitting.fullstack.onboard_replay import camera_frame
from sim_kitting.fullstack.onboard_score import score_trace
from sim_kitting.fullstack.onboard_state import MotorSample
from sim_kitting.fullstack.onboard_trials import HERE,policy_options
root=Path.home()/'.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard'
case=root/'stock-route-sparse-bk-2071254244-head-rgb-s08'
study=Path(__file__).resolve().parent
arm=sys.argv[1];folder=study/('continuation-'+arm)
folder.mkdir(exist_ok=True)
recipe=json.loads((case/'work-order.json').read_text())
job=OnboardJob(orders=[(7,7)],seed=0,sensor_profile=recipe['profile'],gait=recipe['gait'],models=HERE/'.sonic-models',**policy_options())
m,d,policy=job.model, job.data, job.policy
m.opt.timestep=.004
job.upper[:]=False
with np.load(case/'trajectory.npz') as t:
    idx=int(np.argmin(np.abs(t['time']-25.70)))
    saved={k:t[k][idx].copy() for k in ('qpos','qvel','ctrl','time')}
    prefix={k:t[k][:idx+1].copy() for k in ('time','qpos','qvel')}
with np.load(case/'robot-bus.npz') as raw:
    bus={k:raw[k] for k in raw}
existing={(r['camera'],r['t']):r for r in json.loads((case/'sensors/exposures.json').read_text())}
latest=-1.;worst=0.
for i,t in enumerate(bus['time'][:idx+1]):
    frames={}
    if bus['head'][i]>=0:
        frames['head']=camera_frame(case/'sensors',existing['head',bus['head'][i]])
        latest=t
    command=policy.update(MotorSample(t,*(bus[k][i] for k in ('position','velocity','gyro','acceleration'))),frames)
    worst=max(worst,float(np.max(abs(command-bus['command'][i]))))
    assert worst<1e-7 and (policy.phase, policy.status)==(bus['phase'][i],bus['status'][i])
assert policy.phase=='preinsert'
job.targetq[:]=command;job.kp[:]=policy.kp;job.kd[:]=policy.kd
job.phase=policy.phase;job.last_capture_time=latest;job.next_frame=latest+.12
for k in ('qpos','qvel','ctrl'): getattr(d,k)[:]=saved[k]
d.time=float(saved['time']);mujoco.mj_forward(m,d)
engine=factory_engine(job)
rec=SensorRecorder(folder/'sensors');rec.tap(job.imager)
start=d.time
rows=[];q=[];v=[];times=[];reached_floor=False
wall=m.geom('target_cell08_divider-1').id
part=m.body('part_08').id;floor=m.geom('floor').id
for tick in range(3500):
    if tick%50==0:
        while live_orders_active(): time.sleep(.5)
    engine.control_cycle(job);job.control_tick(); now=float(d.time)
    times.append(now);q.append(d.qpos.copy());v.append(d.qvel.copy())
    touches=set()
    for c in d.contact:
        if c.dist>.0005:continue
        a,b=map(int,c.geom);ba,bb=map(int,m.geom_bodyid[[a,b]])
        if (ba==part and b==floor) or (bb==part and a==floor):reached_floor=True
        if a==wall or b==wall:
            touches.add(m.body(bb if a==wall else ba).name)
    rows.append({'t':round(now,3),'phase':policy.phase,'divider_contact':sorted(touches)})
    if job.final_evaluated or now-start>=65: break
rec.close();elapsed=float(times[-1]-start)
np.savez_compressed(folder/'continuation-trajectory.npz',time=times,qpos=q,qvel=v)
trace={k:np.concatenate((prefix[k],np.asarray(w))) for k,w in (('time',times),('qpos',q),('qvel',v))}
trace['order_index']=np.zeros(len(trace['time']),dtype=int)
start_conditions=json.loads((case/'onboard-score.json').read_text())['initial_pose']
scores=score_trace(m,trace,job.orders,start_conditions,policy.phase,{'physical_contact_audit':{'per_workpiece_samples':{'part_08':{'floor':reached_floor}}}},policy.attempt_log)
result={'arm':arm,'source':case.name,'checkpoint_s':float(saved['time']),'replayed_motor_prefix':idx+1,'max_prefix_delta':worst,
        'initial_state_sha256':sha256(b''.join(saved[k].tobytes() for k in ('qpos','qvel','ctrl'))).hexdigest(),
        'source_trajectory_sha256':sha256((case/'trajectory.npz').read_bytes()).hexdigest(),
        'continuation_trajectory_sha256':sha256((folder/'continuation-trajectory.npz').read_bytes()).hexdigest(),
        'status':policy.status,'stop':policy.phase,'elapsed_since_restore_s':elapsed,'scores':scores,
        'events':[e for e in policy.events if e.get('t',0)>=start],'new_head_frames':len(rec.exposures),
        'samples':rows,'scope':'65 s maximum from the 25.70 s state selected on failed source trial. Reset solver warm-start in both arms. New G1 head images under physical feedback. Scored separately from full orders.'}
(folder/'score.json').write_text(json.dumps(result,indent=2)+'\n')
job.close()
print(arm,result['stop'],scores[0]['accepted'],elapsed,flush=True)
