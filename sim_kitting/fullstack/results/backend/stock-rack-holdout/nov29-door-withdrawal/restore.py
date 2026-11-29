"""Restore two matched physics states for scoring the source maneuver in isolation."""
import hashlib
import json
import sys
import time
from pathlib import Path
import mujoco
import numpy as np
from sim_kitting.fullstack.factory_cycle import factory_engine
from sim_kitting.fullstack.interactive_budget import live_orders_active
from sim_kitting.fullstack.onboard_control import OnboardJob
from sim_kitting.fullstack.onboard_replay import camera_frame
from sim_kitting.fullstack.onboard_state import MotorSample
from sim_kitting.fullstack.onboard_trials import HERE,policy_options
from score import physical_clearance

folder=Path(sys.argv[1]); output=Path(sys.argv[2])
recipe=json.loads((folder/'work-order.json').read_text())
src=recipe['orders'][0]['source']
job=OnboardJob(orders=[(o['source'],o['target']) for o in recipe['orders']],seed=0,sensor_profile=recipe['profile'],gait=recipe['gait'],models=HERE/'.sonic-models',**policy_options())
model,plant,policy=job.model,job.data,job.policy
model.opt.timestep=.004
job.upper[:]=False
with np.load(folder/'robot-bus.npz') as f:bus={k:f[k] for k in f}
with np.load(folder/'trajectory.npz') as f:
    extracting=np.flatnonzero(bus['phase']=='extract')
    end=next((i for i in extracting if i+1 not in extracting),extracting[-1])
    k=int(np.argmin(abs(f['time']-(bus['time'][end]-.16))))
    assert bus['phase'][k]=='extract'
    state={n:f[n][k].copy() for n in ('time','qpos','qvel','ctrl')}
exposures={(e['camera'],e['t']):e for e in json.loads((folder/'sensors/exposures.json').read_text())}
delta=0.;last=-np.inf
for i,t in enumerate(bus['time'][:k+1]):
    frames={cam:camera_frame(folder/'sensors',exposures[cam,bus[cam][i]]) for cam in ('head','wrist') if bus[cam][i]>=0}
    if frames:last=t
    cmd=policy.update(MotorSample(t,*(bus[n][i] for n in ('position','velocity','gyro','acceleration'))),frames)
    delta=max(delta,float(np.max(abs(cmd-bus['command'][i]))))
    assert delta==0 and (policy.phase,policy.status)==(bus['phase'][i],bus['status'][i])
job.targetq[:]=cmd;job.kp[:],job.kd[:]=policy.kp,policy.kd
job.phase=policy.phase;job.last_capture_time,job.next_frame=last,last+.12
for n in ('qpos','qvel','ctrl'):getattr(plant,n)[:]=state[n]
plant.time=float(state['time']);mujoco.mj_forward(model,plant)
engine=factory_engine(job)
part=model.body(f'part_{src+1:02d}').id
start=float(plant.time);trace=[];start_event=len(policy.events)
for i in range(510):
    if not i%50:
        while live_orders_active():time.sleep(.5)
    engine.control_cycle(job);job.control_tick()
    row=physical_clearance(model,plant,part)
    trace.append(dict(t=round(float(plant.time),3),phase=policy.phase,**row))
    if policy.phase=='carry' or policy.status=='operator_required' or plant.time-start>10:break
result=dict(original=folder.name,t=start,identical_prefix_ticks=k+1,max_prefix_command_delta=delta,
            initial_sha256=hashlib.sha256(b''.join(state[n].tobytes() for n in ('qpos','qvel','ctrl'))).hexdigest(),
            source_trajectory_hash=hashlib.sha256((folder/'trajectory.npz').read_bytes()).hexdigest(),
            terminal=policy.phase,elapsed_s=float(plant.time)-start,last=trace[-1],trace=trace,events=policy.events[start_event:])
output.write_text(json.dumps(result,indent=2)+'\n');job.close()
print(output.name,result['terminal'],result['last'],flush=True)
