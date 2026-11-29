"""Restart the retained S07 trim just before destination inspection. Plant state is isolated from control."""
import hashlib
import json
import sys
import time
from pathlib import Path
import cv2
import mujoco
import numpy as np
from sim_kitting.fullstack.factory_cycle import factory_engine
from sim_kitting.fullstack.interactive_budget import live_orders_active
from sim_kitting.fullstack.onboard_control import OnboardJob
from sim_kitting.fullstack.onboard_replay import camera_frame
from sim_kitting.fullstack.onboard_state import MotorSample
from sim_kitting.fullstack.onboard_trials import HERE, policy_options

case = HERE/'results/onboard/stock-tags94-ba-2338871477-head-rgbd-s07'
output = Path(sys.argv[1])
recipe = json.loads((case/'work-order.json').read_text())
exposures = {(row['camera'],row['t']):row for row in json.loads((case/'sensors/exposures.json').read_text())}
job = OnboardJob(orders=[(o['source'],o['target']) for o in recipe['orders']],seed=0,sensor_profile=recipe['profile'],
                 gait=recipe['gait'],models=HERE/'.sonic-models', **policy_options())
model, plant, policy = job.model, job.data, job.policy
model.opt.timestep = .004
job.upper[:] = False
with np.load(case/'trajectory.npz') as trajectory:
    k = int(np.argmin(abs(trajectory['time']-24.82)))
    init = {key:trajectory[key][k].copy() for key in ('time','qpos','qvel','ctrl')}
with np.load(case/'robot-bus.npz') as src:
    bus = {key:src[key] for key in src}
last = -np.inf
delta = 0.
for i,t in enumerate(bus['time'][:k+1]):
    frames = {key:camera_frame(case/'sensors',exposures[key,bus[key][i]]) for key in ('head','wrist') if bus[key][i]>=0}
    if frames:
        last = t
    action = policy.update(MotorSample(t,*(bus[key][i] for key in ('position','velocity','gyro','acceleration'))),frames)
    delta = max(delta, float(np.max(abs(action-bus['command'][i]))))
    assert delta<1e-7 and (policy.phase,policy.status)==(bus['phase'][i],bus['status'][i])
job.targetq[:] = action
job.kp[:], job.kd[:] = policy.kp, policy.kd
job.phase = policy.phase
job.last_capture_time, job.next_frame = last, last+.12
for key in ('qpos','qvel','ctrl'):
    getattr(plant,key)[:] = init[key]
plant.time = float(init['time'])
mujoco.mj_forward(model,plant)
engine = factory_engine(job)
body = model.body('part_07').id
floor = model.geom('floor').id
snapshots = []
rows = []
images = output.parent/(output.stem+'-head')
images.mkdir(exist_ok=True)
saved = -np.inf
start = float(plant.time)
qtrace, vtrace, ttrace = [], [], []
for i in range(1500):
    if i%50 == 0:
        while live_orders_active():
            time.sleep(.5)
    engine.control_cycle(job)
    job.control_tick()
    now = float(plant.time)
    qtrace.append(plant.qpos.copy())
    vtrace.append(plant.qvel.copy())
    ttrace.append(now)
    contacts = plant.contact.geom[:plant.ncon]
    selected = model.geom_bodyid[contacts]==body
    real = selected.any(axis=1) & (plant.contact.dist[:plant.ncon]<=0.)
    adjacent = np.where(selected[real,0],contacts[real,1],contacts[real,0])
    bones = {model.body(int(model.geom_bodyid[g])).name for g in adjacent}
    fingers = sorted({n.split('_')[2] for n in bones if n.startswith('right_hand_')})
    opposed = 'thumb' in fingers and bool(set(fingers)&{'middle','index'})
    rows.append(dict(t=round(now,3),phase=policy.phase,opposed=opposed,floor_touch=floor in adjacent,
                     flange_to_palm_mm=round(float(1000*np.linalg.norm(plant.xpos[body]-plant.site('grasp_center').xpos)),2)))
    if 'head' in policy.camera_frames and now-saved>=.42:
        frame = policy.camera_frames['head']
        path = images/f'{now:06.3f}.jpg'
        cv2.imwrite(str(path),cv2.cvtColor(frame.rgb,cv2.COLOR_RGB2BGR),[cv2.IMWRITE_JPEG_QUALITY,93])
        snapshots.append(dict(t=round(now,3),file=str(path.relative_to(output.parent)),raw_rgb_sha256=hashlib.sha256(frame.rgb.tobytes()).hexdigest()))
        saved=now
    if job.final_evaluated or now-start>=24.:
        break

result = dict(source=case.name,checkpoint_time_s=start,source_trajectory_sha256=hashlib.sha256((case/'trajectory.npz').read_bytes()).hexdigest(),
              initial_sha256=hashlib.sha256(b''.join(init[x].tobytes() for x in ('qpos','qvel','ctrl'))).hexdigest(),
              matching_motor_ticks=k+1,max_prefix_delta=delta,scope='24 s continuation or terminal decision; both branches restore without solver warm-start; excluded from cohort KPI',
              trace=rows,head_images=snapshots,events=[e for e in policy.events if e.get('t',0)>=start],terminal=policy.phase,
              status=policy.status,elapsed_s=round(now-start,3),last=rows[-1])
from sim_kitting.fullstack.onboard_score import score_trace
# Restore the physical prefix for the terminal evaluator's lift/drop accounting only.
with np.load(case/'trajectory.npz') as trace:
    complete = dict(time=np.r_[trace['time'][:k+1],ttrace],
                    qpos=np.vstack((trace['qpos'][:k+1],qtrace)),
                    qvel=np.vstack((trace['qvel'][:k+1],vtrace)))
complete['order_index'] = np.zeros(len(complete['time']), dtype=int)
initial = json.loads((case/'onboard-score.json').read_text())['initial_pose']
counts = {'part_07':{'floor':any(row['floor_touch'] for row in rows)}}
result['independent_score'] = score_trace(model, complete, job.orders, initial, policy.phase,
                                 {'physical_contact_audit':{'per_workpiece_samples':counts}},
                                 policy.attempt_log)
result['final_contact_geoms'] = sorted({model.geom(int(g)).name for g in adjacent})
result['evaluator_scope'] = 'Same retained-load checkpoint, with the archived physical prefix included only for scoring and never supplied to control.'
output.write_text(json.dumps(result,indent=2)+'\n')
job.close()
print(output.name,result['terminal'],result['elapsed_s'],flush=True)
