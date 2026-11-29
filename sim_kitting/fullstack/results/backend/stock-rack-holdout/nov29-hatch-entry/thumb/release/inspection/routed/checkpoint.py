"""Cold-start two stock-fixture continuations under the same head camera and motors."""
from hashlib import sha256
from pathlib import Path
from time import sleep
from xml.etree import ElementTree as ET
import json
import sys

import mujoco
import numpy as np
from sim_kitting.fullstack.onboard_control import OnboardJob
from sim_kitting.fullstack.onboard_replay import camera_frame
from sim_kitting.fullstack.onboard_score import target_point
from sim_kitting.fullstack.onboard_state import MotorSample
from sim_kitting.fullstack.onboard_trials import HERE,policy_options
from sim_kitting.fullstack.onboard_capture import SensorRecorder
from sim_kitting.fullstack.factory_cycle import factory_engine
from sim_kitting.fullstack.interactive_budget import live_orders_active
sys.path.insert(0,str(Path(__file__).resolve().parents[2]))
from support_watch import attach as attach_guard
from inspect_pose import attach as attach_inspection

study=Path(__file__).resolve().parent
mode=sys.argv[1];assert mode in ('stationary','look_and_withdraw')
output=study/mode
output.mkdir(exist_ok=True)
source=Path(sys.argv[2])
recipe=json.loads((source/'work-order.json').read_text())
seq=[(r['source'],r['target']) for r in recipe['orders']]
job=OnboardJob(orders=seq,seed=0,sensor_profile=recipe['profile'],gait=recipe['gait'],
               models=HERE/'.sonic-models',**recipe['options'])
m,d,p=job.model,job.data,job.policy
assert len(job.stock)==15 and p.cameras==('head',)
m.opt.timestep=.004;job.upper[:]=False
xml=ET.fromstring(job.xml);xml.find('option').set('timestep','.004')
assert ET.tostring(xml,encoding='unicode')==(source/'scene.xml').read_text()
sensors=source/'sensors'
exposures={x['t']:x for x in json.loads((sensors/'exposures.json').read_text())}
with np.load(source/'robot-bus.npz') as z:bus={k:z[k] for k in z}
with np.load(source/'trajectory.npz') as t:
    idx=int(np.flatnonzero((t['order_index']==1)&(t['phase']=='lower'))[0])-1
    assert t['phase'][idx]=='insert'
    initial={k:t[k][idx].copy() for k in ('time','qpos','qvel','ctrl')}
last=-np.inf; worst=0.
for i,t in enumerate(bus['time'][:idx+1]):
    stamp=bus['head'][i];frames={'head':camera_frame(sensors,exposures[stamp])} if stamp>=0 else {}
    if frames:last=float(t)
    sample=MotorSample(t,*(bus[k][i] for k in ('position','velocity','gyro','acceleration')))
    u=p.update(sample,frames)
    for key,value in (('command',u),('kp',p.kp),('kd',p.kd)):
        worst=max(worst,float(np.max(np.abs(value-bus[key][i]))))
    assert worst==0 and p.phase==bus['phase'][i] and p.status==bus['status'][i]
assert p.order_index==1
source_prefix_ticks=idx+1
guard=attach_guard(p)
branch=study.parents[1]/'support_check'
with np.load(branch/'fresh-bus.npz') as stored:previous={name:stored[name] for name in stored}
idx=len(previous['time'])-2
with np.load(branch/'trajectory.npz') as recorded:
    initial={k:recorded[k][idx].copy() for k in ('time','qpos','qvel','ctrl')}
branch_exposures={r['t']:r for r in json.loads((branch/'sensors/exposures.json').read_text())}
for i,t in enumerate(previous['time'][:idx+1]):
    stamp=previous['head'][i]
    frames={'head':camera_frame(branch/'sensors',branch_exposures[stamp])} if stamp>=0 else {}
    if frames:last=float(t)
    u=p.update(MotorSample(t,*(previous[k][i] for k in ('position','velocity','gyro','acceleration'))),frames)
    for key,value in (('command',u),('kp',p.kp),('kd',p.kd)):
        worst=max(worst,float(np.max(np.abs(value-previous[key][i]))))
    assert worst==0 and p.phase==previous['phase'][i] and p.status==previous['status'][i]
assert p.phase=='lower' and p.status=='running'
job.targetq[:],job.kp[:],job.kd[:]=u,p.kp,p.kd
job.phase,job.order_index,job.stage_age,job.status=p.phase,p.order_index,p.stage_age,p.status
job.part_name=job.orders[1]['unit'];job.part_type=p.part_type;job.part_body=job.body_ids[job.part_name]
job.part_geoms=set(np.flatnonzero(m.geom_bodyid==job.part_body));job.next_frame=last+.12;job.last_capture_time=last
for key in ('qpos','qvel','ctrl'):getattr(d,key)[:]=initial[key]
d.time=float(initial['time']);mujoco.mj_forward(m,d)
state_sha=sha256(b''.join(initial[k].tobytes() for k in ('qpos','qvel','ctrl'))).hexdigest()
# Guard added only after both controller and plant have recovered the same checkpoint.
audit=attach_inspection(p,mode=='look_and_withdraw')
capture=SensorRecorder(output/'sensors');capture.tap(job.imager)
packets={k:[] for k in ['time','position','velocity','gyro','acceleration','head','command','kp','kd','phase','status']}
update=p.update
def log_update(sample,frames):
    result=update(sample,frames)
    for k in ('time','position','velocity','gyro','acceleration'):packets[k].append(np.copy(getattr(sample,k)))
    packets['head'].append(frames['head'].timestamp if 'head' in frames else -1)
    for k,v in [('command',result),('kp',p.kp),('kd',p.kd),('phase',p.phase),('status',p.status)]:
        packets[k].append(np.copy(v))
    return result
p.update=log_update
geom_names=[m.geom(i).name for i in range(m.ngeom)]
body_names=[m.body(m.geom_bodyid[i]).name for i in range(m.ngeom)]
piece=m.body(recipe['orders'][1]['serial']).id
target,rotation=target_point(m,piece,recipe['orders'][1]['target'],recipe['orders'][1]['family'])
floor=m.geom('floor').id
scorer=mujoco.MjData(m)
def score():
    scorer.qpos[:]=d.qpos
    mujoco.mj_kinematics(m,scorer);mujoco.mj_comPos(m,scorer);mujoco.mj_collision(m,scorer)
    touch=set(); fingers=set(); support=False; down=False
    for c in scorer.contact:
        if c.dist>.0005: continue
        a,b=map(int,c.geom); on_first=m.geom_bodyid[a]==piece
        if not on_first and m.geom_bodyid[b]==piece:a,b=b,a
        if m.geom_bodyid[a]!=piece:continue
        touch.add(geom_names[b])
        link=body_names[b]
        if link.startswith('right_hand_'):fingers.add(link.split('_')[2])
        if b==floor:down=True
        normal_z=-c.frame[2] if on_first else c.frame[2]
        if geom_names[b].startswith(('target_cell09_shelf','target_cell09_dunnage','target_cell09_saddle')) and normal_z>.17:
            support=True
    orient=np.degrees(np.arccos(np.clip((np.trace(rotation.T@scorer.xmat[piece].reshape(3,3))-1)/2,-1.,1.)))
    return dict(t=round(float(d.time),3),phase=p.phase,closure=round(float(p.closure),3),
                z_m=round(float(scorer.xpos[piece,2]),4),to_seat_mm=round(1000*np.linalg.norm(scorer.xpos[piece]-target),1),
                orientation_error_deg=round(float(orient),2),hand=sorted(fingers),support=bool(support),floor=bool(down),contact=sorted(touch))
trace=[score()]
states={k:[] for k in ('time','qpos','qvel','ctrl')}
engine=factory_engine(job)
for step in range(400):
    if step%25==0:
        while live_orders_active():sleep(.3)
    engine.control_cycle(job);job.control_tick()
    for k in states:states[k].append(np.copy(getattr(d,k)))
    trace.append(score())
    if job.final_evaluated:break
capture.close();job.close()
np.savez_compressed(output/'fresh-bus.npz',**packets)
np.savez_compressed(output/'trajectory.npz',**states)
free=None;first_drop=None
for x in trace:
    if x['contact']:free=None
    else:
        free=max(free or x['z_m'],x['z_m'])
        if free-x['z_m']>=.03 or x['floor']:
            first_drop=first_drop or x['t']
    if x['floor']:first_drop=first_drop or x['t']
r=dict(branch=mode,source_run=source.name,source_physics_sha256=sha256((HERE/'physics.py').read_bytes()).hexdigest(),
       source_trajectory_sha256=sha256((source/'trajectory.npz').read_bytes()).hexdigest(),
       checkpoint_time_s=float(initial['time']),initial_state_sha256=state_sha,recorded_sensor_prefix_ticks=source_prefix_ticks,guard_prefix_ticks=idx+1,
       max_prior_command_difference=worst,restored_without_solver_warmstart=True,fresh_head_frames=job.camera_captures['head'],
       end_phase=p.phase,end_status=p.status,first_drop_s=first_drop,guard=audit,
       sample_count=len(trace),any_open=any(x['phase']=='open' for x in trace),
       accepted=(p.phase=='seated_hatch_verified'),trace=trace)
(output/'result.json').write_text(json.dumps(r,separators=(',',':'),default=lambda x:x.item())+'\n')
print(mode,r['end_phase'],r['first_drop_s'],r['initial_state_sha256'],trace[-1],flush=True)
