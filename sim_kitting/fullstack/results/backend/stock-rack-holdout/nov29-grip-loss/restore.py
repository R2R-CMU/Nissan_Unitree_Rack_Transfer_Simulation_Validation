"""Compare checkpoint continuations of the same rack: restore physical state only in the plant."""
import argparse,json,time
from hashlib import sha256
from pathlib import Path
import mujoco
import numpy as np
from sim_kitting.fullstack.onboard_control import OnboardJob
from sim_kitting.fullstack.onboard_replay import camera_frame
from sim_kitting.fullstack.onboard_state import MotorSample
from sim_kitting.fullstack.onboard_trials import HERE,policy_options
from sim_kitting.fullstack.factory_cycle import factory_engine
from sim_kitting.fullstack.interactive_budget import live_orders_active

args=argparse.ArgumentParser(description=__doc__)
args.add_argument('branch');args.add_argument('output',type=Path);args=args.parse_args()
f=HERE/'results/onboard/stock-tags94-ba-2826597556-head-rgbd-s10'
recipe=json.loads((f/'work-order.json').read_text())
src=f/'sensors'; jsonload=lambda p:json.loads(p.read_text())
exposures={(v['camera'],v['t']):v for v in jsonload(src/'exposures.json')}
job=OnboardJob(orders=[(o['source'],o['target']) for o in recipe['orders']],seed=0,sensor_profile=recipe['profile'],gait=recipe['gait'],models=HERE/'.sonic-models',**policy_options())
d,m,p=job.data,job.model,job.policy;m.opt.timestep=.004;job.upper[:]=False
with np.load(f/'robot-bus.npz') as z: bus={k:z[k] for k in z}
with np.load(f/'trajectory.npz') as z:
    k=int(np.argmin(np.abs(z['time']-27.88)))
    initial={key:z[key][k].copy() for key in ('time','qpos','qvel','ctrl')}
largest=0.; last=-np.inf
for i,t in enumerate(bus['time'][:k+1]):
    frames={key:camera_frame(src,exposures[key,bus[key][i]]) for key in ('head','wrist') if bus[key][i]>=0}
    if frames:last=t
    values=p.update(MotorSample(t,*(bus[v][i] for v in ('position','velocity','gyro','acceleration'))),frames)
    largest=max(largest,float(np.max(abs(values-bus['command'][i]))))
    assert largest<1e-7 and p.phase==bus['phase'][i]
job.targetq[:]=values;job.kp[:],job.kd[:]=p.kp,p.kd;job.phase=p.phase
job.last_capture_time=last;job.next_frame=last+.12
for key in ('qpos','qvel','ctrl'):getattr(d,key)[:]=initial[key]
d.time=float(initial['time']);mujoco.mj_forward(m,d)
engine=factory_engine(job);pid=m.body('part_10').id;floor=m.geom('floor').id
first_floor=None;first_gap=None;was_opposed=False;log=[]; terminal=None
for i in range(115):
    if i%25==0:
        while live_orders_active():time.sleep(.3)
    engine.control_cycle(job);job.control_tick()
    g=d.contact.geom[:d.ncon]; select=m.geom_bodyid[g]==pid;ix=select.any(axis=1)&(d.contact.dist[:d.ncon]<=.0005)
    other=np.where(select[ix,0],g[ix,1],g[ix,0]); links={m.body(int(m.geom_bodyid[v])).name for v in other}
    digits=sorted({v.split('_')[2] for v in links if v.startswith('right_hand_')})
    opposed='thumb' in digits and bool(set(digits)&{'middle','index'})
    if not opposed and was_opposed and first_gap is None:first_gap=round(d.time,3)
    if floor in other and first_floor is None:first_floor=round(d.time,3)
    was_opposed|=opposed
    if job.final_evaluated and terminal is None:terminal={'t':round(d.time,3),'phase':p.phase}
    log.append({'t':round(d.time,3),'phase':p.phase,'z_m':round(float(d.xpos[pid,2]),4),
                'part_contacts':sorted({m.geom(int(j)).name for j in other}),'right_digits':digits})
    if terminal is not None:break
r={'branch':args.branch,'source_run':f.name,'restored_s':float(initial['time']),
   'checkpoint_sha256':sha256(b''.join(initial[v].tobytes() for v in ('qpos','qvel','ctrl'))).hexdigest(),
   'identical_replayed_ticks':k+1,'max_command_difference_rad':largest,'first_gap_s':first_gap,
   'first_floor_s':first_floor,'terminal':terminal,'last_s':round(d.time,3),
   'controller_events':[e for e in p.events if e.get('event')=='closed_hand_unloaded'],'observations':log,
   'scope':'Original drop approach restored at 27.88 s on both branches. Solver warm start unavailable. Bounded 2.30 s physics window.'}
args.output.write_text(json.dumps(r,indent=2)+'\n');job.close()
print({k:r[k] for k in ('branch','restored_s','identical_replayed_ticks','first_gap_s','first_floor_s','terminal','last_s')})
