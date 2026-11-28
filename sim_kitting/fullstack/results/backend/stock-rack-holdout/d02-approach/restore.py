"""Restore the exact baseline physics and original G1 sensor history at outside-pocket alignment."""
import sys,time,json
from pathlib import Path
from hashlib import sha256
import numpy as np,mujoco
from sim_kitting.fullstack.onboard_trials import HERE,policy_options
from sim_kitting.fullstack.onboard_control import OnboardJob
from sim_kitting.fullstack.onboard_replay import camera_frame
from sim_kitting.fullstack.onboard_state import MotorSample
from sim_kitting.fullstack.factory_cycle import factory_engine
from sim_kitting.fullstack.onboard_score import target_point
from sim_kitting.fullstack.compact_cell import local
folder=Path(sys.argv[1]);out=Path(sys.argv[2]);baseline='--base' in sys.argv[3:]
recipe=json.loads((folder/'work-order.json').read_text())
seq=[(o['source'],o['target']) for o in recipe['orders']]
assert seq==[(1,1)]
j=OnboardJob(orders=seq,seed=2946971498,sensor_profile=recipe['profile'],gait=recipe['gait'],models=HERE/'.sonic-models',**policy_options())
m,d=j.model,j.data;m.opt.timestep=.004;j.upper[:]=False
p=j.policy
if baseline:
    g=j.pillar_entry
    p.update=g.update_original;p._run_task_policy=g.run_original;p._goto=g.goto_original;p._ik=g.ik_original
bus=np.load(folder/'robot-bus.npz');tr=np.load(folder/'trajectory.npz')
cut=np.flatnonzero(tr['phase']=='preinsert')[0]-1
photo=folder/'sensors';imgs={(r['camera'],r['t']):r for r in json.loads((photo/'exposures.json').read_text())}
last=-np.inf;worst=0.
for i in range(cut+1):
    t=bus['time'][i];frames={k:camera_frame(photo,imgs[k,bus[k][i]]) for k in ('head','wrist') if bus[k][i]>=0}
    if frames:last=t
    q=p.update(MotorSample(t,*(bus[k][i] for k in ('position','velocity','gyro','acceleration'))),frames)
    worst=max(worst,float(np.max(abs(q-bus['command'][i]))))
    assert worst<1.e-7 and p.phase==tr['phase'][i],(i,float(t),worst,p.phase)
j.targetq[:]=q;j.kp[:]=p.kp;j.kd[:]=p.kd;j.last_capture_time=last;j.next_frame=last+.12;j.phase=p.phase
for k in ('qpos','qvel','ctrl'):getattr(d,k)[:]=tr[k][cut]
d.time=tr['time'][cut];t0=float(d.time);mujoco.mj_forward(m,d)
e=factory_engine(j)
target=m.body('part_02').id;goal,rot=target_point(m,target,1,'lh_upper_b_pillar')
samples=[];lastphase=None
station=HERE/'results/onboard/.station.json'
for it in range(1050):
    if it%20==0:
        while station.exists() and json.loads(station.read_text()).get('status') in ('queued','running','rendering'):time.sleep(1)
    e.control_cycle(j);j.control_tick()
    if p.phase!=lastphase or it%10==0:
        R=d.xmat[target].reshape(3,3)
        samples.append(dict(t=round(float(d.time),3),phase=p.phase,pos_err_mm=np.round(1000*(local('target',d.xpos[target])-local('target',goal)),2).tolist(),
                            rot_err_deg=round(float(np.degrees(np.arccos(np.clip((np.trace(rot.T@R)-1)/2,-1,1)))),2)))
    lastphase=p.phase
    if j.final_evaluated:break
record=dict(run=folder.name,mode='restored state (no solver warmstart)',baseline=baseline,backend='MuJoCo Warp',seed=2946971498,source_ticks_replayed=int(cut+1),original_max_motor_error=worst,
    state_sha256=sha256(tr['qpos'][cut].tobytes()+tr['qvel'][cut].tobytes()+tr['ctrl'][cut].tobytes()).hexdigest(),start_s=t0,end_s=float(d.time),
    result=p.phase,attempt_log=p.attempt_log,events=p.events,measured=j.pillar_entry.notes,independent_physical_samples=samples)
j.close();out.write_text(json.dumps(record,indent=2,default=lambda x:x.item() if isinstance(x,np.generic) else str(x)))
print('Restored',baseline,record['result'],samples[-1],flush=True)
