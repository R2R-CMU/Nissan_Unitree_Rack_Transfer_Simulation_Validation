"""Compare IMU tilt alone and a head depth correction from identical D02 entry states."""
import argparse
import hashlib
import json
import time
from pathlib import Path

import cv2
import mujoco
import numpy as np

from sim_kitting.fullstack.compact_cell import local
from sim_kitting.fullstack.factory_cycle import factory_engine
from sim_kitting.fullstack.onboard_control import OnboardJob
from sim_kitting.fullstack.onboard_labels import PrintedPartReader
from sim_kitting.fullstack.onboard_replay import camera_frame
from sim_kitting.fullstack.onboard_score import target_point
from sim_kitting.fullstack.onboard_state import MotorSample, rotation
from sim_kitting.fullstack.onboard_top_empty import optical_fit
from sim_kitting.fullstack.onboard_trials import HERE, policy_options


def head_correction(policy):
    previous = policy.update
    detector = PrintedPartReader().detector
    adjustments=[]
    def update(sample, frames):
        target=previous(sample,frames)
        frame=frames.get('head')
        if frame is None or frame.depth is None or policy.phase not in ('preinsert','insert','lower','open','withdraw'):
            return target
        corners,ids,_=detector.detectMarkers(frame.rgb)
        detected={} if ids is None else {int(k):p.reshape(4,2) for k,p in zip(ids.flat,corners)}
        matched=policy.tags.keys() & detected.keys()
        if len(matched)<2:
            return target
        fit=optical_fit(detected,policy.tags,frame.depth,frame.intrinsics(),(.12,3.0))
        if fit is None:
            return target
        body=policy.data.body('pelvis').xmat.reshape(3,3)
        head=policy.data.cam('g1_head_rgb').xmat.reshape(3,3)
        body_from_optical=body.T@head@np.diag([1.,-1.,-1.])
        measured=(fit[0].T@body_from_optical.T)[2]
        predicted=rotation(policy.odometry.quat)[2]
        axis=np.cross(measured,predicted)
        norm=np.linalg.norm(axis)
        angle=np.arctan2(norm,measured@predicted)
        if norm<1.e-8 or angle>np.radians(12):
            return target
        applied=min(.35*angle,np.radians(1.))
        mujoco.mju_quatIntegrate(policy.odometry.quat,axis/norm,applied)
        adjustments.append(dict(t=float(sample.time),tags=sorted(matched),difference_deg=float(np.degrees(angle)),correction_deg=float(np.degrees(applied))))
        return target
    policy.update=update
    return adjustments


def compare(folder, condition, output):
    order=json.loads((folder/'work-order.json').read_text())['orders'][0]
    assert order['source']==order['target']==1
    seed=json.loads((folder/'onboard-score.json').read_text())['seed']
    job=OnboardJob(orders=[(1,1)],seed=seed,sensor_profile='head-rgbd',gait='sonic-aisle',models=HERE/'.sonic-models',**policy_options())
    m,d,p=job.model,job.data,job.policy
    assert abs(m.geom('target_cell02_shelf').pos[2]+m.geom('target_cell02_shelf').size[2]-1.181)<1.e-6
    assert p.model.nq==p.model.nu+7
    m.opt.timestep=.004
    job.upper[:]=False
    with np.load(folder/'robot-bus.npz') as f: bus={k:f[k] for k in f}
    with np.load(folder/'trajectory.npz') as f: tr={k:f[k] for k in ('time','phase','qpos','qvel','ctrl')}
    cut=int(np.flatnonzero(tr['phase']=='preinsert')[0])-1
    photos=folder/'sensors';images={r['t']:r for r in json.loads((photos/'exposures.json').read_text()) if r['camera']=='head'}
    last=-np.inf;worst=0.
    for i,t in enumerate(bus['time'][:cut+1]):
        stamp=bus['head'][i];frames={'head':camera_frame(photos,images[stamp])} if stamp>=0 else {}
        if frames:last=float(t)
        q=p.update(MotorSample(t,*(bus[k][i] for k in ('position','velocity','gyro','acceleration'))),frames)
        for actual,key in ((q,'command'),(p.kp,'kp'),(p.kd,'kd')):
            worst=max(worst,float(np.max(abs(actual-bus[key][i]))))
        assert worst<1.e-7 and p.phase==tr['phase'][i]
    job.targetq[:]=q;job.kp[:]=p.kp;job.kd[:]=p.kd;job.last_capture_time=last;job.next_frame=last+.12;job.phase=p.phase
    for k in ('qpos','qvel','ctrl'):getattr(d,k)[:]=tr[k][cut]
    d.time=tr['time'][cut];mujoco.mj_forward(m,d)
    changes=head_correction(p) if condition=='head-corrected' else []
    engine=factory_engine(job)
    recorder=mujoco.MjData(m);part=m.body(order['serial']).id;floor=m.geom('floor').id
    goal,rot=target_point(m,part,1,order['family']); prefix='target_cell02_';samples=[]
    def record():
        recorder.qpos[:]=d.qpos;mujoco.mj_kinematics(m,recorder);mujoco.mj_comPos(m,recorder);mujoco.mj_collision(m,recorder)
        near=recorder.contact.geom[:recorder.ncon][recorder.contact.dist[:recorder.ncon]<0]
        others=np.r_[near[m.geom_bodyid[near[:,0]]==part,1],near[m.geom_bodyid[near[:,1]]==part,0]]
        names=[m.geom(int(g)).name for g in others];hand={m.body(int(m.geom_bodyid[g])).name for g in others};fingers={s.split('_')[2] for s in hand if s.startswith('right_hand_')}
        r=recorder.xmat[part].reshape(3,3);g=recorder.body('pelvis').xmat.reshape(3,3)[2];est=rotation(p.odometry.quat)[2]
        samples.append(dict(t=round(float(d.time),3),phase=p.phase,seat_offset_mm=(1000*(local('target',recorder.xpos[part])-local('target',goal))).round(2).tolist(),
            attitude_error_deg=round(float(np.degrees(np.arccos(np.clip(est@g,-1,1)))),2),angle_deg=round(float(np.degrees(np.arccos(np.clip((np.trace(rot.T@r)-1)/2,-1,1)))),2),
            pelvis_x_m=round(float(local('target',recorder.body('pelvis').xpos)[0]),4),floor=bool(floor in others),opposed=('thumb' in fingers and bool({'index','middle'}&fingers)),slot=sorted(n for n in names if n.startswith(prefix))))
    record();assert samples[0]['opposed'] and not samples[0]['floor']
    state_hash=hashlib.sha256(b''.join(tr[k][cut].tobytes() for k in ('qpos','qvel','ctrl'))).hexdigest()
    marker=HERE/'results/onboard/.station.json'
    for i in range(2400):
        if i%20==0:
            while marker.is_file() and json.loads(marker.read_text()).get('status') in ('queued','running','rendering'):time.sleep(1)
        engine.control_cycle(job);job.control_tick();record()
        if job.final_evaluated:break
    job.close()
    closest=min(samples,key=lambda s:np.linalg.norm(s['seat_offset_mm']))
    report=dict(source=folder.name,condition=condition,state_sha256=state_hash,replay_ticks=cut+1,max_control_error=worst,backend='MuJoCo Warp',restored_without_warmstart=True,
        limit_s=48,terminal=bool(job.final_evaluated),status=p.status,phase=p.phase,first=samples[0],last=samples[-1],closest_mm=float(np.linalg.norm(closest['seat_offset_mm'])),closest=closest,
        floor=any(s['floor'] for s in samples),slot=any(s['slot'] for s in samples),saw_opposition_at_end=samples[-1]['opposed'],new_head_frames=job.camera_captures['head'],adjustments=changes,samples=samples)
    output.write_text(json.dumps(report,separators=(',',':'))+'\n');print(folder.name,condition,report['closest_mm'],p.phase,report['floor'],len(changes),flush=True)

if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('run',type=Path);parser.add_argument('condition',choices=('stock','head-corrected'));parser.add_argument('output',type=Path);args=parser.parse_args()
    cv2.setNumThreads(1);compare(args.run,args.condition,args.output)
