"""Reconstruct the archived hardware bus with the original host sensor driver; branch a physical World."""
import argparse, json, os
from pathlib import Path
import cv2,mujoco,numpy as np
from sim_kitting.fullstack.onboard_control import OnboardJob
from sim_kitting.fullstack.onboard_state import MotorBus
from sim_kitting.fullstack.onboard_vision import OnboardImager,CameraFrame
from sim_kitting.fullstack.onboard_range_servo import RackRangePolicy
from sim_kitting.fullstack.onboard_trials import HERE
from sim_kitting.fullstack.factory_cycle import factory_engine
from sim_kitting.fullstack.onboard_score import target_point

parser=argparse.ArgumentParser()
parser.add_argument('folder',type=Path);parser.add_argument('out',type=Path);parser.add_argument('--servo',action='store_true');parser.add_argument('--warp',action='store_true');parser.add_argument('--prefix-only',action='store_true')
args=parser.parse_args()
folder=args.folder
trace=np.load(folder/'trajectory.npz')
order=json.loads((folder/'summary.json').read_text())['orders'][0]
job=OnboardJob(orders=[(order['source'],order['target'])],seed=0,sensor_profile='head-wrist-rgbd',gait='sonic-aisle',
               models=HERE/'.sonic-models',inspection_recovery=True,serial_stock=True,wrist_paired_seat=True)
m=mujoco.MjModel.from_xml_path(str(folder/'scene.xml'));m.opt.timestep=.004;d=mujoco.MjData(m)
job.imager.close();job.model=m;job.data=d;job.motor_bus=MotorBus(m);job.imager=OnboardImager(m,'head-wrist-rgbd')
stage='preinsert';cut=int(np.flatnonzero(trace['phase']==stage)[0])
sensors=folder/'sensors';idx=json.loads((sensors/'exposures.json').read_text())
frames_at={}
for row in idx:frames_at.setdefault(row['t'],[]).append(row)
last=-np.inf;p=job.policy;misses=[]
for i in range(cut+1):
    t=float(trace['time'][i]);d.time=t
    for field in ('qpos','qvel','ctrl'):getattr(d,field)[:]=trace[field][i]
    mujoco.mj_forward(m,d)
    packet=job.motor_bus.read(d)
    fs={}
    for info in frames_at.get(round(t,6),[]):
        cam=info['camera'];name='g1_head_rgb' if cam=='head' else 'grasp_face_depth'
        rgb=cv2.cvtColor(cv2.imread(str(sensors/info['rgb'])),cv2.COLOR_BGR2RGB)
        depth=np.load(sensors/info['depth'])['depth']
        fs[cam]=CameraFrame(rgb,depth,float(m.camera(name).fovy[0]),name,info['t'])
    if fs:last=t
    output=p.update(packet,fs)
    if p.phase!=trace['phase'][i]:misses.append((i,round(t,3),p.phase,str(trace['phase'][i])))
if p.phase!=stage or len(misses)>10:
    raise RuntimeError(f'Controller could not reconstruct incoming phase. {len(misses)} mismatches, {misses[:6]}, {misses[-2:]}, phase {p.phase}.')
if args.prefix_only:
    print('Reconstructed phase',p.phase,cut+1,'ticks',len(misses),'mismatches',misses[:2]);exit()
if args.servo:p.__class__=RackRangePolicy
job.last_capture_time=last;job.next_frame=last+.12;job.phase=p.phase
job.targetq[:]=output;job.kp[:]=p.kp;job.kd[:]=p.kd;job.upper[:]=False
sim=factory_engine(job) if args.warp else None
start=float(d.time);steps=[];last_st=stage
for i in range(1450):
    if sim:sim.control_cycle(job)
    else:
        for _ in range(5):
            d.ctrl[:]=np.clip(job.kp*(job.targetq-d.qpos[job.qadr])-job.kd*d.qvel[job.dadr],m.actuator_ctrlrange[:,0],m.actuator_ctrlrange[:,1]);mujoco.mj_step(m,d)
    job.control_tick()
    if i%10==0 or p.phase!=last_st:
        body=m.body(order['unit']).id;goal,att=target_point(m,body,order['target'],order['family'])
        steps.append(dict(t=float(d.time),phase=p.phase,dist_mm=float(np.linalg.norm(d.xpos[body]-goal)*1000),
                          true_pelvis=d.body('pelvis').xpos.tolist(),estimated_pelvis=p.odometry.pos.tolist(),
                          torso_tilt_deg=float(np.rad2deg(np.arccos(np.clip(d.body('pelvis').xmat.reshape(3,3)[2,2],-1,1)))),
                          issued_twist=p.cmd.tolist(),vision=getattr(p,'range_pose',np.zeros(3)).tolist() if getattr(p,'range_pose',None) is not None else None))
    last_st=p.phase
    if job.final_evaluated:break
body=m.body(order['unit']).id;goal,att=target_point(m,body,order['target'],order['family'])
result=dict(backend='MuJoCo Warp' if args.warp else 'native MuJoCo',run=folder.name,servo=args.servo,phase_history_mismatches=misses,
            preinsert_start_s=start,end_s=float(d.time),decision=p.phase,outcome=p.attempt_log,
            final_position_mm=float(np.linalg.norm(d.xpos[body]-goal)*1000),
            final_rotation_deg=float(np.rad2deg(np.arccos(np.clip((np.trace(att.T@d.xmat[body].reshape(3,3))-1)/2,-1,1)))),
            trajectory_samples=steps)
args.out.write_text(json.dumps(result,indent=2));print({k:v for k,v in result.items() if k not in ('trajectory_samples','outcome','phase_history_mismatches')},flush=True);job.close()
