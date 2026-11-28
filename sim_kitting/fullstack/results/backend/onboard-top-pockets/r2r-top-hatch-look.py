"""Free G1 stance/verification exercise, starting at the archived withdraw-complete boundary."""
import argparse,json,xml.etree.ElementTree as ET
from pathlib import Path
import mujoco,numpy as np
from sim_kitting.fullstack.onboard_control import OnboardJob
from sim_kitting.fullstack.onboard_top_empty import enable_top_inspection
from sim_kitting.fullstack.factory_cycle import factory_engine
from sim_kitting.fullstack.onboard_trials import HERE
from sim_kitting.fullstack.onboard_score import target_point
from sim_kitting.fullstack.onboard_vision import OnboardImager
from sim_kitting.fullstack.onboard_state import MotorBus
pa=argparse.ArgumentParser();pa.add_argument('folder',type=Path);pa.add_argument('output',type=Path);pa.add_argument('--source',type=int,default=2);pa.add_argument('--motion',action='store_true');pa.add_argument('--fast',action='store_true');pa.add_argument('--empty-control',action='store_true');a=pa.parse_args()
i=a.source-1;job=OnboardJob(orders=[(i,i)],seed=0,sensor_profile='head-rgbd',gait='sonic-aisle',models=HERE/'.sonic-models',inspection_recovery=True,serial_stock=True)
p=job.policy; modelp=mujoco.MjModel.from_xml_path(str(a.folder/'scene.xml'));data=mujoco.MjData(modelp)
assert modelp.nq==job.model.nq and modelp.nu==job.model.nu
job.imager.close();job.model=modelp;job.data=data;job.imager=OnboardImager(modelp,'head-rgbd');job.motor_bus=MotorBus(modelp);modelp.opt.timestep=.004
t=np.load(a.folder/'trajectory.npz');beg=np.flatnonzero(t['phase']=='verify_placement')[0]
for name in ('qpos','qvel','ctrl'):getattr(data,name)[:]=t[name][beg]
if a.empty_control:
    # Diagnostic negative: relocate the piece to the factory floor, outside this assigned cell.
    # Only plant initialization sees the altered scene. The hardware interface is identical.
    q=modelp.joint(job.orders[0]['unit']+'_free').qposadr.item();data.qpos[q:q+3]=[1.8,1.8,.06]
data.time=t['time'][beg];mujoco.mj_forward(modelp,data)
p.phase=job.phase='verify_placement';p.phase_start=p.clock=p.order_start=float(data.time);p.targetq[:]=job.motor_bus.read(data).position
p.action=np.clip((p.targetq[p.leg_a]-np.array(__import__('sim_kitting.locomotion.aisle',fromlist=['HOME']).HOME))/.25,-8,8)
job.targetq[:]=p.targetq;job.kp[:]=p.kp;job.kd[:]=p.kd;job.upper[:]=False
ctrl=enable_top_inspection(p,a.motion);engine=factory_engine(job);initial_t=float(data.time);startpelvis=data.body('pelvis').xpos.copy()
order=job.orders[0];body=modelp.body(order['unit']).id;goal,R=target_point(modelp,body,i,order['family'])
initial=1000*np.linalg.norm(data.xpos[body]-goal);records=[];angle_min=1.
for _ in range(250):
 engine.control_cycle(job)
 if a.fast:job.next_frame=-np.inf
 job.control_tick()
 pelvis=data.body('pelvis');angle_min=min(angle_min,pelvis.xmat.reshape(3,3)[2,2])
 records.append(dict(t=float(data.time),pelvis_z=float(pelvis.xpos[2]),travel=float(np.linalg.norm((pelvis.xpos-startpelvis)[:2]))))
 if job.final_evaluated:break
actual=1000*np.linalg.norm(data.xpos[body]-goal)
result=dict(scope='Closed-loop post-withdrawal physics branch only. Plant was restored from the scored work order; controller starts from current encoders, a named empty-hand inspection command, and re-localizes from head images.',backend='MuJoCo Warp',source=a.folder.name,motion=a.motion,empty_control=a.empty_control,fast_camera=a.fast,t0=initial_t,t=float(data.time),status=p.phase,decisions=p.attempt_log,observations=ctrl.notes,physical_score_only=dict(initial_position_error_mm=initial,final_position_error_mm=actual,pelvis_shift_mm=(1000*(data.body('pelvis').xpos-startpelvis)).tolist(),peak_xy_m=max(t['travel'] for t in records),minimum_upright_cosine=angle_min))
a.output.write_text(json.dumps(result,indent=2)+'\n');print(result['status'],len(ctrl.notes),sum(1 for e in ctrl.notes if e['serial_pose']),result['physical_score_only']);job.close()
