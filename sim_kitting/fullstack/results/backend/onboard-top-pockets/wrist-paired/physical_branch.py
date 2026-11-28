"""Restore an archived plant at verification, then run only the real sensor-driven policy."""
import argparse
import json
from pathlib import Path

import mujoco
import numpy as np

from sim_kitting.fullstack.onboard_control import OnboardJob
from sim_kitting.fullstack.onboard_state import MotorBus
from sim_kitting.fullstack.onboard_vision import OnboardImager
from sim_kitting.fullstack.onboard_trials import HERE
from sim_kitting.fullstack.factory_cycle import factory_engine
from sim_kitting.fullstack.onboard_score import target_point
from sim_kitting.locomotion.aisle import HOME

args=argparse.ArgumentParser()
args.add_argument('folder',type=Path);args.add_argument('output',type=Path);cli=args.parse_args()
order=json.loads((cli.folder/'summary.json').read_text())['orders'][0]
job=OnboardJob(orders=[(order['source'],order['target'])],seed=0,sensor_profile='head-wrist-rgbd',
               gait='sonic-aisle',models=HERE/'.sonic-models',inspection_recovery=True,serial_stock=True,
               wrist_paired_seat=True)
policy=job.policy
world=mujoco.MjModel.from_xml_path(str(cli.folder/'scene.xml'))
assert world.nq==job.model.nq and world.nu==job.model.nu
plant=mujoco.MjData(world)
job.imager.close();job.model=world;job.data=plant;job.imager=OnboardImager(world,'head-wrist-rgbd');job.motor_bus=MotorBus(world)
world.opt.timestep=.004
trace=np.load(cli.folder/'trajectory.npz')
tick=np.flatnonzero(trace['phase']=='verify_placement')[0]
for field in ('qpos','qvel','ctrl'):getattr(plant,field)[:]=trace[field][tick]
plant.time=trace['time'][tick];mujoco.mj_forward(world,plant)
start=float(plant.time)
policy.phase=job.phase='verify_placement';policy.clock=policy.phase_start=policy.order_start=start
policy.targetq[:]=job.motor_bus.read(plant).position
policy.action=np.clip((policy.targetq[policy.leg_a]-np.array(HOME))/.25,-8,8)
job.targetq[:]=policy.targetq;job.kp[:]=policy.kp;job.kd[:]=policy.kd;job.upper[:]=False
sim=factory_engine(job);timeline=[];previous=-1
for i in range(250):
    job.control_tick()
    if policy.release_last_exposure>previous:
        previous=policy.release_last_exposure
        timeline.append(dict(t=float(previous),samples=len(policy.release_samples),pair_count=policy.fixes['wrist_relative_placement']))
    if job.final_evaluated:break
    sim.control_cycle(job)
# This out-of-band scoring block runs after the final controller decision.
body=world.body(order['unit']).id;goal,att=target_point(world,body,order['target'],order['family'])
posmm=1000*np.linalg.norm(plant.body(body).xpos-goal)
deg=np.rad2deg(np.arccos(np.clip((np.trace(att.T@plant.body(body).xmat.reshape(3,3))-1)/2,-1.,1.)))
result=dict(source=cli.folder.name,backend='MuJoCo Warp',hardware='head and wrist RGB-D, no physical waist change',start=start,
            end=float(plant.time),decision=policy.phase,measured_success=policy.attempt_log[-1]['measured_success'],
            final_position_mm=float(posmm),final_angle_deg=float(deg),timeline=timeline,policy_score_inputs=0)
cli.output.write_text(json.dumps(result,indent=2));print({k:v for k,v in result.items() if k!='timeline'},flush=True);job.close()
