"""Run an instrumented sensor-only G1 work order on the local MuJoCo Warp GPU."""
import argparse
from contextlib import ExitStack
from hashlib import sha256
import json
import math
from pathlib import Path
import platform
import time
import xml.etree.ElementTree as ET

import mujoco
import numpy as np

from .compact_cell import SEQUENCE, TARGETS, cell
from .onboard_score import score_trace

HERE = Path(__file__).resolve().parent
PROFILES = ('head-rgb', 'head-rgbd', 'head-wrist-rgbd', 'head-rack-rgbd')


def dump(path, data):
    tmp = path.with_suffix('.partial')
    tmp.write_text(json.dumps(data, indent=2, allow_nan=False)+'\n')
    tmp.replace(path)


def policy_options():
    path=HERE/'onboard-settings.json'
    options=json.loads(path.read_text()) if path.exists() else {}
    defaults={'inspection_recovery': False, 'serial_stock': False, 'hatch_flange_clearance':False,'top_receiver_recess':False,'original_d03_receiver':False,'whole_body_reach':False,'held_load_gaze':False,'full_receiving_inserts':False,'low_top_entry':False,'hatch_thumb_recess':False,'clear_view_withdrawal':False,'continue_after_failure':False,'calm_empty_walk':False,'stow_empty_arm':False,'reset_empty_arm':False,'upright_torso_walk':False,'bounded_insert':False,'release_arrival_check':False,'staged_flange_closure':False,'hatch_side_aim':False,'still_flange_release':False,'rack_relative_release':False}
    if options.keys()-defaults.keys() or any(type(v) is not bool for v in options.values()):
        raise ValueError('Invalid frozen onboard policy settings')
    return {**defaults, **options}


def fingerprints():
    policy = ('onboard_torso.py','onboard_rack_camera.py','onboard_top_entry.py','onboard_gaze.py','onboard_whole_body.py','onboard_hatch_withdrawal.py','onboard_hatch_source.py','onboard_top_empty.py','onboard_look_stance.py','onboard_top_receiver.py','onboard_control.py','onboard_state.py','onboard_part.py','onboard_vision.py',
              'physics.py','compact_job.py','compact_navigation.py','compact_cell.py','sonic_rack.py',
              'sonic.py','sonic_transfer.py','nissan_parts.py','warp_cycle.py','warp_backend.py',
              'onboard_trials.py','onboard_score.py','onboard_capture.py','head_camera.py','physics_flange.py',
              '../kitting_sim.py','../locomotion/aisle.py','../physics/industrial_cell.py',
              '../locomotion/walk_weights.npz')
    policy += ('wrist_mount.py','onboard_recovery.py','onboard_lower_shelf.py','onboard_labels.py','onboard-settings.json',
               'factory_cycle.py','robot_self_contact.py','onboard_fixture.py')
    policy += ("onboard_observer_writer.py",)
    # Include physical landmark bitmaps, which determine what the robot can see.
    policy+=tuple(str(p.relative_to(HERE)) for p in sorted((HERE/'tags').glob('dock_tag_*.png')))
    return {name:sha256((HERE/name).read_bytes()).hexdigest() for name in policy}


def yaw_q(degrees):
    r=math.radians(degrees)*.5
    return [math.cos(r),0,0,math.sin(r)]


def randomize_world(job, seed):
    # The work order contains only the nominal rack slot and part SKU. Never send these offsets to control.
    m,d=job.model,job.data
    rng=np.random.default_rng(seed)
    xy=rng.uniform([-.055,-.080],[.055,.080])
    yaw=rng.uniform(-12,12)
    d.qpos[:2]+=xy; d.qpos[3:7]=yaw_q(yaw)
    initial={'robot':{'xyz_m':d.qpos[:3].tolist(),'offset_xy_m':xy.tolist(),'yaw_deg':yaw},'parts':{}}
    for i in range(15):
        unit=f'part_{i+1:02d}'; adr=m.joint(unit+'_free').qposadr.item()
        offset=rng.uniform([-.008,-.012],[.008,.012]); angle=rng.uniform(-12,12)
        d.qpos[adr:adr+2]=cell('source',i)[:2]+offset
        d.qpos[adr+3:adr+7]=yaw_q(angle)
        initial['parts'][unit]={'offset_xy_m':offset.tolist(),'yaw_deg':angle,'xyz_m':d.qpos[adr:adr+3].tolist()}
    mujoco.mj_forward(m,d)
    return initial


# Gait for this cohort: the Unitree walker alone. The SONIC tracker is not blended into the carry.
def run(out, profile, seed, source=None, cohort='onboard-v1', audit=None, gait='unitree'):
    from .onboard_control import OnboardJob
    from .factory_cycle import factory_engine
    from .interactive_budget import enter_live_order, live_orders_active
    import fcntl
    out=Path(out); out.mkdir(parents=True, exist_ok=True)
    with ExitStack() as cleanup, (out/'.trial-lock').open('a') as lock:
        fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        if (out/'onboard-score.json').exists():
            existing=json.loads((out/'onboard-score.json').read_text())
            if (existing['profile'],existing['seed'],existing['cohort'],existing['kind'],existing['by_order'][0]['source']) != (
                    profile,seed,cohort,('lane' if source else 'shipment'),source or SEQUENCE[0]+1):
                raise ValueError('This run identifier already holds a different experiment.')
            return existing
        interactive=(out/'station-request.json').is_file()
        import os
        observer = None
        if interactive and os.environ.get("R2R_ONBOARD_OBSERVER") == "1":
            from .onboard_observer_writer import ObserverPose
            observer = ObserverPose(out)
        if interactive:
            cleanup.callback(enter_live_order('onboard-'+out.name))
        seq=list(zip(SEQUENCE,TARGETS))
        if source is not None:
            seq=[row for row in seq if row[0]==source-1]
            if len(seq)!=1:raise ValueError('Source cell must be 1 through 15.')
        init_time=time.perf_counter()
        dump(out/'progress.json',{'phase':'Initializing the GPU workcell','sim_seconds':0})
        options=policy_options()
        job=OnboardJob(orders=seq,sensor_profile=profile,seed=0,fixture_set='pilot',gait=gait,
                       models=HERE/'.sonic-models',**options)
        initial=randomize_world(job,seed)
        scene=ET.fromstring(job.xml)
        scene.find('option').set('timestep','.004')
        (out/'scene.xml').write_text(ET.tostring(scene,encoding='unicode'))
        job.model.opt.timestep=.004
        # Motor PD may read only motor encoders. A true-state generalized-bias feedforward is prohibited.
        job.upper=np.zeros(job.model.nu,dtype=bool)
        engine=factory_engine(job)
        from .onboard_capture import SensorRecorder
        recorder=SensorRecorder(out/"sensors")
        recorder.tap(job.imager)
        policy_times=[]
        from .onboard_state import robot_calibration_xml
        (out/'robot-calibration.xml').write_text(robot_calibration_xml(job.xml))
        dump(out/'work-order.json',dict(orders=job.policy.orders,profile=profile,gait=gait,options=options))
        packets={k:[] for k in ('time','position','velocity','gyro','acceleration','head','wrist','rack',
                                'command','kp','kd','status','phase')}
        update_policy=job.policy.update
        def timed_update(sample, frames):
            for key in ('time','position','velocity','gyro','acceleration'):
                value=getattr(sample,key)
                packets[key].append(value.copy() if isinstance(value,np.ndarray) else value)
            for key in ('head','wrist','rack'):
                packets[key].append(frames[key].timestamp if key in frames else -1)
            begin=time.perf_counter()
            command=update_policy(sample,frames)
            policy_times.append(time.perf_counter()-begin)
            for key,value in (('command',command.copy()),('kp',job.policy.kp.copy()),('kd',job.policy.kd.copy()),
                              ('status',job.policy.status),('phase',job.policy.phase)):
                packets[key].append(value)
            return command
        job.policy.update=timed_update
        physics_seconds=0.
        start=time.perf_counter()
        values={k:[] for k in ('time','qpos','qvel','ctrl','phase','order_index','active_part','source_slot','target_slot')}
        prev_phase=None
        next_budget=0.
        paused_wall=0.
        try:
            while True:
                now=time.perf_counter()
                if not interactive and now>=next_budget:
                    wait=now
                    while live_orders_active():
                        time.sleep(.25)
                    paused_wall+=time.perf_counter()-wait
                    next_budget=time.perf_counter()+.5
                if job.data.time>(1+len(seq))*150:
                    raise TimeoutError('Controller exceeded total simulated work-order time')
                job.control_tick()
                order=job.orders[job.order_index]
                t=float(job.data.time)
                for name,v in (('time',t),('qpos',job.data.qpos.copy()),('qvel',job.data.qvel.copy()),
                               ('ctrl',job.data.ctrl.copy()),('phase',job.phase),('order_index',job.order_index),
                               ('active_part',order['unit']),('source_slot',order['source']),('target_slot',order['target'])):
                    values[name].append(v)
                if observer is not None:
                    observer.publish(t, values["qpos"][-1], job.phase, order["unit"], job.final_evaluated)
                if job.phase!=prev_phase or len(values['time'])%50==1:
                    dump(out/'progress.json',dict(phase=job.phase,sim_seconds=round(t,3),
                                                  source=order['source']+1,destination=order['target']+1,status=job.status))
                    prev_phase=job.phase
                if job.final_evaluated:
                    break
                step_begin=time.perf_counter()
                engine.control_cycle(job)
                physics_seconds+=time.perf_counter()-step_begin
        finally:
            active_wall=time.perf_counter()-start-paused_wall
            recorder.close()
            if hasattr(job,'close'):job.close()
        trace={key:np.asarray(items) for key,items in values.items()}
        with (out/'trajectory.partial').open('wb') as f: np.savez_compressed(f,**trace)
        (out/'trajectory.partial').replace(out/'trajectory.npz')
        with (out/'robot-bus.partial').open('wb') as f:np.savez_compressed(f,**packets)
        (out/'robot-bus.partial').replace(out/'robot-bus.npz')
        inputs=job.vision_evidence()
        stop=job.phase
        log=job.attempt_log
        if log: stop=log[-1].get('reason') or stop
        skips=inputs.get('skipped_orders') or []
        if inputs.get('stop_while_leaving'):
            stop=inputs['stop_while_leaving']+('_after_placing_a_part' if inputs.get('stopped_after_placing') else '_after_giving_up_a_part')
        elif skips and job.status=='complete':
            stop=f'order_finished_with_{len(skips)}_parts_given_up'
        physics=engine.evidence()
        rows=score_trace(job.model,trace,job.orders,initial,stop,physics,log)
        done=sum(r['accepted'] for r in rows)
        autonomous=sum(r['accepted'] and not r['operator_intervention'] for r in rows)
        attempted=sum(r['attempted'] for r in rows)
        sim=float(trace['time'][-1])
        hardware={'physics_device':physics['device_name'],'inference_device':platform.processor() or 'workstation CPU',
                  'vision_device':'OpenCV on CPU, simulated camera images rendered on RTX 5090','jetson_orin_benchmarked':False}
        hardware['policy_update_ms']={
            'median':round(1000*float(np.median(policy_times)),3),
            'p95':round(1000*float(np.percentile(policy_times,95)),3),
            'samples':len(policy_times),
        }
        if Path('/proc/cpuinfo').is_file():
            for line in Path('/proc/cpuinfo').read_text().splitlines():
                if line.startswith('model name'):
                    hardware['inference_device']=line.split(':',1)[1].strip();break
        hashes=fingerprints()
        audit_file=Path(audit) if audit else HERE/'results/onboard-audit.json'
        evidence=json.loads(audit_file.read_text()) if audit_file.is_file() else {}
        audit_hashes=evidence.get('source_hashes',{})
        audited=evidence.get('passed') is True and hashes==audit_hashes
        provenance=dict(audit_passed=audited,audit_status='Verified' if audited else 'Boundary verification pending',
                        code_sha256=hashes,physics_resets=0,vision=inputs,policy_options=options,
                        robot_bus_sha256=sha256((out/'robot-bus.npz').read_bytes()).hexdigest(),
                        trajectory_sha256=sha256((out/'trajectory.npz').read_bytes()).hexdigest(),
                        physical_assumptions='Proxy parts and racks, marked parts and surveyed printed landmarks. Factory dimensions, optics and friction have not been measured.')
        summary=dict(orders=job.orders,orders_requested=len(seq),orders_attempted=attempted,completed=done,
                     correctly_occupied_targets=sum(r.get('in_assigned_pocket',False) for r in rows),
                     layout='compact perpendicular racks',t=sim,status=job.status,final_phase=stop,
                     success=autonomous==len(seq),completed_without_help=autonomous,
                     physics=physics,backend=physics,locomotion=gait,
                     trajectory_sha256=provenance['trajectory_sha256'],controller_decisions=log)
        dump(out/'summary.json',summary)
        score=dict(run_id=out.name,kind='lane' if source else 'shipment',cohort=cohort,profile=profile,
                   seed=seed,requested=len(seq),attempted=attempted,accepted=done,drops=sum(r['drop'] for r in rows),
                   completed_without_help=autonomous,parts_given_up=len(skips),
                   operator_interventions=sum(r['operator_intervention'] for r in rows),
                   sim_seconds=round(sim,3),wall_seconds=round(active_wall,3),wall_setup_seconds=round(start-init_time,3),
                   real_time_factor=round(sim/active_wall,3),initial_pose=initial,by_order=rows,
                   physics_wall_seconds=round(physics_seconds,3),policy_wall_seconds=round(sum(policy_times),3),
                   training_episodes={'human_video':0,'teleoperation':0,'simulation':0},
                   hardware=hardware,provenance=provenance,stop=stop)
        recorder.movie(sim, provenance['trajectory_sha256'])
        dump(out/'onboard-score.json',score)
        dump(out/'progress.json',{'phase':stop,'sim_seconds':round(sim,3),'status':job.status})
        return score


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run_dir',type=Path)
    parser.add_argument('--profile',choices=PROFILES,required=True)
    parser.add_argument('--seed',type=int,required=True)
    parser.add_argument('--source',type=int,choices=range(1,16))
    parser.add_argument('--cohort',default='onboard-v1')
    args=parser.parse_args()
    row=run(args.run_dir,args.profile,args.seed,args.source,args.cohort)
    print(json.dumps({k:row[k] for k in ('run_id','profile','attempted','accepted','drops','stop','sim_seconds')}))


if __name__=='__main__':main()
