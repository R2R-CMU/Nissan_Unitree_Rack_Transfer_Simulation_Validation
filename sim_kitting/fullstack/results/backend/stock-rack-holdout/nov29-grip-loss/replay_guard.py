"""Run the candidate against the original two 94-tag sensor recordings until its first changed decision."""
import json,sys
from pathlib import Path
import mujoco
import numpy as np
from sim_kitting.fullstack.onboard_replay import camera_frame
from sim_kitting.fullstack.onboard_recovery import InspectionPolicy
from sim_kitting.fullstack.onboard_hatch_source import enable_source_pinch
from sim_kitting.fullstack.onboard_top_empty import enable_top_inspection
from sim_kitting.fullstack.onboard_hatch_withdrawal import enable_hatch_withdrawal
from sim_kitting.fullstack.onboard_state import MotorSample
from sim_kitting.fullstack.onboard_trials import HERE
from sim_kitting.fullstack.nissan_parts import register_nissan_parts

register_nissan_parts()
records=[]
for src,seed in ((10,2826597556),(8,2081721030)):
    folder=HERE/f'results/onboard/stock-tags94-ba-{seed}-head-rgbd-s{src:02d}'
    work=json.loads((folder/'work-order.json').read_text())
    model=mujoco.MjModel.from_xml_path(str(folder/'robot-calibration.xml'))
    assert model.nq==model.nu+7 and model.body(1).name=='pelvis'
    policy=InspectionPolicy(model,tuple(work['orders']),work['gait'],HERE/'.sonic-models',work['profile'])
    enable_top_inspection(policy);enable_hatch_withdrawal(policy,enable_source_pinch(policy))
    sensors=folder/'sensors';pictures={(r['camera'],r['t']):r for r in json.loads((sensors/'exposures.json').read_text())}
    with np.load(folder/'robot-bus.npz') as f:bus={k:f[k] for k in f}
    equal=0;frames_seen=0;terminal=None;worst=0.
    for i,t in enumerate(bus['time']):
        pictures_now={cam:camera_frame(sensors,pictures[cam,bus[cam][i]]) for cam in ('head','wrist') if bus[cam][i]>=0}
        frames_seen+=len(pictures_now)
        cmd=policy.update(MotorSample(t,*(bus[k][i] for k in ('position','velocity','gyro','acceleration'))),pictures_now)
        if policy.phase!=bus['phase'][i] or policy.status!=bus['status'][i]:
            assert policy.phase=='grip_load_lost' and policy.status=='operator_required' and src==10
            terminal=dict(t=round(t,3),original_phase=str(bus['phase'][i]),candidate_phase=policy.phase,
                          event=policy.events[-1]);break
        err=max(float(np.max(np.abs(a-bus[k][i]))) for a,k in ((cmd,'command'),(policy.kp,'kp'),(policy.kd,'kd')))
        if err>1e-7:raise ValueError((i,t,err))
        worst=max(worst,err);equal+=1
    records.append(dict(run=folder.name,same_outputs_and_decisions=equal,total_original_ticks=len(bus['time']),
                        input_camera_exposures=frames_seen,max_prefix_error=worst,first_changed_decision=terminal,final_phase=policy.phase))
Path(sys.argv[1]).write_text(json.dumps(records,indent=2)+'\n')
print(records)
