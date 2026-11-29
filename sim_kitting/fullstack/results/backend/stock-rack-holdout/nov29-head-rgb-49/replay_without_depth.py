"""Remove all depth from the four recorded RGB-D successes/failures without changing their RGB or bus."""
from hashlib import sha256
from pathlib import Path
import json
import sys
import numpy as np
import cv2
import mujoco
from sim_kitting.fullstack.onboard_control import OnboardPolicy
from sim_kitting.fullstack.onboard_recovery import InspectionPolicy
from sim_kitting.fullstack.onboard_hatch_source import enable_source_pinch
from sim_kitting.fullstack.onboard_hatch_withdrawal import enable_hatch_withdrawal
from sim_kitting.fullstack.onboard_top_empty import enable_top_inspection
from sim_kitting.fullstack.onboard_vision import CameraFrame
from sim_kitting.fullstack.onboard_state import MotorSample
from sim_kitting.fullstack.onboard_trials import HERE
from sim_kitting.fullstack.nissan_parts import register_nissan_parts

study=Path(sys.argv[1]).resolve() if len(sys.argv)>1 else Path(__file__).resolve().parent
plan=json.loads((study/'protocol.json').read_text())
register_nissan_parts()
out=[]
for order in plan['cases']:
    fname=f"{plan['cohort']}-{order['seed']}-head-rgbd-s{order['source']:02d}"
    folder=HERE/'results/onboard'/fname
    recipe=json.loads((folder/'work-order.json').read_text())
    model=mujoco.MjModel.from_xml_path(str(folder/'robot-calibration.xml'))
    assert model.nq==model.nu+7 and model.body(1).name=='pelvis'
    policy=InspectionPolicy(model,tuple(recipe['orders']),recipe['gait'],HERE/'.sonic-models','head-rgb')
    assert policy.cameras==('head',)
    enable_top_inspection(policy);enable_hatch_withdrawal(policy,enable_source_pinch(policy))
    photo=folder/'sensors'
    saved={r['t']:r for r in json.loads((photo/'exposures.json').read_text())}
    with np.load(folder/'robot-bus.npz') as source:b={k:source[k] for k in source}
    equal=0;exposures=0;worst=0.;first=None
    for i,t in enumerate(b['time']):
        frames={}
        if b['head'][i]>=0:
            picture=saved[b['head'][i]]
            rgb=cv2.cvtColor(cv2.imread(str(photo/picture['rgb'])),cv2.COLOR_BGR2RGB)
            assert sha256(rgb.tobytes()).hexdigest()==picture['rgb_sha256'] and picture['camera']=='head'
            # No range image is ever read from disk in this counterfactual.
            frames['head']=CameraFrame(rgb,None,picture['fovy'],picture['name'],picture['t'])
            exposures+=1
        assert b['wrist'][i]<0
        sample=MotorSample(t,*(b[k][i] for k in ('position','velocity','gyro','acceleration')))
        cmd=policy.update(sample,frames)
        diff=max(float(np.max(np.abs(a-b[k][i]))) for a,k in [(cmd,'command'),(policy.kp,'kp'),(policy.kd,'kd')])
        if diff>1e-7 or policy.phase!=b['phase'][i] or policy.status!=b['status'][i]:
            first=dict(t=round(float(t),3),candidate_phase=policy.phase,original_phase=str(b['phase'][i]),command_delta_rad=diff)
            break
        equal+=1;worst=max(worst,diff)
    out.append(dict(run=fname,total=len(b['time']),matching_decisions_and_motor_updates=equal,head_rgb_images=exposures,
                    depth_images_loaded=0,depth_images_passed_to_policy=0,max_matching_prefix_delta=worst,
                    first_difference=first,final_phase=policy.phase))
(study/'control-replay-without-depth.json').write_text(json.dumps(out,indent=2)+'\n')
print(out,flush=True)
