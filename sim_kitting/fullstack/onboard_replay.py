"""Reproduce a run's commands from the recorded G1 sensor bus in an empty world."""
import argparse
from hashlib import sha256
import json
from pathlib import Path

import cv2
import mujoco
import numpy as np

from .onboard_control import OnboardPolicy
from .onboard_recovery import InspectionPolicy
from .onboard_state import MotorSample
from .onboard_trials import HERE, dump
from .onboard_vision import CameraFrame
from .nissan_parts import register_nissan_parts


def camera_frame(folder, row):
    rgb=cv2.cvtColor(cv2.imread(str(folder/row['rgb'])),cv2.COLOR_BGR2RGB)
    if sha256(rgb.tobytes()).hexdigest()!=row['rgb_sha256']:
        raise ValueError('RGB bytes differ from the original exposure')
    depth=None
    if 'depth' in row:
        with np.load(folder/row['depth'],allow_pickle=False) as src:
            depth=src['depth']
        if sha256(depth.tobytes()).hexdigest()!=row['depth_sha256']:
            raise ValueError('Depth bytes differ from the original exposure')
    return CameraFrame(rgb,depth,row['fovy'],row['name'],row['t'])


def sensor_policy(model,recipe):
    options=recipe['options']
    if options.get('mixed_workcell'):
        from .onboard_mixed import MixedShipmentPolicy
        cls=MixedShipmentPolicy
    elif options.get('posture_seating'):
        from .onboard_seating import SeatingPolicy
        cls=SeatingPolicy
    else:
        cls=InspectionPolicy if options['inspection_recovery'] else OnboardPolicy
    motion={key:True for key in ('guarded_aisle','reset_rack_velocity') if options.get(key)}
    policy=cls(model,tuple(recipe['orders']),recipe['gait'],HERE/'.sonic-models',recipe['profile'],**motion)
    policy.measured_dwell=options.get('use_encoder_arrival',False)
    policy.rack_relative_pillar_release=options.get('rack_relative_pillar_release',False)
    if options.get('flush_serials') and not options.get('mixed_workcell'):
        from .onboard_flush import FlushSerialVision
        policy.vision=FlushSerialVision(metric_depth=True) if options.get('metric_serials') else FlushSerialVision()
    if options.get('hatch_free_turn'):
        from .onboard_hatch_turn import enable_hatch_turn
        if options.get('turn_through_insertion'):
            enable_hatch_turn(policy,through_insertion=True)
        else:
            enable_hatch_turn(policy)
    if options.get('backdoor_grip'):
        from .onboard_trim_grip import enable_backdoor_grip
        enable_backdoor_grip(policy)
    if options.get('hatch_lateral_release'):
        from .onboard_hatch_release import enable_hatch_lateral_release
        enable_hatch_lateral_release(policy)
    return policy


def dark_camera_check(model, recipe, bus, exposures, folder):
    policy=sensor_policy(model,recipe)
    first={}
    for row in exposures.values():
        if row['camera'] not in first:
            first[row['camera']]=camera_frame(folder,row)
    for i,t in enumerate(bus['time']):
        if t>3.5:
            break
        frames={}
        for key,exposure in first.items():
            stamp=bus[key][i]
            if stamp>=0:
                depth=None if exposure.depth is None else np.full_like(exposure.depth,np.nan)
                frames[key]=CameraFrame(np.zeros_like(exposure.rgb),depth,exposure.fovy,exposure.name,stamp)
        sample=MotorSample(t,*(bus[k][i] for k in ('position','velocity','gyro','acceleration')))
        policy.update(sample,frames)
        if policy.status=='operator_required':
            break
    if policy.phase!='head_localization_unavailable' or policy.nav.fixes:
        raise ValueError('The blind-start check did not stop at head localization.')
    return {'stop':policy.phase,'seconds':float(t),'tag_fixes':policy.nav.fixes}


def replay(folder):
    register_nissan_parts()
    recipe=json.loads((folder/'work-order.json').read_text())
    model=mujoco.MjModel.from_xml_path(str(folder/'robot-calibration.xml'))
    roots=np.flatnonzero(model.body_parentid[1:]==0)+1
    if len(roots)!=1 or model.body(int(roots[0])).name!='pelvis' or model.nq!=model.nu+7:
        raise ValueError('Expected a world containing only the G1')
    policy=sensor_policy(model,recipe)
    image_dir=folder/'sensors'
    exposures={(r['camera'],r['t']):r for r in json.loads((image_dir/'exposures.json').read_text())}
    path=folder/'robot-bus.npz'
    with np.load(path,allow_pickle=False) as src:
        bus={key:src[key] for key in src}
    worst=0.
    checked=0
    for i,t in enumerate(bus['time']):
        frames={key:camera_frame(image_dir,exposures[key,bus[key][i]]) for key in ('head','wrist') if bus[key][i]>=0}
        checked+=len(frames)
        sample=MotorSample(t,*(bus[k][i] for k in ('position','velocity','gyro','acceleration')))
        command=policy.update(sample,frames)
        for actual,name in ((command,'command'),(policy.kp,'kp'),(policy.kd,'kd')):
            diff=np.max(np.abs(actual-bus[name][i]))
            if not np.isfinite(diff) or diff>1e-7:
                raise ValueError(f'{name} differed by {diff} at {t:.3f}s')
            worst=max(worst,float(diff))
        if (policy.phase, policy.status)!=(bus['phase'][i],bus['status'][i]):
            raise ValueError(f'Controller decision differed at {t:.3f}s')
    blind=dark_camera_check(model,recipe,bus,exposures,image_dir)
    return dict(passed=True,ticks=len(bus['time']),checked_exposures=checked,max_command_delta=worst,
                terminal_phase=policy.phase,seconds=float(bus['time'][-1]),
                robot_bus_sha256=sha256(path.read_bytes()).hexdigest(),
                dark_camera_replay=blind,
                replay_inputs=['robot calibration','work order','joint encoders','gyro','accelerometer','timestamped camera frames'])


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('run_dir',type=Path)
    args=p.parse_args()
    result=replay(args.run_dir)
    dump(args.run_dir/'sensor-replay.json',result)
    print(json.dumps(result))
