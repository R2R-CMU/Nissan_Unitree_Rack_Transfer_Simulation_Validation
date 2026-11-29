"""Counterfactual sensor replay of a recorded two-camera trajectory in a robot-only model."""
import argparse
from collections import Counter
import json
from pathlib import Path

import cv2
import mujoco
import numpy as np
from sim_kitting.fullstack.onboard_replay import camera_frame, OnboardPolicy, InspectionPolicy, HERE
from sim_kitting.fullstack.onboard_state import MotorSample
from sim_kitting.fullstack.nissan_parts import register_nissan_parts


def sensor_policy(model, recipe):
    options=recipe['options']
    if options.get('posture_seating'):
        from sim_kitting.fullstack.onboard_seating import SeatingPolicy
        cls=SeatingPolicy
    else:
        cls=InspectionPolicy if options['inspection_recovery'] else OnboardPolicy
    p=cls(model,tuple(recipe['orders']),recipe['gait'],HERE/'.sonic-models',recipe['profile'])
    if options.get('top_receiver_recess'):
        from sim_kitting.fullstack.onboard_top_empty import enable_top_inspection
        from sim_kitting.fullstack.onboard_hatch_source import enable_source_pinch
        from sim_kitting.fullstack.onboard_hatch_withdrawal import enable_hatch_withdrawal
        enable_top_inspection(p)
        enable_hatch_withdrawal(p,enable_source_pinch(p))
    return p


def test(trial):
    cv2.setNumThreads(1)
    register_nissan_parts()
    replay = json.loads((trial / 'sensor-replay.json').read_text())
    assert replay['passed'] and replay['max_command_delta'] == 0
    recipe = json.loads((trial / 'work-order.json').read_text())
    assert recipe['profile'] == 'head-wrist-rgbd'
    m = mujoco.MjModel.from_xml_path(str(trial/'robot-calibration.xml'))
    assert np.count_nonzero(m.body_parentid[1:] == 0) == 1 and m.nq == m.nu+7
    model = sensor_policy(m, recipe)
    original = sensor_policy(m, recipe)
    images = trial/'sensors'
    exposure = {(r['camera'],r['t']):r for r in json.loads((images/'exposures.json').read_text())}
    with np.load(trial/'robot-bus.npz',allow_pickle=False) as packed:
        bus = dict(packed)
    counts, changes = Counter(), Counter()
    first = None
    largest = 0.0
    # Only the measured signals on the original motor bus enter the replay. Withhold the
    # wrist input from the beginning while preserving the head stream and physical state history.
    for i,t in enumerate(bus['time']):
        frames, original_frames = {}, {}
        for name in ('head','wrist'):
            stamp = bus[name][i]
            if stamp >= 0:
                f = camera_frame(images, exposure[name,stamp])
                assert f.depth is not None and f.rgb.shape[:2] == f.depth.shape
                counts[name] += 1
                original_frames[name] = f
                if name == 'head': frames[name] = f
        packet = MotorSample(t,*(bus[k][i] for k in ('position','velocity','gyro','acceleration')))
        paired_command=original.update(packet,original_frames)
        assert np.max(np.abs(paired_command-bus['command'][i]))<=1e-7
        assert original.phase==bus['phase'][i]
        ctrl = model.update(packet,frames)
        delta = float(np.max(np.abs(ctrl-bus['command'][i])))
        largest = max(largest,delta)
        if delta > 1e-7:
            changes['different_motor_ticks'] += 1
            if first is None:
                a = int(np.argmax(np.abs(ctrl-bus['command'][i])))
                first = dict(time_s=float(t), original_phase=str(bus['phase'][i]), missing_wrist_phase=model.phase,
                             motor=m.actuator(a).name, command_delta_rad=delta, tick=i)
        if model.phase!=bus['phase'][i]:changes['different_phase_ticks']+=1
    assert set(counts)=={'head','wrist'} and sum(counts.values())==replay['checked_exposures']
    return dict(run=trial.name, exact_all_sensor_replay=replay['max_command_delta'], independently_decoded=dict(counts),
                replayed_motor_ticks=len(bus['time']), first_difference=first, largest_command_delta_rad=largest,
                counts=dict(changes), interpretation='Recorded-state replay only. After first different action the logged physical path need not match the newly commanded trajectory.')

if __name__ == '__main__':
    p=argparse.ArgumentParser();p.add_argument('trial',type=Path);p.add_argument('output',type=Path);a=p.parse_args()
    a.output.write_text(json.dumps(test(a.trial),indent=2)+'\n')
