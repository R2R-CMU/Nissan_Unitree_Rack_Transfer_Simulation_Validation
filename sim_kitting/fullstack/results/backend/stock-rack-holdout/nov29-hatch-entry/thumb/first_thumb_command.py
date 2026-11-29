"""Find the first altered decision on each original recorded shipment, with identical sensors."""
import json
import sys
from pathlib import Path

import mujoco
import numpy as np

from sim_kitting.fullstack import onboard_replay as replay
from sim_kitting.fullstack.onboard_top_empty import enable_top_inspection
from sim_kitting.fullstack.onboard_hatch_source import enable_source_pinch
from sim_kitting.fullstack.onboard_hatch_withdrawal import enable_hatch_withdrawal

folder, output = map(Path, sys.argv[1:])
read = lambda path: json.loads(path.read_text())
recipe = read(folder / 'work-order.json')
assert recipe['options']['inspection_recovery'] and recipe['options']['top_receiver_recess']
assert not recipe['options'].get('posture_seating')
replay.register_nissan_parts()
model = mujoco.MjModel.from_xml_path(str(folder / 'robot-calibration.xml'))
assert model.nq == model.nu + 7
policy = replay.InspectionPolicy(model, tuple(recipe['orders']), recipe['gait'],
                                 replay.HERE / '.sonic-models', recipe['profile'])
enable_top_inspection(policy)
enable_hatch_withdrawal(policy, enable_source_pinch(policy))
image_dir = folder / 'sensors'
exposures = {(row['camera'], row['t']): row for row in read(image_dir / 'exposures.json')}
with np.load(folder / 'robot-bus.npz') as archive:
    bus = {key:archive[key] for key in archive}
different = None
for i, t in enumerate(bus['time']):
    observation = {name: replay.camera_frame(image_dir, exposures[name, bus[name][i]])
                   for name in ('head', 'wrist') if bus[name][i] >= 0}
    sample = replay.MotorSample(t, *(bus[k][i] for k in ('position','velocity','gyro','acceleration')))
    before = policy.phase
    command = policy.update(sample, observation)
    deltas = {key:float(np.max(np.abs(value - bus[key][i])))
              for key, value in [('command',command), ('kp',policy.kp), ('kd',policy.kd)]}
    if max(deltas.values()) or (policy.phase,policy.status) != (bus['phase'][i],bus['status'][i]):
        different = {'tick':i, 'seconds':float(t), 'source':int(policy.source_slot)+1, 'phase_before':before,
                     'baseline_phase':str(bus['phase'][i]), 'candidate_phase':policy.phase, 'max_abs_delta':deltas}
        changed = np.flatnonzero(np.abs(command-bus['command'][i])>1e-10)
        names = [model.actuator(int(j)).name for j in changed]
        assert names and all(name.startswith('right_hand_thumb_') for name in names)
        different['changed_actuators'] = names
        break
result = {'run':folder.name, 'total_in_original':len(bus['time']),
          'identical_prefix_ticks':different['tick'] if different else len(bus['time']),
          'first_difference':different}
output.write_text(json.dumps(result,indent=2)+'\n')
print(json.dumps(result))
