"""Independently replay a checkpoint branch on a robot-only controller from pixels and motor packets."""
import hashlib
import json
import sys
from pathlib import Path

import mujoco
import numpy as np

from sim_kitting.fullstack.onboard_replay import InspectionPolicy,camera_frame
from sim_kitting.fullstack.onboard_hatch_source import enable_source_pinch
from sim_kitting.fullstack.onboard_hatch_withdrawal import enable_hatch_withdrawal
from sim_kitting.fullstack.onboard_top_empty import enable_top_inspection
from sim_kitting.fullstack.nissan_parts import register_nissan_parts
from sim_kitting.fullstack.onboard_state import MotorSample
from sim_kitting.fullstack.onboard_trials import HERE
sys.path.insert(0,str(Path(__file__).resolve().parents[2]))
from support_watch import attach as attach_guard
from inspect_pose import attach as attach_inspection

study=Path(__file__).resolve().parent
mode=sys.argv[1];root=study.parent/mode;source=Path(sys.argv[2])
result=json.loads((root/'result.json').read_text()); recipe=json.loads((source/'work-order.json').read_text())
register_nissan_parts()
m=mujoco.MjModel.from_xml_path(str(source/'robot-calibration.xml'))
assert m.nq==m.nu+7 and all(not m.body(i).name.startswith('part_') for i in range(m.nbody))
p=InspectionPolicy(m,tuple(recipe['orders']),recipe['gait'],HERE/'.sonic-models',recipe['profile'])
assert p.cameras==('head',)
enable_top_inspection(p);enable_hatch_withdrawal(p,enable_source_pinch(p))
largest=0.; ticks=0; new_exposures=0
previous=study.parents[1]/'support_check'
for stage,folder,tape,n in (('original',source,source/'robot-bus.npz',result['recorded_sensor_prefix_ticks']),
                            ('guard',previous,previous/'fresh-bus.npz',result['guard_prefix_ticks']),
                            ('test',root,root/'fresh-bus.npz',None)):
    if stage=='guard':attach_guard(p)
    if stage=='test':audit=attach_inspection(p,mode=='look_and_withdraw',observe_only=True)
    images=folder/'sensors'
    exposures={e['t']:e for e in json.loads((images/'exposures.json').read_text())}
    with np.load(tape) as stored:
        b={key:stored[key] for key in stored}
        for i,t in enumerate(b['time'][:n]):
            stamp=b['head'][i]
            frames={'head':camera_frame(images,exposures[stamp])} if stamp>=0 else {}
            if stage=='test':new_exposures+=len(frames)
            command=p.update(MotorSample(t,*(b[k][i] for k in ('position','velocity','gyro','acceleration'))),frames)
            for value,k in ((command,'command'),(p.kp,'kp'),(p.kd,'kd')):
                largest=max(largest,float(np.max(np.abs(value-b[k][i]))))
            assert largest==0 and (p.status,p.phase)==(b['status'][i],b['phase'][i])
            ticks+=1
(study/f'{mode}-corrected-observations.json').write_text(json.dumps(audit,indent=2)+'\n')
assert new_exposures==result['fresh_head_frames']
receipt=dict(branch=mode,passed=True,prefix_ticks=result['recorded_sensor_prefix_ticks'],guard_ticks=result['guard_prefix_ticks'],fresh_ticks=ticks-result['recorded_sensor_prefix_ticks']-result['guard_prefix_ticks'],
             max_motor_difference=largest,fresh_exposures=new_exposures,exact_status=True,terminal=p.phase,
             new_bus_sha256=hashlib.sha256((root/'fresh-bus.npz').read_bytes()).hexdigest())
(study/f'{mode}-shadow-replay.json').write_text(json.dumps(receipt,indent=2)+'\n')
print(receipt)
