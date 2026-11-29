"""Replay the new rate limit on the measured trace that actually reached carrying."""
import json,sys
from pathlib import Path
from unittest.mock import patch
import mujoco,numpy as np

study=Path(__file__).resolve().parent;f=study/'audit.py';ctx={'__file__':str(f)};exec(compile(f.read_text().rsplit('\nfor seed in p[',1)[0],str(f),'exec'),ctx)
spec=json.loads((study/'handoff-protocol.json').read_text());folder=ctx['runs']/f"{spec['control']}-{spec['seeds'][0]}-{spec['profile']}-s03";read=ctx['read'];m=mujoco.MjModel.from_xml_path(str(folder/'robot-calibration.xml'));ctx['register_nissan_parts']();factory=ctx['old'].sensor_policy;sample_fn=ctx['MotorSample'];cf=ctx['camera_frame'];recipe=read(folder/'work-order.json')
limited=factory(m,recipe)
with patch('sim_kitting.fullstack.onboard_hatch_handoff.HatchCarryTransition.run',lambda self:self.original()):baseline=factory(m,recipe)
images={(r['camera'],r['t']):r for r in read(folder/'sensors/exposures.json')}; rows=[];first=None;previous=None;delay=0.;keys=[i for i in range(m.nu) if m.actuator(i).name.startswith(('right_wrist','right_shoulder','right_elbow'))]
with np.load(folder/'robot-bus.npz',allow_pickle=False) as packed:b=dict(packed)
for i,t in enumerate(b['time']):
 frames={k:cf(folder/'sensors',images[k,b[k][i]]) for k in ('head','wrist') if b[k][i]>=0};sample=sample_fn(t,*(b[k][i] for k in ('position','velocity','gyro','acceleration')));ref=baseline.update(sample,frames);ctl=limited.update(sample,frames);assert np.max(abs(ref-b['command'][i]))<1e-7
 delta=float(np.max(abs(ctl-ref)))
 if delta>1e-7 and first is None:first=dict(time_s=float(t),logged_phase=str(b['phase'][i]),limited_phase=limited.phase,delta_rad=delta)
 if previous is not None and 15.62<t<15.91:
  arm=m.actuator('right_wrist_roll_joint').id;rows.append(dict(t=float(t),logged_phase=str(b['phase'][i]),limited_phase=limited.phase,original_wrist_roll_step_rad=float(ref[arm]-b['command'][i-1,arm]),limited_wrist_roll_step_rad=float(ctl[arm]-previous[arm]),max_limited_arm_step=float(np.max(abs(ctl[keys]-previous[keys])))))
 previous=ctl.copy()
(study/'retained-trace-carry-limiter.json').write_text(json.dumps(dict(scope='Counterfactual on fixed positive-grasp trajectory. Logged source motor commands reproduced exactly with the previous revision; this measurement establishes command limiting only.',run=folder.name,first=first,rows=rows),indent=2)+'\n');print(first, max(rows,key=lambda x:abs(x['original_wrist_roll_step_rad'])))
