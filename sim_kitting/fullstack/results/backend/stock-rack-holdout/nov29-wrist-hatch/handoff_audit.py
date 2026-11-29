"""One post-hoc diagnostic on the same full-source start, retaining the source and placement scores."""
import json,time
from pathlib import Path
from unittest.mock import patch
import mujoco
import numpy as np

study=Path(__file__).resolve().parent;p=json.loads((study/'handoff-protocol.json').read_text());source=study/'audit.py';ctx={'__file__':str(source)};exec(compile(source.read_text().rsplit('\nfor seed in p[',1)[0],str(source),'exec'),ctx)
root=ctx['runs'];seed=p['seeds'][0];profile=p['profile'];folder=root/f"{p['candidate']}-{seed}-{profile}-s03";control=root/f"{p['control']}-{seed}-{profile}-s03";read=ctx['read'];register=ctx['register_nissan_parts']; cf=ctx['camera_frame']; Sensor=ctx['MotorSample'];factory=ctx['old'].sensor_policy
while not (folder/'sensor-replay.json').is_file():time.sleep(3)
assert ctx['layout'].physics_signature(folder/'scene.xml')==ctx['layout'].physics_signature(control/'scene.xml')
score=read(folder/'onboard-score.json');s0=read(control/'onboard-score.json');assert score['initial_pose']==s0['initial_pose'];assert read(folder/'sensor-replay.json')['max_command_delta']==0

def transfer(folder):
    m=mujoco.MjModel.from_xml_path(str(folder/'robot-calibration.xml')); bus=np.load(folder/'robot-bus.npz');inds=[i for i in range(m.nu) if m.actuator(i).name.startswith(('right_elbow','right_wrist','right_shoulder'))];ctl=bus['command'][:,inds]
    steps=np.flatnonzero((bus['phase']=='carry') & (np.roll(bus['phase'],1)!='carry'))
    if not len(steps):return None
    first=int(steps[0]);stamps=bus['time']; ids=np.arange(first,min(first+8,len(stamps)))
    diff=np.abs(ctl[ids]-ctl[ids-1]);i,j=np.unravel_index(np.argmax(diff),diff.shape);return dict(time_s=float(stamps[ids[i]]),motor=m.actuator(inds[j]).name,largest_command_change_rad=float(diff[i,j]),window_s=[float(stamps[ids[0]]),float(stamps[ids[-1]])])

register();m=mujoco.MjModel.from_xml_path(str(folder/'robot-calibration.xml'));recipe=read(folder/'work-order.json');active=factory(m,recipe)
with patch('sim_kitting.fullstack.onboard_hatch_handoff.HatchCarryTransition.run',lambda self:self.original()):unlimited=factory(m,recipe)
with np.load(folder/'robot-bus.npz') as src:b=dict(src)
rows={(r['camera'],r['t']):r for r in read(folder/'sensors/exposures.json')};first=None;different=0
for i,t in enumerate(b['time']):
 frames={k:cf(folder/'sensors',rows[k,b[k][i]]) for k in ('head','wrist') if b[k][i]>=0};sample=Sensor(t,*(b[k][i] for k in ('position','velocity','gyro','acceleration')));a=active.update(sample,frames);u=unlimited.update(sample,frames);assert np.max(abs(a-b['command'][i]))<1e-7
 dif=float(np.max(abs(a-u)))
 if dif>1e-7:
  different+=1
  if first is None:first=dict(t=float(t),phase=active.phase,motor=m.actuator(int(np.argmax(abs(a-u)))).name,delta=dif)
result=dict(run=folder.name,paired_control=control.name,stop=score['stop'],scores=score['by_order'],simulation_seconds=score['sim_seconds'],training=score['training_episodes'],hardware=score['hardware'],optics=score['provenance']['vision'],replay=read(folder/'sensor-replay.json'),speed_comparison=dict(control=transfer(control),candidate=transfer(folder)),first_changed_command=first,changed_ticks=different,contacts=ctx['contacts'](folder))
(study/'handoff-diagnostic.json').write_text(json.dumps(result,indent=2)+'\n');print(result['stop'],result['speed_comparison'],first,flush=True)
