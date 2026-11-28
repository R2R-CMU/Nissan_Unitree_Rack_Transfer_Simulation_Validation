"""Test the candidate's actual RGB-D handoff with previously archived robot messages."""
from pathlib import Path
import json
import numpy as np,mujoco
from sim_kitting.fullstack.onboard_replay import sensor_policy,camera_frame
from sim_kitting.fullstack.onboard_state import MotorSample
from sim_kitting.fullstack.onboard_trials import HERE
folder=HERE/'results/onboard/stock-pilot-am-2946971498-head-rgbd-s02'
recipe=json.loads((folder/'work-order.json').read_text())
m=mujoco.MjModel.from_xml_path(str(folder/'robot-calibration.xml'))
p=sensor_policy(m,recipe);g=p._goto.__self__
bus=np.load(folder/'robot-bus.npz');im=folder/'sensors'
rows={(r['camera'],r['t']):r for r in json.loads((im/'exposures.json').read_text())}
baseline=0;times=[]
for i,t in enumerate(bus['time']):
    if t>35.8:break
    f={k:camera_frame(im,rows[k,bus[k][i]]) for k in ('head','wrist') if bus[k][i]>=0}
    out=p.update(MotorSample(t,*(bus[k][i] for k in ('position','velocity','gyro','acceleration'))),f)
    if t<34.03: assert np.max(abs(out-bus['command'][i]))<1e-7;baseline+=1
    if g.seen==p.clock:times.append(float(t))
assert times and len(g.notes)>=3 and all(np.isfinite(r['clearance_mm']) for r in g.notes)
r=dict(last_requested_part_read_s=max(times),part_readings=len(times),motor_identical_upstream_ticks=baseline,preinsert_observations=g.notes)
out=Path(__file__).with_name('preflight.json');out.write_text(json.dumps(r,indent=2));print('Preflight OK:',len(g.notes),'direct rack measurements and',len(times),'part observations.',flush=True)
