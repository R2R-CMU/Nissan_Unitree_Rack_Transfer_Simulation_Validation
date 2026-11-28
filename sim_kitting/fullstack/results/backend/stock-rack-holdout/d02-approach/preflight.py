"""Test the candidate's actual RGB-D handoff with previously archived robot messages."""
from pathlib import Path
import json
import numpy as np,mujoco
from sim_kitting.fullstack.onboard_replay import camera_frame
from sim_kitting.fullstack.onboard_state import MotorSample
from sim_kitting.fullstack.onboard_trials import HERE
folder=HERE/'results/onboard/stock-pilot-am-2946971498-head-rgbd-s02'
recipe=json.loads((folder/'work-order.json').read_text())
m=mujoco.MjModel.from_xml_path(str(folder/'robot-calibration.xml'))
from sim_kitting.fullstack.onboard_recovery import InspectionPolicy
from sim_kitting.fullstack.onboard_top_empty import enable_top_inspection
from sim_kitting.fullstack.onboard_hatch_source import enable_source_pinch
from sim_kitting.fullstack.onboard_hatch_withdrawal import enable_hatch_withdrawal
from sim_kitting.fullstack.onboard_bpillar_entry import enable_pillar_entry
from sim_kitting.fullstack.nissan_parts import register_nissan_parts
register_nissan_parts()
p=InspectionPolicy(m,tuple(recipe['orders']),recipe['gait'],HERE/'.sonic-models',recipe['profile'])
enable_top_inspection(p);enable_hatch_withdrawal(p,enable_source_pinch(p));g=enable_pillar_entry(p)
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
