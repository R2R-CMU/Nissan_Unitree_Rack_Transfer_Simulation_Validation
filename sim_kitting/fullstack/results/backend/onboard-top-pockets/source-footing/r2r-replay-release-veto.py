"""Assess the new release decision on a fixed, observed history through the first changed action."""
import json,sys
from pathlib import Path
import numpy as np,mujoco
from sim_kitting.fullstack.onboard_control import OnboardPolicy
from sim_kitting.fullstack.onboard_recovery import InspectionPolicy
from sim_kitting.fullstack.onboard_top_empty import enable_top_inspection
from sim_kitting.fullstack.onboard_hatch_source import enable_source_pinch
from sim_kitting.fullstack.onboard_hatch_withdrawal import enable_hatch_withdrawal
from sim_kitting.fullstack.onboard_state import MotorSample
from sim_kitting.fullstack.onboard_trials import HERE
from sim_kitting.fullstack.onboard_replay import camera_frame
from sim_kitting.fullstack.nissan_parts import register_nissan_parts
from importlib.util import spec_from_file_location,module_from_spec
spec=spec_from_file_location('sim_kitting.fullstack.diagnostic_release_gate','/tmp/onboard_hatch_open_gate.py')
gate=module_from_spec(spec);spec.loader.exec_module(gate)
register_nissan_parts();f=Path(sys.argv[1]);rec=json.loads((f/'work-order.json').read_text())
model=mujoco.MjModel.from_xml_path(str(f/'robot-calibration.xml'));assert model.nq==model.nu+7
pol=InspectionPolicy(model,tuple(rec['orders']),rec['gait'],HERE/'.sonic-models',rec['profile'])
enable_top_inspection(pol);enable_hatch_withdrawal(pol,enable_source_pinch(pol));g=gate.enable_hatch_open_gate(pol)
bus=np.load(f/'robot-bus.npz');dr=f/'sensors';ex={(r['camera'],r['t']):r for r in json.loads((dr/'exposures.json').read_text())};maxdelta=0.;first_diff=None
for i,t in enumerate(bus['time']):
 frames={k:camera_frame(dr,ex[k,bus[k][i]]) for k in ('head','wrist') if bus[k][i]>=0}
 q=pol.update(MotorSample(t,*(bus[k][i] for k in ('position','velocity','gyro','acceleration'))),frames)
 decision=[e for e in pol.events[-3:] if e.get('event') in ('grip_held_above_receiver','near_seat_kinematics_release_permitted','grip_held_uncertain_receiver_clearance')]
 diff=float(np.max(abs(q-bus['command'][i])))
 if (diff>1e-7 or pol.phase!=bus['phase'][i]) and first_diff is None:first_diff=float(t)
 if decision:break
 maxdelta=max(maxdelta,diff)
out=dict(history=f.name,phase=pol.phase,matched_motor_until_s=first_diff,decision=decision,command_error_before_decision=maxdelta,samples=g.notes)
Path(sys.argv[2]).write_text(json.dumps(out,indent=2)+'\n');print(f.name,pol.phase,decision,'first_diff',first_diff,'prior_delta',maxdelta)
