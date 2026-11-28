"""Cross-feed original source robot buses into original and new policies without either industrial workcell."""
import sys,json,hashlib,collections
from pathlib import Path
import numpy as np,mujoco
from sim_kitting.fullstack.onboard_replay import camera_frame,HERE
from sim_kitting.fullstack.onboard_state import MotorSample
from sim_kitting.fullstack.onboard_control import OnboardPolicy
from sim_kitting.fullstack.onboard_recovery import InspectionPolicy
from sim_kitting.fullstack.onboard_top_empty import enable_top_inspection
from sim_kitting.fullstack.nissan_parts import register_nissan_parts
from sim_kitting.fullstack.onboard_vision import CameraFrame
register_nissan_parts()
out=[]
for folder in map(Path,sys.argv[1:]):
 recipe=json.load(open(folder/'work-order.json'));m=mujoco.MjModel.from_xml_path(str(folder/'robot-calibration.xml')); assert m.nq==m.nu+7
 bus=np.load(folder/'robot-bus.npz');fs=folder/'sensors';exps={(r['camera'],r['t']):r for r in json.load(open(fs/'exposures.json'))}
 p=InspectionPolicy(m,tuple(recipe['orders']),recipe['gait'],HERE/'.sonic-models','head-rgbd')
 ctrl=enable_top_inspection(p);worst=0;fixes=0;checked=0;states=collections.Counter()
 for i,t in enumerate(bus['time']):
  if str(bus['phase'][i]) in ('carry','orient_payload','preinsert','return_to_aisle','verify_placement'):break
  frames={}
  for k in ('head','wrist'):
   if bus[k][i]>=0:
    f=camera_frame(fs,exps[k,bus[k][i]])
    if k=='head':
     # Insert a deliberately different but ordinary numeric depth frame.
     # All upstream actions should be invariant to it by the AG sensor contract.
     f=CameraFrame(f.rgb,np.full(f.rgb.shape[:2],.65+.20*(i%4),np.float32),f.fovy,f.name,f.timestamp)
    frames[k]=f;fixes+=1
  sample=MotorSample(t,*(bus[k][i] for k in ('position','velocity','gyro','acceleration')))
  command=p.update(sample,frames);err=float(np.max(abs(command-bus['command'][i])));worst=max(worst,err)
  if err>1e-7 or p.phase!=bus['phase'][i] or p.status!=bus['status'][i]:raise RuntimeError(('mismatch',folder.name,i,t,err,p.phase,bus['phase'][i]))
  states[p.phase]+=1;checked+=1
 out.append(dict(input=folder.name,terminal_compared_to_original=p.phase,empty_factory_calibration=True,forced_replacement_of_depth=True,checked_commands=checked,image_exposures=fixes,last_t=float(bus['time'][checked-1]),maximum_command_delta=worst,ticks_by_phase=dict(states),motor_evidence_sha256=hashlib.sha256((folder/'robot-bus.npz').read_bytes()).hexdigest()))
Path('/tmp/r2r-top-source-differential.json').write_text(json.dumps(out,indent=2)+'\n');print(out)
