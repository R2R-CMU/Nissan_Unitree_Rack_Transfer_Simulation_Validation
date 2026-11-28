"""Read the effective locomotion request during a command-identical production replay."""
from pathlib import Path
import sys,json
import numpy as np
from sim_kitting.fullstack.onboard_recovery import InspectionPolicy
from sim_kitting.fullstack.onboard_replay import replay
from sim_kitting.fullstack.compact_cell import YAW
orig=InspectionPolicy.update
rows=[]
def collect(self,sample,frames):
 action=orig(self,sample,frames)
 if self.phase not in ('preinsert','insert','hold_for_localization'):return action
 yaw=self.nav.pose[2];turn=yaw-YAW['target']
 def along(command):
  return (np.array([[np.cos(turn),-np.sin(turn)],[np.sin(turn),np.cos(turn)]])@np.asarray(command[:2])).round(5).tolist()
 rows.append(dict(t=round(float(sample.time),3),phase=self.phase,
  drive=self.cmd.round(4).tolist(),drive_in_rack=along(self.cmd),
  integral=self.velocity_integral.round(5).tolist(),integral_in_rack=along(self.velocity_integral),
  pose_local=self.pose_estimate.round(5).tolist(),filtered_v=self.filtered_v.round(4).tolist(),
  fresh_age=round(float(sample.time-self.nav.last_fix),3),base_global=self.nav.pose.round(5).tolist(),
  feet_contact=None,goal_at=self.nav.at_goal,weight=getattr(self,'sonic_weight',None)))
 return action
InspectionPolicy.update=collect
f=Path(sys.argv[1]);receipt=replay(f);assert receipt['passed'] and receipt['max_command_delta']==0
Path('/tmp/r2r-d02-drive-'+f.name+'.json').write_text(json.dumps(dict(receipt=receipt,samples=rows),separators=(',',':')))
print(f.name, len(rows))
