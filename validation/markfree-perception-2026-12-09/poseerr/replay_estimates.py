"""Measure the pipeline's OWN part-pose estimates (current marker-based perception) by exact sensor replay of a
recorded order (onboard_replay.replay; every command is checked to 1e-7, so the logged estimates are the ones the run
used). Logs each _observe_source result: the part pose in the policy's world estimate and the policy's own pelvis
estimate, so the error can be taken robot-relative. Read-only on the run. Usage (PYTHONPATH=<cohort tree>):
replay_estimates.py <run_dir> <out.json>"""
import sys, json, time, numpy as np
from pathlib import Path
from sim_kitting.fullstack import onboard_control, onboard_replay
LOG=[]
orig=onboard_control.OnboardPolicy._observe_source
def logged(self):
    r=orig(self)
    d=self.data
    LOG.append(dict(t=float(getattr(self,'clock',np.nan)),phase=str(self.phase),part_type=self.part_type,slot=int(self.source_slot),
                    order_index=int(getattr(self,'order_index',-1)),found=r is not None,
                    pos=None if r is None else self.initial_object.tolist(),R=None if r is None else self.measured_pick_rotation.tolist(),
                    pelvis_pos=d.qpos[:3].tolist(),pelvis_quat=d.qpos[3:7].tolist()))
    return r
onboard_control.OnboardPolicy._observe_source=logged
run=Path(sys.argv[1]); t0=time.time()
res=onboard_replay.replay(run)
json.dump(dict(run=run.name,replay=dict(passed=res['passed'],ticks=res['ticks'],max_command_delta=res['max_command_delta']),wall_s=round(time.time()-t0,1),estimates=LOG),open(sys.argv[2],'w'),indent=1)
print(run.name,'replay passed',res['passed'],'estimates',len(LOG),'wall',round(time.time()-t0,1))
