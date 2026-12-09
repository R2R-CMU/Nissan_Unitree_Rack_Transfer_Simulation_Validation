"""Log EVERY camera part-pose call (_view) of the pipeline during exact sensor replay of a recorded order: caller
(source observation, in-hand inspection, placement check, recovery re-aim/reacquire), phase, found or not, which
camera/method gave the fix (diff of self.fixes), the estimate and the policy's own pelvis estimate, plus the stop
reason of the order. Read-only on the run. Usage (PYTHONPATH=<cohort tree>): view_log.py <run_dir> <out.json>"""
import sys, json, time, numpy as np
from pathlib import Path
from sim_kitting.fullstack import onboard_control, onboard_replay
LOG=[]
orig=onboard_control.OnboardPolicy._view
def logged(self, around, prior):
    caller=sys._getframe(1).f_code.co_name
    before=dict(self.fixes)
    r=orig(self, around, prior)
    got=[k for k in self.fixes if self.fixes[k]!=before.get(k,0)]
    d=self.data
    LOG.append(dict(t=float(getattr(self,'clock',np.nan)),caller=caller,phase=str(self.phase),part_type=self.part_type,
                    slot=int(self.source_slot),order_index=int(getattr(self,'order_index',-1)),found=r is not None,fix=got,
                    rack_referenced=bool(getattr(self,'rack_referenced',False)),exposure=self.part_exposure is not None,
                    around=np.asarray(around).tolist(),
                    pos=None if r is None else np.asarray(r[0]).tolist(),R=None if r is None else np.asarray(r[1]).tolist(),
                    pelvis_pos=d.qpos[:3].tolist(),pelvis_quat=d.qpos[3:7].tolist()))
    return r
onboard_control.OnboardPolicy._view=logged
run=Path(sys.argv[1]); t0=time.time()
res=onboard_replay.replay(run)
json.dump(dict(run=run.name,replay=dict(passed=res['passed'],ticks=res['ticks'],max_command_delta=res['max_command_delta'],terminal_phase=res.get('terminal_phase')),
               wall_s=round(time.time()-t0,1),views=LOG),open(sys.argv[2],'w'))
print(run.name,'replay passed',res['passed'],'views',len(LOG),'wall',round(time.time()-t0,1))
