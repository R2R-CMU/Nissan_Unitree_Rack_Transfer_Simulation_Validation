"""The first confirmed three-mark pose in the unaltered stock receiver approach."""
import json,sys
from pathlib import Path
from sim_kitting.fullstack.onboard_replay import replay
from sim_kitting.fullstack.onboard_recovery import InspectionPolicy
class Reacquired(Exception):
    pass
original=InspectionPolicy._painted_door_pose
def measured(policy):
    found=original(policy)
    if found is not None:raise Reacquired(policy.events[-1])
    return None
InspectionPolicy._painted_door_pose=measured
out={}
for f in (Path(p) for p in sys.argv[2:]):
    try: result=replay(f)
    except Reacquired as hit:result={'original_all_prior_commands_matched':True,'first_fix':hit.args[0]}
    out[f.name]=result
(Path(__file__).resolve().parent/sys.argv[1]).write_text(json.dumps(out,indent=2)+'\n')
