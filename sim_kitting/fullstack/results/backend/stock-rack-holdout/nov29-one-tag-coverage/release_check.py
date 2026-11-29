"""Trace the camera's release decision from the archived sensor stream without changing commands."""
from collections import Counter
from pathlib import Path
from unittest.mock import patch
import json
import sys
import numpy as np
from sim_kitting.fullstack.onboard_control import OnboardPolicy
from sim_kitting.fullstack.onboard_replay import replay
from sim_kitting.fullstack.compact_cell import YAW,world
from sim_kitting.fullstack.physics import rz
run,out=map(Path,sys.argv[1:])
old_release=OnboardPolicy._release_observation;old_view=OnboardPolicy._view
tracking=[False];proof=[None];rows=[]
def view(p,around,prior):
    pose=old_view(p,around,prior)
    if tracking[0] and pose is not None:
        center,R=pose;expected=world('target',p.dest);goal=rz(YAW['target'])@p.place_rotation
        proof[0]=dict(position_mm=round(float(1000*np.linalg.norm(center-expected)),2),
            angle_deg=round(float(np.degrees(np.arccos(np.clip((np.trace(goal.T@R)-1)/2,-1,1)))),2),
            hand_distance_mm=round(float(1000*np.linalg.norm(center-p.data.site_xpos[p.tool_id])),2))
    return pose
def release(p):
    before=p.release_last_exposure;tracking[0]=True;proof[0]=None
    try: result=old_release(p)
    finally:tracking[0]=False
    if p.release_last_exposure>before:
        rows.append(dict(t=round(p.clock,3),phase=p.phase,decision=None if result is None else bool(result),optical_pose=proof[0]))
    return result
with patch.object(OnboardPolicy,'_view',view),patch.object(OnboardPolicy,'_release_observation',release):
    check=replay(run)
assert check['passed'] and check['max_command_delta']==0
out.write_text(json.dumps(dict(run=run.name,distinct_release_exposures=len(rows),positive=sum(r['decision'] is True for r in rows),none=sum(r['decision'] is None for r in rows),
              pose_seen=sum(r['optical_pose'] is not None for r in rows),rows=rows,sensor_replay=check),indent=2)+'\n')
