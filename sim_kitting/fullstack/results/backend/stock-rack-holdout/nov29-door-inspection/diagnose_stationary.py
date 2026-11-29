"""Inspect the times and hand-frame consistency of plate measurements on the D07 bus."""
from pathlib import Path
import json,sys
import numpy as np
from sim_kitting.fullstack.onboard_replay import replay
from sim_kitting.fullstack.onboard_recovery import InspectionPolicy
methods=(InspectionPolicy._painted_door_pose,InspectionPolicy._inspect_held)
rows=[]
def observe(p):
    old=getattr(p,'door_triangle_last',None)
    result=methods[0](p)
    new=getattr(p,'door_triangle_last',None)
    if p.clock>24:
        rows.append(dict(t=p.clock,bilateral=p._bilateral(),method='triangle',old=old[0] if old else None,
                         new=new[0] if new else None,hand_frame_mm=float(1000*np.linalg.norm(old[1]-new[1])) if old and new else None,
                         angle_trace=float(np.trace(old[2].T@new[2])) if old and new else None,okay=result is not None))
    return result
def inspect(p):
    result=methods[1](p)
    if p.clock>24:rows.append(dict(t=p.clock,method='inspect',fresh='head' in p.camera_frames,bilateral=p._bilateral(),at_goal=bool(p.nav.at_goal),okay=result is not None))
    return result
InspectionPolicy._painted_door_pose=observe
InspectionPolicy._inspect_held=inspect
replay(Path(sys.argv[1]))
out=Path(__file__).resolve().parent/'stationary-debug.json';out.write_text(json.dumps(rows,indent=2)+'\n')
