"""Audit the configured marker map against fixture survey coordinates on identical images."""
import json,sys,runpy
from pathlib import Path
import numpy as np
import inspect_pose
from sim_kitting.fullstack.onboard_vision import surveyed_tag_corners

sample=Path(__file__).resolve().parent
original=inspect_pose.depth_survey; rows=[]
def observe(frame,actual,detector):
    nominal=surveyed_tag_corners()
    result=original(frame,actual,detector)
    fresh=original(frame,nominal,detector)
    _,ids,_=detector.detectMarkers(frame.rgb)
    ids=[] if ids is None else list(map(int,ids.flat))
    common=actual.keys()&nominal.keys()
    rows.append(dict(t=frame.timestamp,actual_len=len(actual),nominal_len=len(nominal),actual_ids=list(actual),
                     detected=ids,configured_pose=result is not None,new_survey_pose=fresh is not None,
                     mean_corner_difference_mm=max([round(1000*float(np.linalg.norm(actual[k]-nominal[k],axis=1).mean()),2) for k in common] or [None])))
    return result
inspect_pose.depth_survey=observe
runpy.run_path(str(sample/'replay.py'),run_name='__main__')
out=sample/sys.argv[1]/'survey-check.json';out.write_text(json.dumps(rows,separators=(',',':'))+'\n')
print(rows[0],next((r for r in rows if r['detected']),None))
