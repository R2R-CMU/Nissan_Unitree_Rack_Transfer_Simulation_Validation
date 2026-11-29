import json,sys,hashlib
from pathlib import Path
from sim_kitting.fullstack.onboard_replay import replay
from sim_kitting.fullstack.onboard_recovery import InspectionPolicy
from sim_kitting.fullstack.onboard_part import HUES
import numpy as np
original=InspectionPolicy._painted_door_pose
def trace(frame,event,arg):
    if frame.f_code is original.__code__ and event=='return':
        v=frame.f_locals;f=v['self'].camera_frames['head']
        print(v['self'].clock,frame.f_lineno, f.rgb.shape,hashlib.sha256(f.rgb).hexdigest()[:9],v.get('hand'),v.get('nominal'),[len(a) for a in v.get('measured',[])],len(v.get('solutions',[])),v.get('center'),v.get('residual'),flush=True)
    return trace
def do(p):
    if p.clock>25.70:sys.settrace(trace)
    try:return original(p)
    finally:sys.settrace(None)
InspectionPolicy._painted_door_pose=do
replay(Path(sys.argv[1]))
