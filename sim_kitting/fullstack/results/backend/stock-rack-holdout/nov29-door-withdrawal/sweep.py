"""Measure the turn clearance at the last head-certified source pose; no change to motor decisions."""
from itertools import product
import json
from pathlib import Path
import numpy as np
from sim_kitting.fullstack.compact_cell import MOUTH_X
from sim_kitting.fullstack.onboard_recovery import InspectionPolicy
from sim_kitting.fullstack.onboard_replay import replay
from run import runner,study,cfg
old=InspectionPolicy._door_rear_clearance
obs=[]
signs=np.asarray(list(product((-1,1),repeat=3)),dtype=float)
def measure(p,pose):
    gap=old(p,pose)
    center,rot=pose
    base=p.data.body('pelvis').xpos
    space=MOUTH_X-p._in_map(base)[0]
    radius=0.
    for pos,size,yaw,sphere in p._door_shapes():
        xyz=center+rot@pos
        if sphere:
            radius=max(radius,np.linalg.norm((xyz-base)[:2])+size[0])
        else:
            points=((signs*size)@(rot@yaw).T+xyz)[:,:2]
            radius=max(radius,float(np.max(np.linalg.norm(points-base[:2],axis=1))))
    obs.append(dict(t=round(p.clock,3),straight_gap_mm=round(1000*gap,2),
                    pelvis_to_rack_mm=round(float(1000*space),2),furthest_corner_radius_mm=round(float(1000*radius),2),
                    clearance_full_yaw_at_fixed_base_mm=round(float(1000*(space-radius)),2)))
    return gap
InspectionPolicy._door_rear_clearance=measure
folder=runner.run_folder(cfg['candidate'],cfg['cases'][1])
r=replay(folder)
assert r['passed'] and r['max_command_delta']==0
(study/'swept-clearance-head.json').write_text(json.dumps(dict(run=folder.name,samples=obs,replay=r,
    assumption='Reported yaw envelope assumes the current grasp and a fixed pelvis center. Walking and subsequent changes in arm posture require additional clearance. The proxy outline, head part pose, joint encoders and head-aided odometry are used.'),indent=2)+'\n')
print('Last head-certified pose',obs[-1])
