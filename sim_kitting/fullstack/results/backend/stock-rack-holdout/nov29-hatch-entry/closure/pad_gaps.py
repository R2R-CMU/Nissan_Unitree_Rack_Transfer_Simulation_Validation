"""Compare the physical thumb clearance with the camera's fingertip alignment window."""
import json
from pathlib import Path
import sys

import mujoco
import numpy as np

folder, observed, output = map(Path, sys.argv[1:])
model = mujoco.MjModel.from_xml_path(str(folder/'scene.xml'))
data = mujoco.MjData(model)
sample_rows = json.loads(observed.read_text())['samples']
face = model.geom('part_09_grasp_face').id
pad = model.geom('pad_thumb').id
with np.load(folder/'trajectory.npz') as trajectory:
    order, phases, times, q = [trajectory[k] for k in ('order_index','phase','time','qpos')]
reach = np.flatnonzero((order==1) & (phases=='reach'))
distance = []
for i in reach:
    data.qpos[:]=q[i]
    mujoco.mj_forward(model,data)
    distance.append(1000*mujoco.mj_geomDistance(model,data,pad,face,.5,None))

fresh = [r for r in sample_rows if r.get('fresh')]
alignment = {}
for axis, key, limit in [(0,'along_pickup_depth',46),(2,'along_pickup_height',55)]:
    for name in ('thumb','opposing'):
        errors=[abs(r[name+'_mm'][axis]) for r in fresh]
        alignment[name+'_'+key] = dict(above_bound_ticks=sum(v>limit for v in errors),
                                        absolute_median_mm=round(float(np.median(errors)),1) if errors else None,
                                        allowed_window_mm=limit)
result=dict(reach_ticks=len(reach), head_saw_target_within_one_second=len(fresh),
            true_distance_thumb_pad_to_pickup_boss_mm=dict(min=round(min(distance),1),median=round(float(np.median(distance)),1)),
            apparent_alignment=alignment)
output.write_text(json.dumps(result,indent=2)+'\n')
print(result)
