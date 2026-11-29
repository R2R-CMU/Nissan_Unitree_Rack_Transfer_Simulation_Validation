"""Use the G1 actuator tape to compare requested and achieved independent thumb motion."""
import json
import sys
from pathlib import Path

import mujoco
import numpy as np

folder, output=map(Path,sys.argv[1:])
m=mujoco.MjModel.from_xml_path(str(folder/'robot-calibration.xml'))
thumb=[m.actuator(f'right_hand_thumb_{i}_joint').id for i in range(3)]
with np.load(folder/'robot-bus.npz') as b,np.load(folder/'trajectory.npz') as tr:
    assert np.allclose(tr['time'],b['time'],atol=1e-5,rtol=0)
    results={}
    for phase in ('reach','close','lift','extract'):
        ids=np.flatnonzero((tr['order_index']==1)&(tr['phase']==phase))
        if not len(ids):
            continue
        actual,command=(np.degrees(b[k][ids][:,thumb]) for k in ('position','command'))
        results[phase]=dict(
            motor_ticks=len(ids),
            target_min_deg=np.round(command.min(axis=0),1).tolist(),
            target_max_deg=np.round(command.max(axis=0),1).tolist(),
            measured_min_deg=np.round(actual.min(axis=0),1).tolist(),
            measured_max_deg=np.round(actual.max(axis=0),1).tolist(),
            median_abs_tracking_error_deg=np.round(np.median(np.abs(command-actual),axis=0),1).tolist(),
            p95_abs_tracking_error_deg=np.round(np.percentile(np.abs(command-actual),95,axis=0),1).tolist())
output.write_text(json.dumps(dict(run=folder.name,order='thumb_0, thumb_1, thumb_2',phases=results),indent=2)+'\n')
