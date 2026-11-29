"""Compare two equal-mount rollouts only up to their shared measured time."""
import json
from pathlib import Path
import numpy as np

study=Path(__file__).parent
spec=json.loads((study/'protocol.json').read_text());mount=json.loads((study/'mount-control.json').read_text())
runs=Path.home()/'.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard'
result={}
for source,seed in spec['orders']:
    off=runs/f"{mount['cohort']}-{seed}-head-rgbd-s{source:02d}"; on=runs/f"{spec['cohort']}-{seed}-head-wrist-rgbd-s{source:02d}"
    with np.load(off/'robot-bus.npz',allow_pickle=False) as a,np.load(on/'robot-bus.npz',allow_pickle=False) as b:
        n=min(len(a['time']),len(b['time'])); time=b['time'][:n]
        assert np.array_equal(a['time'][:n],time)
        first={}
        for col in ('position','gyro','command'):
            diff=np.max(np.abs(a[col][:n]-b[col][:n]),axis=1); idx=np.flatnonzero(diff>1e-7)
            first[col]=None if len(idx)==0 else dict(t=float(time[idx[0]]),delta=float(diff[idx[0]]))
        first['wrist_enabled_exposure']=float(b['wrist'][b['wrist']>=0][0]);first['joint_position_initial_difference_rad']=float(np.max(np.abs(a['position'][0]-b['position'][0])))
        result[f'S{source:02d}']=dict(identical_motor_timestamp_prefix=n,first_differences=first)
(study/'paired-clocks.json').write_text(json.dumps(result,indent=2)+'\n')
