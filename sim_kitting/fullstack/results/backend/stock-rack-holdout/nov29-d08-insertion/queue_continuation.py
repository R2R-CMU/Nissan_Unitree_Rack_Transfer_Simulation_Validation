from pathlib import Path
import sys
import time

p=Path(__file__).resolve().parent;sys.path.insert(0,str(p))
from run import plan, reserved, run_path,tree,worker
slot=sys.argv[1] if len(sys.argv)>1 else '0'
if slot not in {'0','2'}:raise ValueError('Unsupported research slot')
worker.lease=worker.lease.parent/slot
while not (run_path('candidate',plan['cases'][-1]['seed'])/'sensor-replay.json').exists():time.sleep(4)
for arm in ('control','candidate'):
    if not (p/('continuation-'+arm)/'score.json').exists():
        reserved(tree(arm),p/'continuation.py',arm)
        time.sleep(2.5)
