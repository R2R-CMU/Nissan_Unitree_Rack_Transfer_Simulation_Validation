from pathlib import Path
import sys
import time

p=Path(__file__).resolve().parent;sys.path.insert(0,str(p))
from run import plan, run_path,tree,worker
while not (run_path('candidate',plan['cases'][-1]['seed'])/'sensor-replay.json').exists():time.sleep(4)
for arm in ('control','candidate'):
    if not (p/('continuation-'+arm)/'score.json').exists():
        worker.reserved(tree(arm),p/'continuation.py',arm)
