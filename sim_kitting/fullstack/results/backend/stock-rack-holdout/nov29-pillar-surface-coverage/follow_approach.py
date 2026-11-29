from pathlib import Path
import sys,time
p=Path(__file__).resolve().parent
sys.path.insert(0,str(p))
from run_orders import spec,tree,target,worker
for i,c in enumerate(spec['cases']):
    for a in (('control','candidate') if i%2==0 else ('candidate','control')):
        run=target(a,c)
        while not (run/'onboard-score.json').is_file():time.sleep(3)
        out=p/(run.name+'-arrival.json')
        if not out.exists():worker.run(tree(a),p/'approach.py',run,out)
