from run import p,spec,tree,target,worker
from concurrent.futures import ThreadPoolExecutor
import time
def one(c):
    folders=[target(k,c) for k in ('control','candidate')]
    while not all((f/'sensor-replay.json').exists() for f in folders):time.sleep(2)
    out=p/f"pair-{c['seed']}.json"
    if not out.exists():worker.run(tree('candidate'),p/'paired_evidence.py',*folders,out)
with ThreadPoolExecutor(2) as pool:list(pool.map(one,spec['cases']))
