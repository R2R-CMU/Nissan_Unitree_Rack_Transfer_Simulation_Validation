from pathlib import Path
import sys
import time
p=Path(__file__).resolve().parent
sys.path.insert(0,str(p))
from run_orders import spec,tree,target,worker
for i,c in enumerate(spec['cases']):
    for a in (('control','candidate') if i%2==0 else ('candidate','control')):
        folder=target(a,c)
        while not (folder/'sensor-replay.json').is_file():time.sleep(3)
        out=p/(folder.name+'-sensors.json')
        if not out.exists():worker.run(tree(a),p/'sensor_phases.py',folder,out)
