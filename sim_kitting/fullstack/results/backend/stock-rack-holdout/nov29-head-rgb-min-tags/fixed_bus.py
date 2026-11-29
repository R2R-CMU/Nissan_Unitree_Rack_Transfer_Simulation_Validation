"""Remove floor entries from the map on an otherwise identical recorded input stream."""
import json
from pathlib import Path
import re
import time
import numpy as np
from sim_kitting.fullstack.onboard_replay import replay

study=Path(__file__).resolve().parent
plan=json.loads((study/'protocol.json').read_text())
runs=Path.home()/'.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard'
result=[]
for order in plan['cases']:
    folder=runs/f"{plan['control']}-{order['seed']}-head-rgb-s{order['source']:02d}"
    while not (folder/'sensor-replay.json').exists():time.sleep(4)
    reference=json.loads((folder/'sensor-replay.json').read_text());assert reference['passed'] and reference['max_command_delta']==0
    try:
        out=replay(folder)
        row={'run':folder.name,'all_reference_actions_identical':True,'ticks':out['ticks']}
    except ValueError as e:
        msg=str(e);m=re.fullmatch(r"(command|kp|kd) differed by ([0-9.eE+\-]+) at ([0-9.]+)s",msg);d=re.fullmatch(r'Controller decision differed at ([0-9.]+)s',msg)
        if m:changed,delta,t=m.group(1),float(m.group(2)),float(m.group(3))
        elif d:changed,delta,t='phase or status',None,float(d.group(1))
        else:raise
        with np.load(folder/'robot-bus.npz') as bus:
            idx=int(np.argmin(np.abs(bus['time']-t)));phase=str(bus['phase'][idx])
        row={'run':folder.name,'all_reference_actions_identical':False,'previous_ticks_identical':idx,'first_changed_time':t,'reference_phase':phase,'changed':changed,'max_abs_delta_at_first_difference':delta}
    result.append(row);print(row,flush=True)
    (study/'same-input-survey-removal.json').write_text(json.dumps({'method':'The 45-tag map/controller received every original 49-tag RGB frame and motor-bus measurement. Printed floor tags remained visible in these archived inputs but could not enter its survey-constrained pose fit. An actual physical replay with the printed floor tags removed is separately reported.','cases':result},indent=2)+'\n')
