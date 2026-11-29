"""Locate drops in the measured physics and extract end-of-order support and pose."""
import json
from pathlib import Path
import time

import mujoco
import numpy as np
try:
    from sim_kitting.fullstack.onboard_drop_audit import first_drop
except ModuleNotFoundError:
    from onboard_drop_audit import first_drop
from sim_kitting.fullstack.onboard_trials import HERE

get=lambda p:json.loads(p.read_text())
study=Path(__file__).resolve().parent
root=HERE/'results/onboard';plan=get(study/'protocol.json');records={}
for o in plan['orders']:
    folder=root/f"{plan['cohort']}-{o['seed']}-{plan['profile']}-s{o['source']:02d}"
    while not (folder/'onboard-score.json').is_file():time.sleep(2)
    score=get(folder/'onboard-score.json');order=score['by_order'][0]
    timing=None
    if order['drop']:
        m=mujoco.MjModel.from_xml_path(str(folder/'scene.xml'))
        with np.load(folder/'trajectory.npz',allow_pickle=False) as source:
            trace={k:source[k] for k in ('time','qpos','phase','order_index')}
        timing=first_drop(m,trace,0,o['source'])
    records[folder.name]={'drop':order['drop'],'timing':timing,'end_of_order':{k:order.get(k) for k in ('accepted','in_assigned_pocket','physically_released','rest_speed_m_s','position_error_mm','angular_error_deg','robot_requested_help','unsupported_descent_m')},'trace_sha256':score['provenance']['trajectory_sha256']}
    path=study/'physical-outcomes.json';temp=path.with_suffix('.pending')
    temp.write_text(json.dumps(records,indent=2)+'\n');temp.replace(path)
