"""Replay archived stock inputs through the candidate up to its first intentional departure."""
import hashlib
import json
import sys
from pathlib import Path
import numpy as np
from sim_kitting.fullstack.onboard_recovery import InspectionPolicy
from sim_kitting.fullstack.onboard_replay import replay

class InspectionRequested(Exception):
    pass

def trigger(policy):
    residual = np.abs(policy.closure * policy.hand_shut - policy.data.qpos[policy.qadr[policy.fing_a]])
    raise InspectionRequested(dict(time_s=round(policy.clock, 3), phase=policy.phase,
                                   opposing_encoder_undertravel_rad=[round(float(residual[:3].max()),3),
                                                                    round(float(residual[3:].max()),3)]))

InspectionPolicy._begin_door_inspection = trigger
out = {}
for arg in sys.argv[1:]:
    folder = Path(arg)
    try:
        result = replay(folder)
    except InspectionRequested as observation:
        result = dict(triggered=True, **observation.args[0])
    else:
        result = dict(triggered=False, exact_original_replay=result)
    result['bus_sha256'] = hashlib.sha256((folder/'robot-bus.npz').read_bytes()).hexdigest()
    out[folder.name] = result
    print(folder.name, result, flush=True)
(Path(__file__).resolve().parent/'shadow.json').write_text(json.dumps(out,indent=2)+'\n')
