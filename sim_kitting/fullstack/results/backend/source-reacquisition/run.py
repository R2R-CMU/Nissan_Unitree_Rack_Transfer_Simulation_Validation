"""Paired shelf experiment with the original gaze routine or an active wrist look."""
from pathlib import Path
import sys
from functools import partial
from sim_kitting.fullstack.compact_cell import SEQUENCE,TARGETS
from sim_kitting.fullstack.compact_score import inspect_run
from sim_kitting.fullstack.warp_batch import run
from source_scan import SourceScanTrial
root=Path(sys.argv[1])
source=int(sys.argv[2])-1
target=TARGETS[SEQUENCE.index(source)]
out=root/f'S{source+1:02}-D{target+1:02}'
factory=partial(SourceScanTrial,seat_feedback=True,grasp_feedback=True,retry_free_turn=True,
                top_mount=True,housing=True,fixture_set='pilot',image_folder=out/'optics')
run(out,count=1,seed=412309,gait='sonic-aisle',orders=[(source,target)],layout='compact',
    units_per_family=5,arm_body_contact=True,device_torques=True,physics_profile='sleep-250hz',
    yield_to_station=True,job_factory=factory)
inspect_run(out)
