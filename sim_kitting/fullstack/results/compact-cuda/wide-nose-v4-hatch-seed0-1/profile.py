from pathlib import Path
from functools import partial
import sys
from sim_kitting.fullstack import compact_job,warp_batch
from sim_kitting.fullstack.hatch_receiver import WideHatchReceiverTrial
out=Path(sys.argv[1]);case=sys.argv[2];n=int(sys.argv[3]);seed=int(sys.argv[4])
compact_job.CompactJob=partial(WideHatchReceiverTrial,seat_feedback=True,grasp_feedback=True,fixture_set='pilot',retry_free_turn=True)
orders=[(8,8)] if case=='hatch' else None
warp_batch.run(out,count=n,seed=seed,gait='sonic-aisle',device_torques=True,units_per_family=5,arm_body_contact=True,layout='compact',physics_profile='sleep-250hz',orders=orders,pillar_clearance=True,yield_to_station=True)
