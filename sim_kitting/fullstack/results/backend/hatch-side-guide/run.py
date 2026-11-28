"""Run the candidate from an isolated copy of the deployed physics code."""
from pathlib import Path
import sys

from sim_kitting.fullstack import compact_trials, warp_batch
from fixture import OutboardWebGuide

compact_trials.GuidedPocketTrial = OutboardWebGuide
orders = [(8, 8)] if sys.argv[2] == 'single' else [(7, 7), (8, 8), (6, 6)]
warp_batch.run(
    Path(sys.argv[1]), count=len(orders), seed=0, gait='sonic-aisle',
    device_torques=True, units_per_family=5, arm_body_contact=True,
    layout='compact', physics_profile='sleep-250hz', yield_to_station=True,
    seat_feedback=True, grasp_feedback=True, fixture_set='pilot',
    pillar_clearance=True, orders=orders,
)
