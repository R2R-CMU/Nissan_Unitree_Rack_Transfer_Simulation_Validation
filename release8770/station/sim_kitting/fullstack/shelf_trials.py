"""Measure each physical source/destination lane independently on the stocked workcell."""
import argparse
from functools import partial
from pathlib import Path
from .compact_cell import SEQUENCE, TARGETS
from .compact_score import inspect_run
from .mounted_trial import GuardedMountedTrial
from .warp_batch import run


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('root', type=Path)
    parser.add_argument('source', type=int, choices=range(1, 16))
    args = parser.parse_args()
    source = args.source - 1
    target = TARGETS[SEQUENCE.index(source)]
    path = args.root / f'S{source+1:02}-D{target+1:02}'
    factory = partial(GuardedMountedTrial, seat_feedback=True, grasp_feedback=True,
                      retry_free_turn=True, top_mount=True, housing=True, fixture_set='pilot')
    run(path, count=1, seed=412309, gait='sonic-aisle', orders=[(source, target)],
        layout='compact', units_per_family=5, arm_body_contact=True, device_torques=True,
        physics_profile='sleep-250hz', yield_to_station=True, job_factory=factory)
    inspect_run(path)


if __name__ == '__main__':
    main()
