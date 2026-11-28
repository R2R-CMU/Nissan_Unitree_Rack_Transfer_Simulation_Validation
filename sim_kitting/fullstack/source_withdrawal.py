"""Test continuous right-arm commands during the loaded lift, withdrawal and carry."""

import argparse
from functools import partial
from pathlib import Path

import numpy as np

from sim_kitting.fullstack import compact_job, warp_batch
from sim_kitting.fullstack.source_lift import MeasuredSourceLift


class ContinuousWithdrawal(MeasuredSourceLift):
    def __init__(self, *args, through_insertion=False, **kwargs):
        self.through_insertion = through_insertion
        super().__init__(*args, **kwargs)

    def _goto(self, phase):
        previous_phase = self.phase
        super()._goto(phase)
        if (
            self.through_insertion
            and phase == "preinsert"
            and previous_phase == "orient_payload"
        ):
            # The smooth free-space turn ends at zero commanded velocity. The
            # first insertion IK target starts from the current arm configuration.
            self.previous_arm_step = np.zeros(len(self.arm_a))

    def _ik(self, xyz, yaw, seed_q=None):
        q = super()._ik(xyz, yaw, seed_q)
        if seed_q is None:
            return q
        if self.phase == "lift":
            # The preceding lift experiment has already bounded the command.
            self.previous_arm_step = q - seed_q
            return q
        loaded_approach = self.through_insertion and self.phase in (
            "preinsert",
            "insert",
            "lower",
            "open",
            "withdraw",
        )
        if self.phase not in ("extract", "carry") and not loaded_approach:
            return q
        # The next IK solution can use a distant branch when the supporting
        # foot changes. Rate-limit both joint position and its first difference,
        # using the previous commanded step across both phase boundaries.
        previous = self.previous_arm_step
        desired = np.clip(q - seed_q, -0.070, 0.070)
        change = previous + np.clip(desired - previous, -0.022, 0.022)
        bounded = np.clip(seed_q + change, self.limits[:, 0], self.limits[:, 1])
        self.previous_arm_step = bounded - seed_q
        return bounded


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--through-insertion", action="store_true")
    args = parser.parse_args()
    from sim_kitting.fullstack import factory_cycle
    from sim_kitting.fullstack.contact_trace import ContactTraceCycle

    factory_cycle.WarpTorqueCycle = partial(ContactTraceCycle, output=args.out)
    compact_job.CompactJob = partial(
        ContinuousWithdrawal,
        through_insertion=args.through_insertion,
        nose_pocket=True,
        seat_feedback=True,
        grasp_feedback=True,
        fixture_set="pilot",
    )
    warp_batch.run(
        args.out,
        count=1,
        seed=3,
        gait="sonic-aisle",
        device="cuda:0",
        navigation=True,
        orders=[(6, 6)],
        device_torques=True,
        units_per_family=5,
        arm_body_contact=True,
        layout="compact",
        physics_profile="sleep-250hz",
        yield_to_station=True,
    )
