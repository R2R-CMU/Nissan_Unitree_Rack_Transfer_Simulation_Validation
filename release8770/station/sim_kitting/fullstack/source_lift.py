"""Test a measured, upright lift of the back-door finisher at source S07."""

import argparse
from functools import partial
from pathlib import Path

import numpy as np

from sim_kitting.fullstack import compact_job, warp_batch
from sim_kitting.fullstack.physics import rz
from sim_kitting.fullstack.thumb_cover import ThumbCoverTrial


class MeasuredSourceLift(ThumbCoverTrial):
    def _goto(self, phase):
        if phase == "extract" and self.phase == "lift":
            self.last_rise = (
                self._in_map(self.data.site_xpos[self.tool_id])[2] - self.lift_start[2]
            )
            if self.last_rise < 0.040 and self.stage_age < 1.8:
                return
            self.events.append(
                {
                    "event": "source_wrist_lift",
                    "t": round(self.data.time, 3),
                    "command_m": 0.067,
                    "measured_m": round(float(self.last_rise), 4),
                }
            )
        super()._goto(phase)
        if phase == "lift" and self.phase == phase:
            # Joint encoders, attitude and stance feet give the tool pose in
            # the dock frame. The workpiece remains an independent free body.
            self.lift_start = self.hand_start.copy()
            self.rot = rz(self.map_yaw) @ self.data.site_xmat[self.tool_id].reshape(
                3, 3
            )

    def _move_hand(self, target, duration):
        if self.phase == "lift":
            target = self.lift_start + np.array([0.0, 0.0, 0.067])
            duration = 1.10
        elif self.phase == "extract":
            target = np.array(target)
            target[2] = self.lift_start[2] + 0.050
        return super()._move_hand(target, duration)

    def _ik(self, xyz, yaw, seed_q=None):
        q = super()._ik(xyz, yaw, seed_q)
        if seed_q is not None and self.phase == "lift":
            # The elevated wrist at 11.0 s has multiple IK branches. Keep a
            # continuous joint target as the feet move under the loaded arm.
            return seed_q + np.clip(q - seed_q, -0.12, 0.12)
        return q


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    compact_job.CompactJob = partial(
        MeasuredSourceLift,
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
