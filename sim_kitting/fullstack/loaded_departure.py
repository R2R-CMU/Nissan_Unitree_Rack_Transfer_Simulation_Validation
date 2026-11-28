"""Clear the source rack with the held back-door trim before turning into the aisle."""

import argparse
from functools import partial
from pathlib import Path

import mujoco
import numpy as np

from sim_kitting.fullstack import compact_job, warp_batch
from sim_kitting.fullstack.navigation import wrap, yaw_rotation
from sim_kitting.fullstack.source_withdrawal import ContinuousWithdrawal


class LoadedDeparture(ContinuousWithdrawal):
    # The longest corner is <190 mm from the proxy flange centre. The remaining
    # 50 mm covers flange-to-wrist offset and measured in-hand displacement.
    load_radius_m = 0.240
    divider_front_m = 0.291
    extra_clearance_m = 0.12
    aisle_waypoint = np.array([-0.62, 1.12])

    def __init__(self, *args, initial_pose=None, **kwargs):
        super().__init__(*args, **kwargs)
        self.initial_condition = None
        if initial_pose is not None:
            from sim_kitting.fullstack.pose_trials import set_start

            self.initial_condition = set_start(self, *initial_pose)
        self.ordinary_docking = self.nav.command
        self.nav.command = self._loaded_command
        self.departure_phase = "back_out"
        self.clear_since = None
        self.min_transit_margin = None

    def _wrist_xy(self):
        # FK relative to the pelvis cancels the simulator world transform. Put the
        # wrist into surveyed coordinates using the measured IMU and AprilTag pose.
        pelvis = self.data.body("pelvis")
        wrist_in_pelvis = pelvis.xmat.reshape(3, 3).T @ (
            self.data.site_xpos[self.tool_id] - pelvis.xpos
        )
        imu = np.empty(9)
        mujoco.mju_quat2Mat(imu, self.data.sensor("nav_attitude").data)
        attitude = imu.reshape(3, 3)
        map_attitude = (
            yaw_rotation(self.nav.pose[2] - np.arctan2(attitude[1, 0], attitude[0, 0]))
            @ attitude
        )
        return self.nav.pose[:2] + (map_attitude @ wrist_in_pelvis)[:2]

    def _loaded_command(self, station, slot=0, goal_offset_x=0.0):
        if (
            self.phase != "carry"
            or station != "target"
            or self.departure_phase == "clear"
        ):
            return self.ordinary_docking(station, slot, goal_offset_x)

        # Keep the source rack as the control frame during the departure. The
        # ordinary navigation update supplies AprilTag/stance odometry, map
        # validation, and a heading-held physical reverse gait command.
        back = self.ordinary_docking("source", self.source_slot, goal_offset_x=-0.645)
        self.nav.at_goal = False
        pose = self.nav.pose
        if self.nav.lost or self.nav.no_route:
            return np.zeros(3)
        wrist = self._wrist_xy()
        radius = np.linalg.norm(wrist - pose[:2]) + self.load_radius_m
        sweep = self.divider_front_m - (pose[0] + radius)
        if self.departure_phase == "back_out":
            if (
                sweep >= self.extra_clearance_m
                and abs(wrap(pose[2])) < 0.20
                and pose[0] < -0.46
            ):
                if self.clear_since is None:
                    self.clear_since = self.data.time
                if self.data.time - self.clear_since >= 0.20:
                    self.departure_phase = "aisle"
                    self.velocity_integral[:] = 0.0
                    self.events.append(
                        {
                            "event": "swept_load_cleared_source",
                            "t": round(self.data.time, 3),
                            "estimated_clearance_m": round(float(sweep), 4),
                            "pelvis_xy_m": pose[:2].round(4).tolist(),
                        }
                    )
            else:
                self.clear_since = None
            return back

        can_leave = wrist[1] - self.load_radius_m > 0.86 and pose[1] > 1.0
        if can_leave:
            self.events.append(
                {
                    "event": "cleared_source_end",
                    "t": round(self.data.time, 3),
                    "estimated_wrist_y_m": round(float(wrist[1]), 4),
                    "pelvis_xy_m": pose[:2].round(4).tolist(),
                }
            )
            self.departure_phase = "clear"
            self.velocity_integral[:] = 0.0
            self.nav.select_banks()
            return self.ordinary_docking(station, slot, goal_offset_x)
        if not self.nav.map.visible(pose[:2], self.aisle_waypoint):
            return np.zeros(3)
        delta = self.aisle_waypoint - pose[:2]
        world_velocity = np.clip(1.6 * delta, [-0.23, -0.18], [0.17, 0.20])
        yaw_rate = float(np.clip(0.90 * wrap(np.pi / 2 - pose[2]), -0.22, 0.22))
        self.min_transit_margin = (
            sweep
            if self.min_transit_margin is None
            else min(self.min_transit_margin, sweep)
        )
        # Hold both lateral progress and further yaw if the conservative swept
        # envelope approaches the source plane. Drive along its outward normal.
        if sweep < self.extra_clearance_m:
            world_velocity = np.array([-0.21, 0.0])
            yaw_rate = 0.0
        body_velocity = yaw_rotation(pose[2])[:2, :2].T @ world_velocity
        return np.r_[body_velocity, yaw_rate]

    def summary(self):
        result = super().summary()
        result["initial_condition"] = self.initial_condition
        result["loaded_departure"] = {
            "phase": self.departure_phase,
            "load_radius_m": self.load_radius_m,
            "required_clearance_m": self.extra_clearance_m,
            "waypoint_xy_m": self.aisle_waypoint.tolist(),
            "minimum_estimated_turn_plane_clearance_m": self.min_transit_margin,
            "observation": "surveyed rack, AprilTags and stance-foot odometry, wrist FK and IMU",
        }
        return result


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--seed", type=int, default=3)
    parser.add_argument("--robot-start", choices=("left", "right"))
    parser.add_argument("--part-start", choices=("cw", "ccw"))
    args = parser.parse_args()
    if (args.robot_start is None) != (args.part_start is None):
        parser.error("Choose both independently defined start conditions.")
    from sim_kitting.fullstack import factory_cycle
    from sim_kitting.fullstack.contact_trace import ContactTraceCycle

    factory_cycle.WarpTorqueCycle = partial(ContactTraceCycle, output=args.out)
    compact_job.CompactJob = partial(
        LoadedDeparture,
        initial_pose=(args.robot_start, args.part_start) if args.robot_start else None,
        through_insertion=True,
        nose_pocket=True,
        seat_feedback=True,
        grasp_feedback=True,
        fixture_set="pilot",
    )
    warp_batch.run(
        args.out,
        count=1,
        seed=args.seed,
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
