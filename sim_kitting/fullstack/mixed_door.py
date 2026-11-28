"""One G1 and one fixed pair of prototype racks for a three-family work order."""

import argparse
import xml.etree.ElementTree as ET
from functools import partial
from pathlib import Path

from sim_kitting.fullstack import compact_job, warp_batch
from sim_kitting.fullstack.compact_cell import cell, slot_name
from sim_kitting.fullstack.compact_trials import GuidedPocketTrial
from sim_kitting.fullstack.loaded_departure import LoadedDeparture
from sim_kitting.physics.scene import nums


class MixedDoorJob(LoadedDeparture):
    def __init__(self, *args, hatch_wrist_retry=False, **kwargs):
        from sim_kitting.fullstack.release_clearance import enable_pillar_clearance

        self.hatch_wrist_retry = hatch_wrist_retry
        super().__init__(*args, **kwargs)
        enable_pillar_clearance(self)

    def _make_scene(self, *args):
        root = ET.fromstring(super()._make_scene(*args))
        cart = root.find(".//body[@name='target_cart']")
        for slot, family in self.pocket_part_types.items():
            if family != "upper_hatch_finisher":
                continue
            _, center, floor = cell("target", slot)
            # The same three surfaces as the accepted mixed-warp-web-guide
            # trace. They remain bolted in place for the entire shipment.
            surfaces = (
                ("web_ledge", 0.439, -0.082, 0.034, 0.006),
                ("web_mount_front", 0.408, -0.098, 0.003, 0.011),
                ("web_mount_rear", 0.470, -0.098, 0.003, 0.011),
            )
            for name, depth, offset, half_depth, half_width in surfaces:
                ET.SubElement(
                    cart,
                    "geom",
                    name=slot_name("target", slot) + "_dunnage_" + name,
                    type="box",
                    pos=nums([depth, center + offset, floor + 0.086]),
                    size=nums([half_depth, half_width, 0.004]),
                    friction=".42 .007 .001",
                    solref=".016 1",
                    contype="8",
                    conaffinity="23",
                    rgba=".29 .28 .27 1",
                    group="0",
                )
        return ET.tostring(root, encoding="unicode")

    def _select(self):
        super()._select()
        self.departure_phase = "back_out"
        self.clear_since = None
        self.min_transit_margin = None

    def _ik(self, xyz, yaw, seed_q=None):
        if self.part_type == "back_door_finisher":
            return super()._ik(xyz, yaw, seed_q)
        return GuidedPocketTrial._ik(self, xyz, yaw, seed_q)

    def _goto(self, phase):
        if self.part_type == "back_door_finisher":
            return super()._goto(phase)
        return GuidedPocketTrial._goto(self, phase)

    def _move_hand(self, target, duration):
        if self.part_type == "back_door_finisher":
            return super()._move_hand(target, duration)
        return GuidedPocketTrial._move_hand(self, target, duration)

    def _loaded_command(self, station, slot=0, goal_offset_x=0.0):
        if self.part_type == "back_door_finisher":
            return super()._loaded_command(station, slot, goal_offset_x)
        return self.ordinary_docking(station, slot, goal_offset_x)

    def _plan_payload_turn(self):
        super()._plan_payload_turn()
        # A measured orientation miss, while the part is held in free space,
        # permits a bounded change of wrist position on the second attempt.
        if (
            self.hatch_wrist_retry
            and self.part_type == "upper_hatch_finisher"
            and self.turn_attempts >= 1
        ):
            from sim_kitting.fullstack.free_wrist_turn import orientation_first
            from sim_kitting.fullstack.physics import rz

            orientation_first(self, rz(-self.map_yaw) @ self.turn_end)

    def summary(self):
        report = super().summary()
        report["hatch_web_guide"] = (
            "Fixed 68 mm padded ledge with two side mounts in D09."
        )
        report["hardware_note"] = (
            "The same 3 mm right-thumb cover stays on for all three orders."
        )
        report["hatch_free_wrist_after_measured_miss"] = self.hatch_wrist_retry
        return report


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--hatch-only", action="store_true")
    parser.add_argument("--hatch-wrist-retry", action="store_true")
    args = parser.parse_args()
    from sim_kitting.fullstack import factory_cycle
    from sim_kitting.fullstack.contact_trace import ContactTraceCycle

    factory_cycle.WarpTorqueCycle = partial(ContactTraceCycle, output=args.out)
    compact_job.CompactJob = partial(
        MixedDoorJob,
        hatch_wrist_retry=args.hatch_wrist_retry,
        through_insertion=True,
        nose_pocket=True,
        grasp_feedback=True,
        seat_feedback=True,
        fixture_set="pilot",
    )
    orders = [(8, 8)] if args.hatch_only else [(7, 7), (8, 8), (6, 6)]
    warp_batch.run(
        args.out,
        count=len(orders),
        seed=0,
        gait="sonic-aisle",
        device_torques=True,
        layout="compact",
        physics_profile="sleep-250hz",
        arm_body_contact=True,
        units_per_family=5,
        orders=orders,
        yield_to_station=True,
    )
