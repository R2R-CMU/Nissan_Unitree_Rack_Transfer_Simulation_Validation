"""Run placement alternatives against the same stock, gravity and acceptance thresholds."""

import argparse
import xml.etree.ElementTree as ET
from functools import partial
from pathlib import Path

import numpy as np

from ..physics.scene import nums
from .batch_physics import run
from .compact_cell import SEQUENCE, TARGETS, cell, slot_name
from .compact_job import FLANGE_OFFSET, CompactJob
from .physics import rz
from .physics_flange import read_pose


class GuidedPocketTrial(CompactJob):
    def __init__(
        self,
        *args,
        nose_pocket=False,
        seat_feedback=False,
        grasp_feedback=False,
        retry_free_turn=False,
        upper_dock=False,
        upper_source_relief=False,
        **kwargs,
    ):
        self.nose_pocket = nose_pocket
        self.seat_feedback = seat_feedback
        self.grasp_feedback = grasp_feedback
        self.retry_free_turn = retry_free_turn
        self.upper_dock = upper_dock
        self.upper_source_relief = upper_source_relief
        self.seat_phase = None
        super().__init__(*args, **kwargs)

    def _set_profile(self):
        super()._set_profile()
        self.target_dock_advance = 0.0
        if self.upper_dock and self.orders[self.order_index]["target"] // 5 == 0:
            self.target_dock_lateral = 0.145
            self.target_dock_advance = 0.025

    def _make_scene(self, *args):
        xml = super()._make_scene(*args)
        if self.upper_source_relief:
            from .source_relief import install_upper_door_trays

            root = ET.fromstring(xml)
            install_upper_door_trays(root)
            xml = ET.tostring(root, encoding="unicode")
        if not self.nose_pocket:
            return xml
        root = ET.fromstring(xml)
        cart = root.find(".//body[@name='target_cart']")
        for slot, family in self.pocket_part_types.items():
            if family != "upper_hatch_finisher":
                continue
            prefix = slot_name("target", slot)
            _, y, z = cell("target", slot)
            for geom in list(cart.findall("geom")):
                if geom.get("name", "").startswith(prefix + "_dunnage"):
                    cart.remove(geom)
            # The rear guides receive the thin, curved end, and the front pads
            # support the pickup flange. Each surface has ordinary friction.
            pads = [
                ("nose_base", [0.491, y - 0.039, z + 0.033], [0.042, 0.043, 0.008], 0.0)
            ]
            for side in (-1, 1):
                pads.append(
                    (
                        "cheek" + str(side),
                        [0.491, y - 0.039 + side * 0.027, z + 0.070],
                        [0.040, 0.004, 0.031],
                        -side * 0.40,
                    )
                )
            for side in (-1, 1):
                pads.append(
                    (
                        "foot" + str(side),
                        [0.392, y + side * 0.034, z + 0.004],
                        [0.025, 0.008, 0.004],
                        0.0,
                    )
                )
            for name, pos, size, roll in pads:
                ET.SubElement(
                    cart,
                    "geom",
                    name=prefix + "_dunnage_" + name,
                    type="box",
                    pos=nums(pos),
                    size=nums(size),
                    euler=nums([roll, 0, 0]),
                    friction=".42 .007 .001",
                    solref=".016 1",
                    contype="8",
                    conaffinity="23",
                    rgba=".29 .28 .27 1",
                    group="0",
                )
        return ET.tostring(root, encoding="unicode")

    def _face_pose(self):
        tcp = self.data.site("grasp_center")
        return read_pose(
            self.model,
            self.data,
            self.part_type,
            tcp.xpos,
            tcp.xmat.reshape(3, 3),
            (-0.12, -0.068, -0.052),
        )

    def _policy(self):
        # At the back-door pickup, the distal index pad can otherwise walk off
        # the top edge of the flange while turning. Register the centre on the
        # wrist camera immediately before the three fingers close.
        if (
            self.grasp_feedback
            and self.part_type == "back_door_finisher"
            and self.cycles % 3 == 0
        ):
            final_approach = self.phase == "reach" and self.stage_age > 1.16
            closing = self.phase == "close" and self.stage_age < 0.36
            if final_approach or closing:
                tcp = self.data.site("grasp_center")
                pose = self._face_pose()
                if pose is not None:
                    position, rotation = pose
                    target = FLANGE_OFFSET + np.array([0.0, 0.008, -0.012])
                    error = rz(self.map_yaw) @ (position + rotation @ target - tcp.xpos)
                    self.pick += np.clip(0.40 * error, -0.0032, 0.0032)
        super()._policy()

    def _plan_payload_turn(self):
        super()._plan_payload_turn()
        if (
            self.retry_free_turn
            and self.part_type == "upper_hatch_finisher"
            and self.turn_attempts >= 1
        ):
            from .free_wrist_turn import orientation_first

            orientation_first(self, rz(-self.map_yaw) @ self.turn_end)

    def _goto(self, phase):
        if (
            self.seat_feedback
            and self.part_type == "upper_hatch_finisher"
            and phase in ("lower", "open")
            and self.phase in ("insert", "lower")
            and self._correct_seating(phase)
        ):
            return
        super()._goto(phase)

    def _correct_seating(self, next_phase):
        entering = next_phase == "lower"
        now = self.data.time
        if self.seat_phase != next_phase:
            self.seat_deadline = now + (2.2 if entering else 1.2)
            self.seat_phase = next_phase
            self.seat_origin = self.place.copy()
            self.seat_last = -1.0
        if now - self.seat_last < 0.08:
            return True
        self.seat_last = now
        pose = self._face_pose()
        observed = None if pose is None else self._in_map(pose[0])
        if observed is not None and now < self.seat_deadline:
            target = self.dest.copy()
            target[2] += self.entry_lift if entering else 0.005
            error = target - observed
            if (
                error[0] > 0.012
                or abs(error[1]) > 0.022
                or (not entering and error[2] < -0.016)
            ):
                correction = np.clip(
                    error * [0.4, 0.4, 0.0 if entering else 0.3],
                    [-0.004, -0.004, -0.005],
                    [0.005, 0.004, 0.0],
                )
                relative = self.place + correction - self.seat_origin
                self.place = self.seat_origin + np.clip(
                    relative, [-0.025, -0.035, -0.043], [0.065, 0.035, 0.0]
                )
                return True
        if not entering:
            self.events.append(
                {
                    "t": round(now, 3),
                    "event": "measured_open_request",
                    "marker": pose is not None,
                    "pose": None if observed is None else observed.tolist(),
                }
            )
        return False

    def summary(self):
        report = super().summary()
        report["hatch_receiver"] = (
            "rear nose pocket with front flange supports"
            if self.nose_pocket
            else "web guide"
        )
        report["retry_orientation_first"] = self.retry_free_turn
        report["upper_target_docking_adjusted"] = self.upper_dock
        report["upper_source_tray"] = (
            "S01/S04 fixed U trays with open front and shell side guides"
            if self.upper_source_relief
            else "flat shelves"
        )
        report["hatch_seating_feedback"] = self.seat_feedback
        report["back_door_wrist_grasp_feedback"] = self.grasp_feedback
        return report


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seed", type=int, default=3)
    parser.add_argument("--count", type=int, default=3)
    parser.add_argument("--hatch-only", action="store_true")
    parser.add_argument(
        "--fixtures", choices=["order", "shipment", "pilot"], default="order"
    )
    parser.add_argument("--nose-pocket", action="store_true")
    parser.add_argument("--seat-feedback", action="store_true")
    parser.add_argument("--grasp-feedback", action="store_true")
    parser.add_argument("--retry-free-turn", action="store_true")
    parser.add_argument("--upper-dock", action="store_true")
    parser.add_argument("--upper-source-relief", action="store_true")
    parser.add_argument(
        "--upper-door-only", action="store_true", help="Run S04 to D05 only."
    )
    parser.add_argument(
        "--upper-first",
        action="store_true",
        help="Move the upper-row pillar directly after the first four transfers.",
    )
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    factory = partial(
        GuidedPocketTrial,
        nose_pocket=args.nose_pocket,
        seat_feedback=args.seat_feedback,
        grasp_feedback=args.grasp_feedback,
        fixture_set=args.fixtures,
        retry_free_turn=args.retry_free_turn,
        upper_dock=args.upper_dock,
        upper_source_relief=args.upper_source_relief,
    )
    orders = None
    if args.upper_first:
        priority = (7, 8, 6, 4, 1, 3)
        assigned = dict(zip(SEQUENCE, TARGETS, strict=True))
        queue = (*priority, *(s for s in SEQUENCE if s not in priority))
        orders = [(s, assigned[s]) for s in queue]
    if args.hatch_only:
        orders = [(8, 8)]
    if args.upper_door_only:
        orders = [(3, 4)]
    run(
        args.out,
        count=1 if args.hatch_only or args.upper_door_only else args.count,
        seed=args.seed,
        units_per_family=5,
        arm_body_contact=True,
        orders=orders,
        job_factory=factory,
    )
