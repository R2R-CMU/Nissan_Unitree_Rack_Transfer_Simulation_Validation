"""Bench comparison of a removable 3 mm cover on the right Dex3 thumb."""

import argparse
import xml.etree.ElementTree as ET
from functools import partial
from pathlib import Path

import numpy as np

from sim_kitting.physics.scene import nums
from sim_kitting.fullstack import compact_job, warp_batch
from sim_kitting.fullstack.compact_trials import GuidedPocketTrial


class ThumbCoverTrial(GuidedPocketTrial):
    def _make_scene(self, *args):
        root = ET.fromstring(super()._make_scene(*args))
        link = root.find(".//body[@name='right_hand_thumb_2_link']")
        pad = link.find("geom[@name='pad_thumb']")
        inner = float(pad.get("size"))
        outer = inner + 0.003
        pad.set("size", nums([outer]))
        # A full spherical sleeve around the existing fingertip sphere is a
        # proxy for the molded cover. Its zero-joint body adds the shell mass
        # and inertia at the measured pad centre while retaining the original
        # collision name and the stock material's friction and compliance.
        shell = ET.SubElement(
            link, "body", name="right_thumb_cover", pos=pad.get("pos")
        )
        density = 1100.0
        mass = 4 * np.pi * density * (outer**3 - inner**3) / 3
        inertia = 2 * mass * (outer**5 - inner**5) / (5 * (outer**3 - inner**3))
        ET.SubElement(
            shell,
            "inertial",
            pos="0 0 0",
            mass=str(mass),
            diaginertia=nums([inertia] * 3),
        )
        ET.SubElement(
            shell,
            "geom",
            name="thumb_cover_surface",
            type="sphere",
            size=nums([outer]),
            rgba=".18 .18 .19 1",
            group="1",
            contype="0",
            conaffinity="0",
        )
        return ET.tostring(root, encoding="unicode")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    # Match the comparison scene. The unused D09 hatch nest is installed on
    # both racks under test. S07/D07 keep the same back-door workpiece/fixtures.
    compact_job.CompactJob = partial(
        ThumbCoverTrial,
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
