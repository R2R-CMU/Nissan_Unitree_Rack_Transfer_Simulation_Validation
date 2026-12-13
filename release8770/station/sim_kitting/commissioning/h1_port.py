"""Bench port to a Unitree H1-2 arm with the same Dex3 hand on a rack-height mount."""

import json
import xml.etree.ElementTree as ET
from copy import deepcopy
from functools import partial
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np

from ..kitting_sim import KittingSim
from ..physics.scene import MODEL_FILE, model_for

H1_XML = MODEL_FILE.parents[1] / "h1_2" / "h1_2.xml"


def bench_xml(out, shoulder_x, shoulder_y, shoulder_z, hand_pitch=0.0):
    g1 = ET.parse(MODEL_FILE).getroot()
    h1 = ET.parse(H1_XML).getroot()
    # The rig mounts an H1 right arm at the cell. Both arm lengths and limits
    # come from Unitree. A common three-finger hand isolates the interface test.
    root = ET.Element("mujoco", model="h1_2_right_arm_bench")
    ET.SubElement(root, "compiler", angle="radian")
    meshes = ET.SubElement(root, "asset")
    world = ET.SubElement(root, "worldbody")
    rig = ET.SubElement(
        world, "body", name="pelvis", pos=f"{shoulder_x} {shoulder_y} {shoulder_z}"
    )
    ET.SubElement(rig, "inertial", pos="0 0 0", mass="28", diaginertia="1 1 1")
    ET.SubElement(
        rig,
        "geom",
        type="box",
        size=".045 .045 .45",
        pos="0 0 -.46",
        rgba=".19 .24 .29 1",
    )
    arm = deepcopy(h1.find(".//body[@name='right_shoulder_pitch_link']"))
    arm.set("pos", "0 0 0")
    rig.append(arm)
    arm.find(".//body[@name='right_elbow_pitch_link']").set("name", "right_elbow_link")
    wrist = arm.find(".//body[@name='right_wrist_yaw_link']")
    wrist.set("name", "h1_wrist_flange")
    for child in list(wrist):
        if child.tag == "body" or (
            child.tag == "geom" and child.get("mesh") == "R_hand_base_link"
        ):
            wrist.remove(child)
    flange = ET.SubElement(
        wrist, "body", name="right_wrist_yaw_link", euler=f"0 {hand_pitch} 0"
    )
    g1w = g1.find(".//body[@name='right_wrist_yaw_link']")
    for child in g1w:
        if child.tag == "body" or child.get("mesh") == "right_hand_palm_link":
            flange.append(deepcopy(child))
    names = {g.get("mesh") for g in rig.iter("geom") if g.get("mesh")}
    for name in sorted(names):
        is_hand = name.startswith("right_hand_")
        reference, model = (g1, MODEL_FILE) if is_hand else (h1, H1_XML)
        decl = deepcopy(reference.find(f"./asset/mesh[@name='{name}']"))
        decl.set("file", str(model.parent / "meshes" / decl.get("file")))
        meshes.append(decl)
    ET.ElementTree(root).write(out)


def check(path, seed=321, src=0, dest=2, part="air_duct"):
    sim = KittingSim(
        seed=seed,
        part_type=part,
        source_slot=src,
        target_slot=dest,
        workcell="industrial",
        model_factory=partial(model_for, robot_file=path, workcell="industrial"),
    )
    try:
        sim.command("start")
        lifted = False
        while sim.status == "running" and sim.sim_time < 40:
            sim.step(0.08)
            t = sim.truth()
            lifted |= t["part_xyz"][2] > t["source_xyz"][2] + 0.07
        sim.step(0.3)
        t = sim.truth()
        err = float(np.linalg.norm(np.subtract(t["target_xyz"], t["part_xyz"])))
        return {
            "part": part,
            "source_slot": src,
            "target_slot": dest,
            "seed": seed,
            "status": sim.status,
            "lifted": bool(lifted),
            "released": bool(t["released"]),
            "error_mm": round(err * 1000, 2),
            "passed": bool(
                lifted
                and sim.status == "completed"
                and t["released"]
                and err <= 0.05
                and t["part_speed"] < 0.02
            ),
            "events": [
                e
                for e in sim.events
                if e["type"] in ("fault_detected", "operator_requested")
            ],
        }
    finally:
        sim.close()


# Candidate bench transforms are (shoulder X, Y, Z in meters, flange pitch in radians).
# All limits, inertias, finger positions and control settings remain in the shared plant.
MOUNTS = [
    (-0.09, -0.08, 1.16, 0.0),
    (-0.09, -0.08, 1.16, -0.18),
    (-0.09, -0.08, 1.16, 0.18),
    (-0.09, -0.08, 1.20, -0.16),
    (-0.09, -0.08, 1.12, 0.16),
    (-0.12, -0.05, 1.18, 0.0),
    (-0.06, -0.06, 1.20, 0.0),
    (-0.12, -0.12, 1.20, 0.15),
    (-0.06, -0.11, 1.16, -0.15),
    (-0.06, -0.05, 1.12, 0.0),
    (-0.12, -0.04, 1.13, -0.16),
    (-0.10, -0.11, 1.20, -0.12),
]
DEVELOPMENT = [
    ("air_duct", 0, 2),
    ("a_pillar_trim", 1, 0),
    ("sill_trim", 2, 1),
    ("sill_trim", 1, 2),
    ("sill_trim", 0, 0),
]
PRIMARY_PARTS = ("air_duct", "a_pillar_trim", "sill_trim")


def commissioning_trials(path, seed_start):
    return [
        check(path, seed_start + i, i % 3, (i // 3) % 3, PRIMARY_PARTS[i // 9])
        for i in range(27)
    ]


def calibrate(directory):
    results = []
    for i, mount in enumerate(MOUNTS):
        path = directory / f"development_{i}.xml"
        bench_xml(path, *mount)
        trials = [
            check(path, 813100 + j, src, dst, part)
            for j, (part, src, dst) in enumerate(DEVELOPMENT)
        ]
        results.append(
            {
                "mount": list(mount),
                "passed": sum(t["passed"] for t in trials),
                "trials": trials,
            }
        )
    baseline = np.array(MOUNTS[0][:3])
    # First maximize development coverage. Ties favor the unrotated flange and
    # the smallest change to the measured three-axis mounting coordinates.
    selected = min(
        results,
        key=lambda r: (
            -r["passed"],
            abs(r["mount"][3]),
            np.linalg.norm(np.array(r["mount"][:3]) - baseline),
        ),
    )
    return selected["mount"], results


def evaluate():
    with TemporaryDirectory() as d:
        directory = Path(d)
        original_xml = directory / "baseline.xml"
        bench_xml(original_xml, *MOUNTS[0])
        baseline = commissioning_trials(original_xml, 69700)
        selected, development = calibrate(directory)
        path = directory / "held_out.xml"
        bench_xml(path, *selected)
        trials = commissioning_trials(path, 826400)
    report = {
        "workcell": "industrial",
        "platform": "Unitree H1-2 right-arm chain with a simulated Dex3 flange adapter, mounted on the same linear test carriage",
        "scope": "Checks a free-body lift, release and settled center within 50 mm on the industrial workcell. Whole-body H1 walking, physical commissioning time and full aperture-clearance qualification are separate tests.",
        "baseline": {
            "mount": MOUNTS[0],
            "seed_start": 69700,
            "passed": sum(t["passed"] for t in baseline),
            "attempted": 27,
            "trials": baseline,
        },
        "calibration": {
            "selection": "Most of five development transfers; ties favor least flange rotation, then smallest translation from the baseline mount.",
            "mount_order": [
                "shoulder_x_m",
                "shoulder_y_m",
                "shoulder_z_m",
                "flange_pitch_rad",
            ],
            "development_seed_start": 813100,
            "selected": selected,
            "candidates": development,
        },
        "held_out_seed_start": 826400,
        "passed": sum(x["passed"] for x in trials),
        "attempted": len(trials),
        "trials": trials,
    }
    out = Path(__file__).parent / "results" / "h1_arm_port.json"
    out.parent.mkdir(exist_ok=True)
    out.write_text(json.dumps(report, indent=2) + "\n")
    print(
        f"Baseline {report['baseline']['passed']}/27; held-out {report['passed']}/27; mount {selected}"
    )


if __name__ == "__main__":
    evaluate()
