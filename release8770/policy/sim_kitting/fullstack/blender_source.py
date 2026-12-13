"""Index the physical run, clearance evidence and actual device behind a published film."""

import argparse
import json
import os
import xml.etree.ElementTree as ET
from hashlib import sha256
from pathlib import Path


def digest(path):
    with path.open("rb") as file:
        return sha256(file.read()).hexdigest()


def source_index(folder, movie, output):
    folder, movie, output = map(Path, (folder, movie, output))
    manifest = json.loads(movie.with_suffix(".render.json").read_text())
    summary = json.loads((folder / "summary.json").read_text())
    scene = folder / "scene.xml"
    trace = folder / "trajectory.npz"
    if (
        digest(scene) != manifest["scene_sha256"]
        or digest(trace) != manifest["trajectory_sha256"]
    ):
        raise ValueError("The recording hashes differ from the supplied physics run.")
    runtime = manifest["render_runtime"]
    if runtime["type"] not in ("OPTIX", "CUDA", "EGL") or not any(
        "RTX 5090" in d["name"] for d in runtime["enabled_devices"]
    ):
        raise ValueError("The published compact replay requires the RTX 5090.")
    clearance = next(
        (
            p
            for p in (folder / "self-clearance.json", folder / "clearance.json")
            if p.is_file()
        ),
        None,
    )
    report = json.loads(clearance.read_text()) if clearance else None
    groups = report["pair_groups"] if report else {}
    worst = (
        min(groups, key=lambda k: groups[k]["minimum_signed_distance_m"])
        if groups
        else None
    )
    # The exact scene file is auditable even if an early summary omitted its settings.
    root = ET.parse(scene)
    geom = root.findall(".//body[@name='torso_link']/geom")
    torso_mask = any(int(g.get("contype", "1")) & 32 for g in geom)
    hand_audit = summary.get("hand_stock_contact_audit") or {}
    evidence = {
        "film": movie.name,
        "file_sha256": digest(movie),
        "scene": os.path.relpath(scene, output.parent),
        "scene_sha256": digest(scene),
        "trajectory": os.path.relpath(trace, output.parent),
        "trajectory_sha256": digest(trace),
        "summary": os.path.relpath(folder / "summary.json", output.parent),
        "order_size": summary["orders_requested"],
        "slots_filled": summary["correctly_occupied_targets"],
        "terminal_phase": summary["final_phase"],
        "excerpt_sim_seconds": manifest["sampled_sim_time"],
        "full_sim_seconds": summary["t"],
        "physics": summary.get("physics", {}).get("backend"),
        "physics_device": summary.get("physics", {}).get("device_name"),
        "locomotion": summary.get("controller", {}).get("gait"),
        "renderer": manifest["renderer"],
        "render_runtime": runtime,
        "physical_arm_torso_mask": torso_mask,
        "sampled_clearance": None
        if not worst
        else {
            "report": os.path.relpath(clearance, output.parent),
            "sha256": digest(clearance),
            "worst_pair": worst,
            **groups[worst],
            "total_related_pair_overlaps": sum(
                v["overlap_samples"] for v in groups.values()
            ),
        },
        "left_hand_contacts_with_stock": sum(hand_audit.get("left_by_unit", []))
        if hand_audit
        else None,
        "actual_rack_contacts": [
            {"unit": row["unit_id"], "pairs": row.get("robot_fixture_contacts", [])}
            for row in summary.get("transfers", [])
        ],
    }
    temp = output.with_suffix(".json.partial")
    temp.write_text(json.dumps(evidence, indent=2) + "\n")
    temp.replace(output)
    return evidence


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    for arg in ("run", "film", "output"):
        parser.add_argument("--" + arg, type=Path, required=True)
    a = parser.parse_args()
    source_index(a.run, a.film, a.output)
