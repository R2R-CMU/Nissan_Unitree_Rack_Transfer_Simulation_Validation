"""Measure whether selected skin points have direct support in the unrepaired scan.

Offline metrology only. Never stream scan geometry to a policy or publish the scan.
"""

import argparse
import json
from pathlib import Path

import numpy as np
from scipy.spatial import cKDTree
from trimesh.triangles import closest_point

from .grasp_bench import digest


def audit(root, library):
    data = json.loads(library.read_text())
    pid = data["part_id"]
    if data.get("holdout"):
        raise ValueError("Synthetic CAD is not physical scan evidence")
    d = root / "parts" / pid
    meta = json.loads((d / "properties.json").read_text())
    if data["mesh_sha256"] != digest(d / "visual.stl"):
        raise ValueError("Wrong CAD revision")
    source = meta["source_scan"]
    path = root / "inputs" / "scans" / source["source"]
    if digest(path) != source["sha256"]:
        raise ValueError("Source hash mismatch")
    v = np.fromfile(
        path, offset=84, dtype=[("n", "<f4", (3,)), ("v", "<f4", (3, 3)), ("a", "<u2")]
    )
    matrix = np.array(meta["source_mm_to_body_m"])
    triangles = v["v"] @ matrix[:3, :3].T + matrix[:3, 3]
    centers = triangles.mean(axis=1)
    tree = cKDTree(centers)
    radius = np.max(np.linalg.norm(triangles - centers[:, None, :], axis=2))
    out = []
    for c in data["candidates"]:
        gaps = {}
        for h in c["contacts"]:
            point = np.array(h["skin_point_m"])
            distance, _ = tree.query(point)
            idx = tree.query_ball_point(point, distance + radius + 1e-9)
            closest = closest_point(
                triangles[idx], np.broadcast_to(point, (len(idx), 3))
            )
            gaps[h["digit"]] = round(
                float(np.min(np.linalg.norm(closest - point, axis=1))) * 1000, 4
            )
        out.append(
            {"id": c["id"], "scan_gap_mm": gaps, "over_2mm": max(gaps.values()) > 2}
        )
    return {
        "part_id": pid,
        "library": digest(library),
        "scan": source["sha256"],
        "review": out,
        "meaning": "Distance from each proposed skin point to the nearest original scan triangle. This detects unsupported surfaces, not contact strength, orientation or actual load capacity.",
    }


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("root", type=Path)
    p.add_argument("output", type=Path)
    p.add_argument("banks", nargs="+", type=Path)
    a = p.parse_args()
    if a.output.resolve().is_relative_to(a.root.resolve()):
        p.error("Choose a private path outside the release")
    rows = [audit(a.root, path) for path in a.banks]
    for row in rows:
        print(row["part_id"], [(x["id"], x["scan_gap_mm"]) for x in row["review"][:3]])
    with a.output.open("x") as f:
        json.dump(rows, f, indent=2)
