"""Local software checks. No simulation scores are inferred from these tests."""

import argparse
import json
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np

from .grasp_bench import digest
from .grasp_ingest import check_inertia, validate_mesh
from .grasps import rank


def _expect_error(func, *args):
    try:
        func(*args)
    except ValueError:
        return
    raise AssertionError(f"Rejection expected from {func.__name__}")


def check_interfaces():
    import trimesh

    accepted = np.eye(4)
    accepted[0, 3] = 0.033
    best = {
        "id": "test",
        "T_part_hand": accepted.tolist(),
        "cluster": [0, 1],
        "quality": 1.25,
        "validated": False,
        "sampled_rack_lower_mm": 3.0,
    }
    other = {**best, "id": "other", "cluster": [0, 0], "quality": 1.0}
    bank = {"candidates": [other, best]}
    estimated = np.array(
        [
            [0.0, -1.0, 0.0, 0.3],
            [1.0, 0.0, 0.0, 0.0],
            [0.0, 0.0, 1.0, 1.0],
            [0.0, 0.0, 0.0, 1.0],
        ]
    )
    chosen = rank(bank, estimated)
    assert chosen[0]["id"] == "test"
    assert np.allclose(np.array(chosen[0]["T_world_hand"])[:3, 3], [0.3, 0.033, 1.0])
    assert not rank(bank, estimated, validated_only=True)
    assert not rank(bank, estimated, clearance_mm=4.0)
    assert rank(bank, estimated, previous_clusters=[[0, 1]])[0]["id"] == "other"
    assert (
        rank(bank, estimated, feasible=lambda c: c["id"] == "other")[0]["id"] == "other"
    )
    _expect_error(rank, bank, np.eye(3))
    _expect_error(rank, bank, np.diag([-1, 1, 1, 1]))
    _expect_error(rank, bank, np.full((4, 4), np.nan))
    _expect_error(check_inertia, np.diag([0.1, 0.1, 0.5]))
    _expect_error(check_inertia, np.full((3, 3), np.nan))
    spec = {
        "units": "m",
        "mass_kg": 0.4,
        "mass_bounds_kg": [0.36, 0.44],
        "material": "synthetic",
        "payload_limit_kg": 2.0,
        "friction": 0.5,
    }
    with TemporaryDirectory() as tmp:
        path = Path(tmp) / "part.stl"
        mesh = trimesh.creation.box([0.18, 0.05, 0.02])
        mesh.export(path)
        solid = validate_mesh(path, spec)
        assert abs(solid.mass - 0.4) < 1e-6
        for change in [
            {"units": "mm"},
            {"mass_bounds_kg": [0.5, 0.7]},
            {"payload_limit_kg": 0.38},
            {"friction": -1},
            {"material": ""},
        ]:
            _expect_error(validate_mesh, path, {**spec, **change})
        mesh.invert()
        mesh.export(path)
        _expect_error(validate_mesh, path, spec)
        mesh.update_faces(np.arange(len(mesh.faces) - 1))
        mesh.export(path)
        _expect_error(validate_mesh, path, spec)
    print(
        "PASS frame composition, filters, inertia, metric mesh, mass bounds, payload, material, winding and holes"
    )


def check_library(path):
    from .grasp_bench import NAMES

    data = json.loads(path.read_text())
    report = json.loads(path.with_name(path.stem + "_trials.json").read_text())
    assert data["artifact_key"] == report["key"]
    assert data["screened"] + sum(data["reasons"].values()) == data["count"]
    assert (
        len(report["rejected"]) + data["closure_survivors"] == data["closure_commands"]
    )
    assert len(report["commands"]) == data["bench_budget"]
    assert not rank(data, np.eye(4), validated_only=True)
    assert not data["transport_qualified"]
    assert len({c["id"] for c in data["candidates"]}) == len(data["candidates"])
    for c in data["candidates"]:
        assert set(c["open"]) == set(c["close"]) == set(NAMES)
        assert c["sampled_digit_lower_mm"] >= 0 and c["sampled_rack_lower_mm"] >= 0
        assert max(j["skin_error_mm"] for j in c["contacts"]) <= 3.0
        assert "thumb" in [j["digit"] for j in c["contacts"]]
        probes = [r for r in report["tests"] if r["id"] == c["id"]]
        assert {
            r["profile"] for r in probes if r["case"] == "short" and r["passed"]
        } == {"parts", "fine"}
        full = {r["profile"] for r in probes if r["case"] == "nominal" and r["passed"]}
        assert c["bench_full"] == (full == {"parts", "fine"})
        assert all(
            r["rack_support_fraction"] == 0
            for r in probes
            if r["case"] == "nominal" and r["passed"]
        )
        assert not c["validated"]
    print(
        f"PASS {path.stem} {len(data['candidates'])} short-draw commands, zero transfer approvals. {digest(path)[:12]}"
    )


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folders", nargs="*", type=Path)
    args = parser.parse_args()
    check_interfaces()
    for folder in args.folders:
        files = sorted(folder.glob("*_trials.json"))
        if not files:
            raise FileNotFoundError(f"No trials in {folder}")
        for f in files:
            check_library(folder / (f.name.removesuffix("_trials.json") + ".json"))
