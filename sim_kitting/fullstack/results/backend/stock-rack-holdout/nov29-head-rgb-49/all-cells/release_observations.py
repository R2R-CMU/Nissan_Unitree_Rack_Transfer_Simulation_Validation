"""Inspect the first depth-sensitive verification using two controllers on one sensor bus."""
from dataclasses import replace
import json
from pathlib import Path
import sys

import mujoco
import numpy as np
from sim_kitting.fullstack.nissan_parts import register_nissan_parts
from sim_kitting.fullstack.onboard_hatch_source import enable_source_pinch
from sim_kitting.fullstack.onboard_hatch_withdrawal import enable_hatch_withdrawal
from sim_kitting.fullstack.onboard_recovery import InspectionPolicy
from sim_kitting.fullstack.onboard_replay import camera_frame
from sim_kitting.fullstack.onboard_state import MotorSample
from sim_kitting.fullstack.onboard_top_empty import enable_top_inspection
from sim_kitting.fullstack.onboard_trials import HERE


def inspect(folder):
    register_nissan_parts()
    recipe = json.loads((folder / "work-order.json").read_text())
    exposures = {r["t"]: r for r in json.loads((folder / "sensors/exposures.json").read_text())}
    model = mujoco.MjModel.from_xml_path(str(folder / "robot-calibration.xml"))
    assert model.nq == model.nu + 7 and model.body(1).name == "pelvis"
    policies = {}
    records = {}
    for mode in ("head-rgbd", "head-rgb"):
        p = InspectionPolicy(model, tuple(recipe["orders"]), recipe["gait"], HERE / ".sonic-models", mode)
        enable_top_inspection(p)
        enable_hatch_withdrawal(p, enable_source_pinch(p))
        policies[mode] = p
        records[mode] = []
    with np.load(folder / "robot-bus.npz", allow_pickle=False) as tape:
        bus = {k:tape[k] for k in tape}
    worst = {k:0.0 for k in policies}
    for i, t in enumerate(bus["time"]):
        stamp = bus["head"][i]
        full = camera_frame(folder / "sensors", exposures[stamp]) if stamp >= 0 else None
        assert bus["wrist"][i] < 0
        sample = MotorSample(t, *(bus[k][i] for k in ("position", "velocity", "gyro", "acceleration")))
        for mode, p in policies.items():
            frames = {"head": full if mode == "head-rgbd" else replace(full, depth=None)} if full is not None else {}
            before = p.phase
            command = p.update(sample, frames)
            err = max(float(np.max(np.abs(arr - bus[key][i]))) for arr,key in
                      [(command,"command"), (p.kp,"kp"), (p.kd,"kd")])
            worst[mode] = max(worst[mode],err)
            if mode == "head-rgbd":
                assert p.phase == bus["phase"][i] and p.status == bus["status"][i]
            if before in ("withdraw", "verify_placement") and (full is not None or before != p.phase):
                records[mode].append(dict(seconds=float(t), exposure_s=float(stamp) if full else None,
                    phase=p.phase, release_samples=len(p.release_samples), stable=bool(p._placement_stable()),
                    largest_step_over_last_three_mm=(round(float(np.max(np.linalg.norm(
                        np.diff(p.release_samples[-3:],axis=0),axis=1)))*1000,2) if len(p.release_samples)>=3 else None),
                    method=p.vision.last_part_method, most_recent_accepted_s=(
                        float(p.last_release_fix) if np.isfinite(p.last_release_fix) else None)))
    assert max(worst.values()) == 0
    return {"source_run":folder.name,"frame_and_motor_provenance":"Original head pixels and encoder/IMU packets, verified pixel hashes. Only depth removed from the second controller. No physical state provided.",
            "identical_motor_gains_and_targets":True,"max_command_delta":worst,"release_observations":records}


if __name__ == "__main__":
    folder=Path(sys.argv[1])
    study=Path(__file__).resolve().parent
    (study/"D08-depth-at-release.json").write_text(json.dumps(inspect(folder),indent=2)+"\n")
