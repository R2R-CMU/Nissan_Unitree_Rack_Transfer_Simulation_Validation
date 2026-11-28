"""Fit a bounded three-finger grasp posture from an observed human grasp."""

import argparse
import json
from pathlib import Path

import cv2
import numpy as np

from .compile_video import digest
from .hand_tracking.mp_handpose import MPHandPose
from .hand_tracking.mp_palmdet import MPPalmDet

MODELS = Path(__file__).parent / "hand_tracking"
KINDS = {"thumb": (1, 2, 3, 4), "index": (5, 6, 7, 8), "middle": (9, 10, 11, 12)}


def finger_bend(joints, chain):
    """Sum the two interphalangeal bend angles using local 3D landmarks."""
    seg = np.diff(joints[list(chain)], axis=0)
    direction = seg / np.maximum(np.linalg.norm(seg, axis=1, keepdims=True), 1e-8)
    return float(
        np.arccos(np.clip((direction[:-1] * direction[1:]).sum(axis=1), -1, 1)).sum()
    )


def fit(video, start, end):
    if not 0 <= start < end:
        raise ValueError("Use a positive, completely visible grasp interval")
    palm = MPPalmDet(
        str(MODELS / "palm_detection_mediapipe_2023feb.onnx"), scoreThreshold=0.5
    )
    pose = MPHandPose(
        str(MODELS / "handpose_estimation_mediapipe_2023feb.onnx"), confThreshold=0.8
    )
    v = cv2.VideoCapture(str(video))
    readings = {k: [] for k in KINDS}
    observed = 0
    try:
        fps = v.get(cv2.CAP_PROP_FPS)
        n = int(v.get(cv2.CAP_PROP_FRAME_COUNT))
        if not v.isOpened() or fps <= 0 or end > n / fps:
            raise ValueError("Grasp interval is outside the clip")
        v.set(cv2.CAP_PROP_POS_FRAMES, int(start * fps))
        for _ in range(int(end * fps) - int(start * fps)):
            ok, frame = v.read()
            if not ok:
                break
            scale = min(1.0, 640 / frame.shape[1])
            frame = cv2.resize(
                frame, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA
            )
            hands = [pose.infer(frame, p) for p in palm.infer(frame)]
            right = [h for h in hands if h is not None and h[-2] > 0.68]
            if len(right) != 1:
                continue
            xyz = right[0][67:130].reshape(21, 3)
            for digit, chain in KINDS.items():
                readings[digit].append(finger_bend(xyz, chain))
            observed += 1
    finally:
        v.release()
    if observed < 5 or observed < 0.35 * (end - start) * fps:
        raise ValueError(
            "Too few confident right-hand observations to teach this grasp"
        )
    # Center the observed three-finger posture on the cell's verified closure.
    # A human cup grip and a Dex3 trim grip have different joint ranges;
    # retain relative digit curl within the fixture's commissioning limits.
    radians = {k: float(np.median(a)) for k, a in readings.items()}
    center = float(np.mean(list(radians.values())))
    scales = {
        k: round(float(np.clip(1 + 0.20 * (a - center), 0.82, 1.15)), 6)
        for k, a in radians.items()
    }
    return {
        "method": "human_digit_curl_v1",
        "source_sha256": digest(video),
        "grasp_window_s": [start, end],
        "right_hand_frames": observed,
        "human_bend_radians": radians,
        "closure_scale": scales,
        "part_training_episodes": {"human_video": 1, "teleoperation": 0},
        "scope": "Relative digit flexion only. The existing code policy controls the arm, confirms contact and chooses the rack slot.",
    }


def apply_to(sim, profile):
    if sim.status != "ready" or profile.get("method") != "human_digit_curl_v1":
        raise ValueError("Apply a taught grasp to a fresh order")
    scales = profile["closure_scale"]
    if set(scales) != set(KINDS) or any(
        not 0.82 <= float(v) <= 1.15 for v in scales.values()
    ):
        raise ValueError("Closure scales are outside the commissioned limits")
    adjusted = sim._finger_shut.copy()
    for i, name in enumerate(sim.fingers):
        digit = name.removeprefix("right_hand_").split("_")[0]
        joint = sim.model.joint(name)
        adjusted[i] = np.clip(adjusted[i] * scales[digit], *joint.range)
    sim._finger_shut = adjusted
    sim.event(
        "grasp_profile_loaded",
        method=profile["method"],
        closure_scale=scales,
        source_sha256=profile["source_sha256"],
    )


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("video", type=Path)
    p.add_argument(
        "--window", type=float, nargs=2, required=True, metavar=("START_S", "END_S")
    )
    p.add_argument("--out", type=Path, required=True)
    args = p.parse_args()
    profile = fit(args.video, *args.window)
    args.out.write_text(json.dumps(profile, indent=2) + "\n")
    print(profile["right_hand_frames"], "visible frames", profile["closure_scale"])


if __name__ == "__main__":
    main()
