"""Compare a recorded G1 docking camera in MuJoCo and in its Cycles replay."""

import argparse
import json
from hashlib import sha256
from pathlib import Path

import cv2
import mujoco
import numpy as np
from PIL import Image, ImageDraw, ImageFont

from .blender_model import recorded_model


def verify(scene_path, trace_path, blender_frame, output):
    provenance = json.loads(
        blender_frame.with_name(blender_frame.name + ".render.json").read_text()
    )
    if provenance["camera"] != "dock_rgb" or provenance["frames"] != 1:
        raise ValueError("The comparison needs one Blender dock_rgb still.")
    for path, field in (
        (scene_path, "scene_sha256"),
        (trace_path, "trajectory_sha256"),
    ):
        if sha256(path.read_bytes()).hexdigest() != provenance[field]:
            raise ValueError("Camera comparison inputs come from different runs.")
    bgr = cv2.imread(str(blender_frame))
    if bgr is None:
        raise ValueError("Blender still is unreadable.")
    rgb_b = cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)
    h, w = rgb_b.shape[:2]
    model = recorded_model(scene_path)
    data = mujoco.MjData(model)
    with np.load(trace_path, allow_pickle=False) as trace:
        data.qpos[:] = trace["qpos"][provenance["sampled_indices"][0]]
    mujoco.mj_forward(model, data)
    with mujoco.Renderer(model, height=h, width=w) as renderer:
        renderer.update_scene(data, camera="dock_rgb")
        rgb_a = renderer.render()
    tag_family = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
    detector = cv2.aruco.ArucoDetector(tag_family)
    observations = []
    for rgb in (rgb_a, rgb_b):
        corners, ids, _ = detector.detectMarkers(cv2.cvtColor(rgb, cv2.COLOR_RGB2GRAY))
        observations.append(
            {int(i[0]): c[0] for i, c in zip(ids, corners)} if ids is not None else {}
        )
    if not observations[0] or set(observations[0]) != set(observations[1]):
        raise ValueError(
            f"Visible IDs differ: {set(observations[0])} and {set(observations[1])}."
        )
    offsets = np.concatenate(
        [
            np.linalg.norm(c - observations[1][tag], axis=1)
            for tag, c in observations[0].items()
        ]
    )
    if offsets.max() > 3:
        raise ValueError(f"Mark corners differ by {offsets.max():.2f} px.")
    evidence = {
        "scene_sha256": provenance["scene_sha256"],
        "trajectory_sha256": provenance["trajectory_sha256"],
        "simulation_time_s": provenance["sampled_sim_time"][0],
        "camera": "dock_rgb",
        "view_size_px": [w, h],
        "tag_ids": sorted(observations[0]),
        "observed_corners": int(offsets.size),
        "max_corner_difference_px": float(offsets.max()),
        "median_corner_difference_px": float(np.median(offsets)),
    }
    pw, ph = w, h
    pair = Image.new("RGB", (2 * pw + 4, ph + 98), (23, 29, 32))
    draw = ImageDraw.Draw(pair)
    font_path = Path("/System/Library/Fonts/HelveticaNeue.ttc")

    def font(size):
        return (
            ImageFont.truetype(str(font_path), size)
            if font_path.is_file()
            else ImageFont.load_default(size=size)
        )

    for i, (rgb, name) in enumerate(
        ((rgb_a, "MuJoCo sensor image"), (rgb_b, "Blender Cycles replay"))
    ):
        canvas = Image.fromarray(rgb.copy())
        ink = ImageDraw.Draw(canvas)
        for points in observations[i].values():
            ring = [(round(x), round(y)) for x, y in points]
            ink.line([*ring, ring[0]], fill=(68, 238, 195), width=3)
        x = i * (pw + 4)
        pair.paste(canvas, (x, 0))
        draw.text((x + 17, ph + 13), name, font=font(28), fill=(238, 244, 243))
    note = (
        f"Same G1 docking camera at {evidence['simulation_time_s']:.2f} s"
        f"    /    AprilTags {', '.join(map(str, evidence['tag_ids']))}"
        f"    /    Largest corner shift {offsets.max():.1f} px"
    )
    draw.text((17, ph + 60), note, font=font(19), fill=(149, 196, 192))
    output.parent.mkdir(parents=True, exist_ok=True)
    pair.save(output, quality=94)
    output.with_suffix(".json").write_text(json.dumps(evidence, indent=2) + "\n")
    print(json.dumps(evidence))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scene", type=Path, required=True)
    parser.add_argument("--trace", type=Path, required=True)
    parser.add_argument("--blender-frame", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    verify(args.scene, args.trace, args.blender_frame, args.output)
