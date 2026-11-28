"""Export synchronized factory views and the G1 optical camera at true simulation time."""

import argparse
from contextlib import ExitStack
import json
import os
from pathlib import Path
import subprocess
import sys
import time

os.environ.setdefault("MUJOCO_GL", "egl")
from .blender_live import CameraRig, LIVE_VIEWS
from .blender_model import recorded_model
from .blender_replay import (
    checksum,
    present_frame,
    run_hardware,
    StockMoves,
    clearance_status,
)
import imageio_ffmpeg
import mujoco
import numpy as np
from PIL import Image, ImageOps, ImageDraw


from .blender_priority import interactive_checkpoint


def load(folder, fps, model=None):
    source = folder / "trajectory.npz"
    before = checksum(source)
    if model is None:
        model = recorded_model(folder / "scene.xml")
    with np.load(source, allow_pickle=False) as tr:
        t = tr["time"].reshape(-1)
        q = tr["qpos"]
        phases = tr["phase"].astype(str).reshape(-1)
        d = mujoco.MjData(model)
        d.qpos[:] = q[0]
        mujoco.mj_kinematics(model, d)
        stock = StockMoves.from_trace(model, d, tr)
    if len(t) < 2 or q.shape != (len(t), model.nq) or np.any(np.diff(t) < 0):
        raise ValueError("Invalid physics trace chronology or geometry")
    summary = json.loads((folder / "summary.json").read_text())
    if abs(float(summary.get("t", t[-1])) - t[-1]) > 0.1:
        raise ValueError("The trace ends before or after its terminal summary.")
    if checksum(source) != before:
        raise RuntimeError("Trajectory was edited during export")
    summary["clearance"] = clearance_status(model, folder)
    n = max(2, round(float(t[-1] - t[0]) * fps))
    target = t[0] + np.arange(n) / fps
    target[-1] = t[-1]
    right = np.searchsorted(t, target).clip(0, len(t) - 1)
    left = (right - 1).clip(0, len(t) - 1)
    ids = np.where(abs(t[left] - target) < abs(t[right] - target), left, right)
    ids = np.searchsorted(t, t[ids], side="right") - 1
    return model, q, t, phases, stock, summary, ids, before


def movie(folder, name, fps, width, height, stack):
    path = folder / (name + ".mp4")
    sink = imageio_ffmpeg.write_frames(
        str(path),
        (width, height),
        fps=fps,
        codec="libx264",
        pix_fmt_in="rgb24",
        pix_fmt_out="yuv420p",
        macro_block_size=1,
        quality=None,
        output_params=[
            "-threads",
            "2",
            "-preset",
            "veryfast",
            "-crf",
            "17",
            "-movflags",
            "+faststart",
        ],
    )
    sink.send(None)
    stack.callback(sink.close)
    return sink


def optical(a, tmp):
    wait_for_operator = interactive_checkpoint(a.yield_to_live)
    wait_for_operator()
    import cv2
    from OpenGL import GL

    model, q, t, phases, stock, summary, ids, _ = load(a.folder, a.fps)
    index = a.folder / "eye" / "frames.jsonl"
    records = (
        [json.loads(line) for line in index.read_text().splitlines() if line.strip()]
        if index.is_file()
        else []
    )
    capture_rejected = None
    if records and not (
        (index.parent / "stock-visible.json").is_file()
        or all(r.get("stock_visible") is True for r in records)
    ):
        capture_rejected = "The prior docking renderer omitted physical stock on geometry group 3; reconstructed with stock visible."
        records = []
    unique_images = set()
    tag_sets = []
    last = None
    previous = None
    device = None
    if records:
        stamps = np.array([float(r["t"]) for r in records])
        if np.any(np.diff(stamps) < 0):
            raise ValueError("Recorded optical frames are out of order")
        mode = "Captured onboard RGB with original AprilTag detections"
        renderer = None
    else:
        mode = "Regenerated from recorded qpos through the original dock_rgb MuJoCo camera; AprilTags decoded afresh"
        d = mujoco.MjData(model)
        from .head_camera import sensor_scene_options

        options = sensor_scene_options()
        renderer = mujoco.Renderer(model, height=360, width=480)
        # Read vendor and device from the actual MuJoCo OpenGL context.
        renderer._gl_context.make_current()
        device = GL.glGetString(GL.GL_RENDERER).decode()
        vendor = GL.glGetString(GL.GL_VENDOR).decode()
        if a.device.lower() not in device.lower() or "NVIDIA" not in vendor:
            raise RuntimeError(
                f"Expected {a.device} optical render; opened {device} from {vendor}"
            )
        par = cv2.aruco.DetectorParameters()
        par.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        detector = cv2.aruco.ArucoDetector(
            cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11), par
        )
    height = (a.height + max(55, round(a.width * 0.065))) // 2 * 2
    try:
        with ExitStack() as stack:
            sink = movie(tmp, "eye", a.fps, a.width, height, stack)
            for j, i in enumerate(ids):
                wait_for_operator()
                stamp = float(t[i])
                if records:
                    k = int(np.searchsorted(stamps, stamp + 0.000001, side="right") - 1)
                    if k != previous:
                        if k >= 0:
                            record = records[k]
                            p = (index.parent / record["file"]).resolve()
                            if p.parent != index.parent.resolve():
                                raise ValueError("Invalid optical capture path")
                            with Image.open(p) as image:
                                rgb = image.convert("RGB")
                            tags = sorted(map(int, record.get("tags", [])))
                            unique_images.add(k)
                        else:
                            rgb = Image.new("RGB", (480, 360), (24, 29, 32))
                            ImageDraw.Draw(rgb).text(
                                (24, 165),
                                "Waiting for the first onboard frame",
                                fill="white",
                            )
                            tags = []
                        previous = k
                else:
                    d.qpos[:] = q[i]
                    # Reconstruct camera, light and geometry poses from the recorded state.
                    mujoco.mj_kinematics(model, d)
                    mujoco.mj_comPos(model, d)
                    mujoco.mj_camlight(model, d)
                    renderer.update_scene(d, camera="dock_rgb", scene_option=options)
                    raw = renderer.render()
                    bgr = cv2.cvtColor(raw, cv2.COLOR_RGB2BGR)
                    corners, markers, _ = detector.detectMarkers(bgr)
                    tags = [] if markers is None else sorted(map(int, markers.ravel()))
                    if markers is not None:
                        cv2.aruco.drawDetectedMarkers(
                            bgr, corners, markers, (60, 230, 146)
                        )
                    rgb = Image.fromarray(cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB))
                if tags != last:
                    tag_sets.append({"frame": j, "t": stamp, "ids": tags})
                    last = tags
                frame = ImageOps.pad(rgb, (a.width, a.height), color=(22, 26, 29))
                label = stock.caption(i, summary.get("orders", ())) if stock else None
                canvas = present_frame(
                    frame, phases[i], stamp, 1, float(t[-1]), summary, label
                )
                sink.send(canvas.tobytes())
    finally:
        if renderer is not None:
            renderer.close()
    (tmp / "optical.json").write_text(
        json.dumps(
            {
                "source": mode,
                "replaced_capture": capture_rejected,
                "sensor": "dock_rgb",
                "stock_visible": True,
                "sensor_size": [480, 360],
                "device": device,
                "time_alignment": "last original camera sample at or before movie time"
                if records
                else "same qpos index as factory views",
                "capture_index_sha256": checksum(index) if records else None,
                "original_frames": len(records),
                "original_frames_displayed": len(unique_images),
                "tag_changes": tag_sets,
            },
            indent=2,
        )
    )


def export(a, scene_cache=None):
    from tempfile import TemporaryDirectory
    import shutil

    begin = time.perf_counter()
    wait_for_operator = interactive_checkpoint(a.yield_to_live)
    wait_for_operator()
    scene_hash = checksum(a.folder / "scene.xml")
    cache_key = (scene_hash, a.width, a.height, a.device)
    rig = None
    if scene_cache is not None:
        if scene_cache.get("key") == cache_key:
            rig = scene_cache["rig"]
        elif "rig" in scene_cache:
            import atexit
            previous = scene_cache.pop("rig")
            previous.close()
            atexit.unregister(previous.close)
            previous.viewport.ctx.release()
            del previous
    reused_scene = rig is not None
    model, q, t, phases, stock, summary, ids, digest = load(a.folder, a.fps, rig.model if rig else None)
    selected = tuple(dict.fromkeys(a.views.split(",")))
    if not selected or any(v not in (*LIVE_VIEWS, "eye") for v in selected):
        raise ValueError("Unknown recording camera")
    a.output_dir.mkdir(parents=True, exist_ok=True)
    with TemporaryDirectory(dir=a.output_dir, prefix=".r2r-recording-") as temp:
        tmp = Path(temp)
        eye = (
            None
            if "eye" not in selected
            else subprocess.Popen(
                [
                    sys.executable,
                    "-m",
                    __name__
                    if __name__ != "__main__"
                    else "sim_kitting.fullstack.blender_recording",
                    str(a.folder),
                    "--output-dir",
                    str(a.output_dir),
                    "--prefix",
                    a.prefix,
                    "--width",
                    str(a.width),
                    "--height",
                    str(a.height),
                    "--fps",
                    str(a.fps),
                    "--device",
                    a.device,
                    *(["--yield-to-live"] if a.yield_to_live else []),
                    "--eye-worker",
                    str(tmp),
                ]
            )
        )
        try:
            if rig is None:
                rig = CameraRig(a.folder, a.device, a.width, a.height, model=model)
                if scene_cache is not None:
                    scene_cache.update(key=cache_key, rig=rig)
            height = (a.height + max(55, round(a.width * 0.065))) // 2 * 2
            phase_changes = []
            with ExitStack() as stack:
                sinks = {
                    name: movie(tmp, name, a.fps, a.width, height, stack)
                    for name in selected
                    if name != "eye"
                }
                factory_views = tuple(name for name in sinks if name != "head")
                for j, i in enumerate(ids):
                    wait_for_operator()
                    stamp = float(t[i])
                    phase = phases[i]
                    rig.pose(q[i], str(stock.names[i]) if stock else "part")
                    label = (
                        stock.caption(i, summary.get("orders", ())) if stock else None
                    )
                    canvas = None
                    # The time, phase and work order are identical in every view.
                    camera_badge = label and summary["clearance"].get("arm_torso_contact_masks_enabled") is False
                    images = rig.factory_images(factory_views) if factory_views else {}
                    for name, sink in sinks.items():
                        frame = rig.image("head") if name == "head" else images[name]
                        if canvas is None or camera_badge:
                            canvas = present_frame(frame, phase, stamp, 1, float(t[-1]), summary, label)
                        else:
                            canvas.paste(frame, (0, 0))
                        sink.send(canvas.tobytes())
                    if (
                        j == 0
                        or phase != phases[ids[j - 1]]
                        or (
                            stock
                            and stock.order_index[i] != stock.order_index[ids[j - 1]]
                        )
                    ):
                        phase_changes.append(
                            {
                                "frame": j,
                                "time": stamp,
                                "phase": phase,
                                **(stock.move(i) if stock else {}),
                            }
                        )
                    if j % 250 == 0:
                        print(f"{j + 1}/{len(ids)} frames per camera", flush=True)
            if eye is not None and eye.wait() != 0:
                raise RuntimeError("Onboard optical export failed")
        finally:
            if eye is not None and eye.poll() is None:
                eye.terminate()
                eye.wait()
        ffprobe = shutil.which("ffprobe")
        optical_info = json.loads((tmp / "optical.json").read_text()) if eye else None
        common = {
            "finite_marker_planes": True,
            "workpiece_tag_textures": True,
            "controller_confirmation_counter": True,
            "reused_identical_scene": reused_scene,
            "scene_sha256": scene_hash,
            "trajectory_sha256": digest,
            "trace_file": "trajectory.npz",
            "physics_backend": run_hardware(summary)[0],
            "locomotion": run_hardware(summary)[1],
            "sampled_sim_time": [float(t[ids[0]]), float(t[ids[-1]])],
            "source_state_count": len(t),
            "frames": len(ids),
            "frame_rate": a.fps,
            "playback_speed": 1,
            "encoded_seconds": len(ids) / a.fps,
            "resolution": [a.width, height],
            "phase_changes": phase_changes,
            "placed_at_end_of_run": summary.get("completed", int(bool(summary.get("success")))),
            "occupied_by_assigned_part": summary.get("correctly_occupied_targets"),
            "plan_size": summary.get("orders_requested"),
            "final_phase": summary["final_phase"],
            "terminal_record": True,
            "clearance": summary["clearance"],
        }
        videos = {}
        for v in selected:
            movie_file = tmp / f"{v}.mp4"
            name = f"{a.prefix}-{v}"
            if ffprobe:
                probe = json.loads(
                    subprocess.check_output(
                        [
                            ffprobe,
                            "-v",
                            "error",
                            "-select_streams",
                            "v:0",
                            "-show_entries",
                            "stream=codec_name,nb_frames,avg_frame_rate,duration",
                            "-of",
                            "json",
                            str(movie_file),
                        ]
                    )
                )["streams"][0]
                if (
                    int(probe["nb_frames"]) != len(ids)
                    or abs(float(probe["duration"]) - len(ids) / a.fps) > 0.001
                ):
                    raise RuntimeError(f"{v} video length differs from shared timeline")
            videos[v] = {
                "file": name + ".mp4",
                "sha256": checksum(movie_file),
                "bytes": movie_file.stat().st_size,
                "frames": len(ids),
                "duration_s": len(ids) / a.fps,
                "renderer": rig.render_name(v)
                if v != "eye"
                else optical_info["source"],
            }
            if v == "eye":
                videos[v]["optical"] = optical_info
            elif v == "head":
                videos[v]["optical"] = {
                    "source": "Regenerated from the physical G1 D435 rigid mount and original qpos",
                    "sensor": "g1_head_rgb",
                    "parent_body": "torso_link",
                    "sensor_size": [640, 360],
                    "vertical_fov_deg": 42.0,
                    "overlay": "none",
                }
            elif v == "grip":
                videos[v]["mount"] = (
                    "Tracking actual independent workpiece and right fingertips, through release"
                )
            elif v == "robot":
                videos[v]["mount"] = (
                    "Third-person chase, offset in the measured pelvis heading and height"
                )
            side = {
                **common,
                "camera": v,
                "renderer": videos[v]["renderer"],
                "render_runtime": rig.viewport.runtime,
                "sampled_indices": ids.tolist(),
            }
            (tmp / (name + ".render.json")).write_text(
                json.dumps(side, indent=2) + "\n"
            )
        previous = {}
        manifest_path = a.output_dir / (a.prefix + "-views.json")
        if manifest_path.exists():
            earlier = json.loads(manifest_path.read_text())
            if (
                earlier.get("trajectory_sha256") == digest
                and earlier.get("frames") == len(ids)
                and earlier.get("resolution") == common["resolution"]
            ):
                previous = earlier["views"]
        manifest = {
            **common,
            "views": {**previous, **videos},
            "render_runtime": rig.viewport.runtime,
            "sampled_indices": ids.tolist(),
            "render_wall_seconds": round(time.perf_counter() - begin, 2),
        }
        for v in videos:
            name = f"{a.prefix}-{v}"
            os.replace(tmp / f"{v}.mp4", a.output_dir / (name + ".mp4"))
            os.replace(
                tmp / (name + ".render.json"), a.output_dir / (name + ".render.json")
            )
        (tmp / "manifest.json").write_text(json.dumps(manifest, indent=2) + "\n")
        os.replace(tmp / "manifest.json", a.output_dir / (a.prefix + "-views.json"))
        print(
            json.dumps(
                {
                    "views": list(videos),
                    "seconds": common["encoded_seconds"],
                    "frames_per_view": len(ids),
                    "wall_seconds": manifest["render_wall_seconds"],
                    "terminal": common["final_phase"],
                }
            ),
            flush=True,
        )


def arguments(argv=None):
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("folder", type=Path)
    p.add_argument("--output-dir", type=Path, required=True)
    p.add_argument("--prefix", default="film")
    p.add_argument("--device", default="RTX 5090")
    p.add_argument("--width", type=int, default=960)
    p.add_argument("--height", type=int, default=540)
    p.add_argument("--fps", type=int, choices=(25, 30), default=25)
    p.add_argument("--eye-worker", type=Path)
    p.add_argument(
        "--yield-to-live",
        action="store_true",
        help="Pause all offline views when an interactive order holds the physics workstation.",
    )
    p.add_argument(
        "--views",
        default="wide,robot,source,destination,eye,head,grip",
        help="Comma-separated camera keys. The default records every camera.",
    )
    a = p.parse_args(argv)
    a.folder = a.folder.resolve()
    a.output_dir = a.output_dir.resolve()
    if a.width % 2 or a.height % 2 or min(a.width, a.height) < 100:
        raise ValueError("Even image dimensions are required")
    if Path(a.prefix).name != a.prefix:
        raise ValueError("Use a filename prefix without a directory")
    return a


if __name__ == "__main__":
    a = arguments()
    if a.eye_worker:
        optical(a, a.eye_worker)
    else:
        export(a)
