"""Render an uninterrupted 1× recording through the same Blender EGL factory viewport."""

import argparse, json, os, time
from pathlib import Path

from .blender_live import CameraRig
from .blender_replay import (
    present_frame,
    checksum,
    StockMoves,
    clearance_status,
    run_hardware,
)
from .blender_views import VIEWS
import imageio_ffmpeg
import mujoco
import numpy as np


def render(folder, output, device, width, height, fps, view):
    begin = time.perf_counter()
    rig = CameraRig(folder, device, width, height)
    model, data = rig.model, rig.data
    trace_path = folder / "trajectory.npz"
    scene_hash, trace_hash = checksum(folder / "scene.xml"), checksum(trace_path)
    with np.load(trace_path, allow_pickle=False) as f:
        times = f["time"].ravel()
        qpos = f["qpos"]
        phases = f["phase"].ravel().astype(str)
        data.qpos[:] = qpos[0]
        mujoco.mj_kinematics(model, data)
        stock = StockMoves.from_trace(model, data, f)
    if (
        len(times) < 2
        or np.any(np.diff(times) < 0)
        or qpos.shape != (len(times), model.nq)
    ):
        raise ValueError("Invalid physics record or unmatched scene")
    sf = folder / "summary.json"
    if not sf.is_file():
        sf = folder / "checkpoint.json"
    summary = json.loads(sf.read_text())
    summary["clearance"] = clearance_status(model, folder)
    count = max(2, round((times[-1] - times[0]) * fps))
    samples = times[0] + np.arange(count) / fps
    samples[-1] = times[-1]
    ids = np.searchsorted(times, samples).clip(0, len(times) - 1)
    before = (ids - 1).clip(0, len(times) - 1)
    ids = np.where(
        np.abs(times[before] - samples) < np.abs(times[ids] - samples), before, ids
    )
    ids = np.searchsorted(times, times[ids], side="right") - 1
    frame_height = (height + max(55, round(width * 0.065))) // 2 * 2
    output.parent.mkdir(parents=True, exist_ok=True)
    tmp = output.with_name(output.stem + ".pending.mp4")
    sink = imageio_ffmpeg.write_frames(
        str(tmp),
        (width, frame_height),
        fps=fps,
        codec="libx264",
        pix_fmt_in="rgb24",
        pix_fmt_out="yuv420p",
        macro_block_size=1,
        quality=None,
        output_params=["-preset", "veryfast", "-crf", "17", "-movflags", "+faststart"],
    )
    phases_seen = []
    sink.send(None)
    try:
        for j, i in enumerate(ids):
            rig.pose(qpos[i], str(stock.names[i]) if stock else "part")
            pic = rig.image(view)
            phase = str(phases[i])
            stamp = float(times[i])
            label = stock.caption(i, summary.get("orders", ())) if stock else None
            canvas = present_frame(
                pic, phase, stamp, 1, float(times[-1]), summary, label
            )
            sink.send(canvas.tobytes())
            if (
                j == 0
                or phases[i] != phases[ids[j - 1]]
                or (stock and stock.order_index[i] != stock.order_index[ids[j - 1]])
            ):
                phases_seen.append(
                    dict(
                        frame=j,
                        time=stamp,
                        phase=phase,
                        **(stock.move(i) if stock else {}),
                    )
                )
        sink.close()
    except BaseException:
        sink.close()
        tmp.unlink(missing_ok=True)
        raise
    os.replace(tmp, output)
    elapsed = time.perf_counter() - begin
    manifest = {
        "renderer": rig.viewport.renderer,
        "render_runtime": rig.viewport.runtime,
        "scene_sha256": scene_hash,
        "trajectory_sha256": trace_hash,
        "trace_file": "trajectory.npz",
        "frames": len(ids),
        "source_state_count": len(times),
        "sampled_sim_time": [float(times[ids[0]]), float(times[ids[-1]])],
        "frame_rate": fps,
        "playback_speed": 1.0,
        "encoded_seconds": len(ids) / fps,
        "render_wall_seconds": elapsed,
        "camera": view,
        "resolution": [width, frame_height],
        "sampled_indices": ids.tolist(),
        "phase_changes": phases_seen,
        "physics_backend": run_hardware(summary)[0],
        "locomotion": run_hardware(summary)[1],
        "plan_size": summary.get("orders_requested"),
        "placed_at_end_of_run": summary.get("correctly_occupied_targets"),
        "final_phase": summary["final_phase"],
        "terminal_record": sf.name == "summary.json",
        "clearance": summary["clearance"],
    }
    output.with_suffix(".render.json").write_text(json.dumps(manifest, indent=2) + "\n")
    print(
        json.dumps(
            {
                k: manifest[k]
                for k in (
                    "renderer",
                    "frames",
                    "frame_rate",
                    "encoded_seconds",
                    "render_wall_seconds",
                    "placed_at_end_of_run",
                    "final_phase",
                    "terminal_record",
                )
            }
        ),
        flush=True,
    )


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("folder", type=Path)
    p.add_argument("output", type=Path)
    p.add_argument("--device", default="RTX 5090")
    p.add_argument("--width", type=int, default=960)
    p.add_argument("--height", type=int, default=540)
    p.add_argument("--fps", type=int, default=25)
    p.add_argument("--view", choices=VIEWS, default="wide")
    a = p.parse_args()
    render(a.folder, a.output, a.device, a.width, a.height, a.fps, a.view)
