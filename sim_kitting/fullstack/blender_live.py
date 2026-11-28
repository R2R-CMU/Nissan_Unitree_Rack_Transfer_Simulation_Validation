"""Stream measured G1 poses through two independent factory cameras."""

import argparse
import atexit
import json
import os
import time
from pathlib import Path
from types import SimpleNamespace

from .blender_views import VIEWS, set_view
from .blender_viewport import Viewport
from .blender_replay import ModelObjects, mujoco, setup_render
from .blender_model import recorded_model
from .head_camera import HeadCamera
from PIL import Image

LIVE_VIEWS = (*VIEWS, "head")

DEFAULT = {"operator": "wide", "developer": "robot"}


def read_json(file, default=None):
    try:
        return json.loads(file.read_text())
    except (FileNotFoundError, json.JSONDecodeError):
        return default


def write_json(file, obj):
    pending = file.with_suffix(".json.pending")
    pending.write_text(json.dumps(obj, separators=(",", ":")))
    pending.replace(file)


def hardlink(source, destination):
    temp = destination.with_name(destination.name + ".pending")
    temp.unlink(missing_ok=True)
    os.link(source, temp)
    temp.replace(destination)


class CameraRig:
    def __init__(self, folder, device, width, height, live=False, model=None):
        self.model = model if model is not None else recorded_model(folder / "scene.xml")
        self.data = mujoco.MjData(self.model)
        self.pelvis = self.model.body("pelvis").id
        self.active = None
        args = SimpleNamespace(
            width=width,
            height=height,
            samples=1,
            still=0.0,
            output=folder / "live.jpg",
            require_device=device,
        )
        scene, self.camera = setup_render(args)
        self.viewport = Viewport(scene, ModelObjects(self.model), width, height, device, live=live)
        self.head = None
        self.sensor_current = False
        self.device = device
        self.pose_pending = True
        self.camera_buffers = {}

    def close(self):
        if self.head is not None:
            self.head.close()
            self.head = None

    def factory_context(self):
        if self.sensor_current:
            self.viewport.ctx.__enter__()
            self.sensor_current = False

    def render_name(self, view):
        return (
            "MuJoCo EGL · G1 D435 head RGB"
            if view == "head"
            else self.viewport.renderer
        )

    def pose(self, qpos, active=None):
        self.data.qpos[:] = qpos
        self.active = active
        mujoco.mj_kinematics(self.model, self.data)
        self.pose_pending = True

    def image(self, view):
        if view == "head":
            if self.head is None:
                from OpenGL import GL

                self.head = HeadCamera(self.model)
                atexit.register(self.close)
                self.head.renderer._gl_context.make_current()
                actual = GL.glGetString(GL.GL_RENDERER).decode()
                if self.device.lower() not in actual.lower():
                    raise RuntimeError(f"Native head camera opened {actual}")
            self.sensor_current = True
            pixels = self.head.image(self.data)
            return Image.fromarray(pixels).resize(
                (self.viewport.width, self.viewport.height), Image.Resampling.BILINEAR
            )
        self.factory_context()
        if self.pose_pending:
            self.viewport.pose(self.data)
            self.pose_pending = False
        set_view(self.camera, self.data, self.pelvis, view, self.active)
        return self.viewport.image(self.camera)

    def factory_images(self, views):
        """Queue each camera on the GPU before waiting for its pixels."""
        self.factory_context()
        if self.pose_pending:
            self.viewport.pose(self.data)
            self.pose_pending = False
        viewport = self.viewport
        for name in views:
            if name not in self.camera_buffers:
                self.camera_buffers[name] = viewport.ctx.buffer(
                    reserve=viewport.width * viewport.height * 3
                )
            set_view(self.camera, self.data, self.pelvis, name, self.active)
            viewport.draw(self.camera)
            viewport.resolve.read_into(self.camera_buffers[name], components=3, alignment=1)
        return {
            name: viewport.pixels_to_image(self.camera_buffers[name].read())
            for name in views
        }


def run(folder, device, width=800, height=450, fps=30):
    if not 1 <= fps <= 120:
        raise ValueError("Frame rate must be between 1 and 120")
    folder = folder.resolve()
    rig = CameraRig(folder, device, width, height, live=True)
    hardware = rig.viewport.runtime["enabled_devices"][0]["name"]
    previous, sequence = {}, 0
    previous_pose = None
    parent = os.getppid()
    history = {}
    while os.getppid() == parent and not (folder / "live.stop").exists():
        begin = time.monotonic()
        packet = read_json(folder / "pose.json")
        if packet is None:
            time.sleep(0.024)
            continue
        choices = {**DEFAULT, **(read_json(folder / "view.json", {}) or {})}
        requested_watch = read_json(folder / "view-watch.json", {})
        if isinstance(requested_watch, dict) and isinstance(
            requested_watch.get("updated"), (int, float)
        ):
            requested = requested_watch.get("views", [])
            if (
                isinstance(requested, list)
                and -2 <= time.time() - requested_watch["updated"] < 15
            ):
                choices.update({f"watch-{v}": v for v in requested if v in LIVE_VIEWS})
        for key in tuple(previous):
            if key not in choices:
                previous.pop(key)
        stamp = packet["time"]
        changed = {
            r: v
            for r in choices
            if (v := choices[r]) in LIVE_VIEWS and previous.get(r) != (stamp, v)
        }
        for role in choices:
            if choices[role] not in LIVE_VIEWS:
                previous.pop(role, None)
        if not changed:
            time.sleep(0.010)
            continue
        if previous_pose != stamp:
            rig.pose(packet["qpos"], packet.get("unit"))
            previous_pose = stamp
        sequence += 1
        for view in dict.fromkeys(changed.values()):
            began = time.monotonic()
            filename = f"frame-{os.getpid()}-{sequence}-{view}.jpg"
            path = folder / filename
            frame = rig.image(view)
            tmp = path.with_suffix(".part")
            frame.save(tmp, "JPEG", quality=86, subsampling=1)
            tmp.replace(path)
            for role, requested in changed.items():
                if requested != view:
                    continue
                metadata = {
                    "view": view,
                    "file": filename,
                    "frame_id": sequence,
                    "sim_s": stamp,
                    "phase": packet["phase"],
                    "device": hardware,
                    "renderer": rig.render_name(view),
                    "width": width,
                    "height": height,
                    "render_ms": round(1000 * (time.monotonic() - began), 2),
                    "published_unix": time.time(),
                    "runtime": rig.viewport.runtime,
                }
                basename = f"live-{role}"
                hardlink(path, folder / (basename + ".jpg"))
                write_json(folder / (basename + ".json"), metadata)
                if role == "operator":
                    hardlink(path, folder / "live.jpg")
                    write_json(folder / "live.json", metadata)
                previous[role] = (stamp, view)
                history.setdefault(role, []).append(path)
        # A slow client can finish reading a previous immutable frame while the next is published.
        obsolete = set()
        for frames in history.values():
            if len(frames) > 72:
                obsolete.update(frames[:-72])
                del frames[:-72]
        for path in obsolete.difference(*[set(frames) for frames in history.values()]):
            path.unlink(missing_ok=True)
        time.sleep(max(0, 1 / fps - (time.monotonic() - begin)))


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("directory", type=Path)
    parser.add_argument("--device", default="RTX 5090")
    parser.add_argument("--width", type=int, default=800)
    parser.add_argument("--height", type=int, default=450)
    parser.add_argument("--fps", type=int, default=30)
    args = parser.parse_args()
    run(args.directory, args.device, args.width, args.height, args.fps)
