"""Camera choices and graphics-device verification shared by the factory views."""

import json
import os
import socket
from pathlib import Path

NVIDIA_EGL = "/usr/share/glvnd/egl_vendor.d/10_nvidia.json"
if Path(NVIDIA_EGL).is_file():
    os.environ.setdefault("MUJOCO_GL", "egl")
    os.environ.setdefault("EGL_PLATFORM", "surfaceless")
    os.environ.setdefault("__EGL_VENDOR_LIBRARY_FILENAMES", NVIDIA_EGL)

import bpy
import moderngl
from .blender_replay import point_camera

VIEWS = ("wide", "robot", "source", "destination", "grip")
ROLES = ("operator", "developer")


def graphics_context(required):
    ctx = moderngl.create_standalone_context(require=430, backend="egl")
    info = ctx.info
    card = info["GL_RENDERER"]
    if required.casefold() not in card.casefold() or "NVIDIA" not in info["GL_VENDOR"]:
        raise RuntimeError(f"{required} graphics required, EGL opened {card}")
    return ctx, {
        "host": socket.gethostname(),
        "type": "EGL",
        "vendor": info["GL_VENDOR"],
        "version": info["GL_VERSION"],
        "enabled_devices": [{"name": card}],
    }


def set_view(camera, data, pelvis, view, active=None):
    if view == "wide":
        point_camera(camera, (0.09, 0.75, 0.77), (-3.44, -2.05, 1.56), 38)
    elif view == "source":
        point_camera(camera, (0.35, 0, 0.74), (-1.94, -0.68, 1.35), 35)
    elif view == "destination":
        point_camera(camera, (-0.13, 2.10, 0.79), (-1.09, -0.10, 1.33), 38)
    elif view == "grip":
        from .grip_camera import hand_and_part_pose

        point_camera(camera, *hand_and_part_pose(data, active, pelvis))
    elif view == "robot":
        from .chase_camera import chase_pose

        point_camera(camera, *chase_pose(data, pelvis))
    else:
        raise ValueError(f"Unknown factory camera {view!r}")


def configure_eevee(scene, device_name, samples):
    ctx, runtime = graphics_context(device_name)
    ctx.release()
    scene.render.engine = "BLENDER_EEVEE_NEXT"
    scene.eevee.taa_render_samples = samples
    for light in bpy.data.lights:
        if hasattr(light, "use_shadow_jitter"):
            light.use_shadow_jitter = False
    scene["render_runtime"] = json.dumps(runtime)
    return runtime
