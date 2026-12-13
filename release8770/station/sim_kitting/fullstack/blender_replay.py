"""Render a recorded MuJoCo G1 rollout in Blender Cycles, using the recorded poses.

    uv run --python 3.11 --with bpy==4.5.3 --with mujoco==3.3.7 \
        --with imageio-ffmpeg --with Pillow python -m sim_kitting.fullstack.blender_replay \
        --scene scene.xml --trace trajectory.npz --output episode.mp4

The MJCF and NPZ must be from the same run. Each frame is a real sampled qpos.
Presentation lights and camera placement do not enter the dynamics.
"""

import argparse
import json
import math
import os
import shutil
import socket
import subprocess
import tempfile
from functools import lru_cache
from hashlib import sha256
from pathlib import Path

import bpy
import imageio_ffmpeg
import mujoco
import numpy as np
from mathutils import Vector
from PIL import Image, ImageDraw, ImageFont

from .blender_batch import StockMoves, clearance_status
from .blender_model import recorded_model


def arguments():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scene", type=Path, required=True)
    parser.add_argument("--trace", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument(
        "--require-device",
        default=os.environ.get("R2R_BLENDER_REQUIRE_DEVICE"),
        help="Require a named CUDA or OptiX graphics card. Rendering stops if it is unavailable.",
    )
    parser.add_argument("--width", type=int, default=1280)
    parser.add_argument("--height", type=int, default=720)
    parser.add_argument("--samples", type=int, default=12)
    parser.add_argument("--yield-to-live", action="store_true", help="Pause native rendering between frames during interactive orders.")
    parser.add_argument("--fps", type=int, default=25)
    parser.add_argument("--engine", choices=("cycles", "eevee"), default="cycles")
    parser.add_argument("--speed", type=float, default=1.0)
    parser.add_argument("--state-indices", type=Path, help="Render these exact recorded qpos rows from a reference film manifest.")
    parser.add_argument("--start", type=float)
    parser.add_argument("--end", type=float)
    parser.add_argument(
        "--still",
        type=float,
        help="Render one recorded instant, in simulation seconds.",
    )
    parser.add_argument(
        "--camera",
        choices=(
            "director",
            "overview",
            "hands",
            "side",
            "dock_rgb",
            "portrait",
            "inventory",
            "destination",
            "stock", "wide", "robot", "source", "grip", "demonstration",
        ),
        default="director",
    )
    parser.add_argument(
        "--focus-part", help="Physical body to show for a stock close-up, e.g. part_09."
    )
    return parser.parse_args()


def make_mesh(name, vertices, faces, smooth=False):
    data = bpy.data.meshes.new(name)
    data.from_pydata(vertices, [], faces)
    data.update()
    if smooth:
        data.polygons.foreach_set("use_smooth", [True] * len(data.polygons))
    return data


def object_from(data, name):
    obj = bpy.data.objects.new(name, data)
    bpy.context.collection.objects.link(obj)
    return obj


def box_mesh():
    verts = [(x, y, z) for x in (-1, 1) for y in (-1, 1) for z in (-1, 1)]
    faces = [
        (0, 1, 3, 2),
        (4, 6, 7, 5),
        (0, 4, 5, 1),
        (2, 3, 7, 6),
        (0, 2, 6, 4),
        (1, 5, 7, 3),
    ]
    return make_mesh("Box", verts, faces)


def fabric_divider():
    """Shallow stitched folds on the two faces of the rigid dunnage envelope."""
    # Every vertex stays inside the real panel's unit box. Position and opening
    # clearance remain identical to the recorded collision geometry.
    nx, nz = 12, 10
    verts = []
    faces = []
    for side in (-1, 1):
        for j in range(nz + 1):
            z = 2 * j / nz - 1
            for i in range(nx + 1):
                x = 2 * i / nx - 1
                inset = (
                    0.22 * (1 + math.cos(7 * x + 2 * z)) * (1 - z * z) * (0.8 - 0.2 * x)
                )
                verts.append((x, side * (1 - inset), z))
    stride = (nx + 1) * (nz + 1)
    for off in (0, stride):
        for j in range(nz):
            for i in range(nx):
                k = off + j * (nx + 1) + i
                quad = (k, k + 1, k + nx + 2, k + nx + 1)
                faces.append(quad if off == 0 else quad[::-1])
    rim = [
        *range(nx + 1),
        *[j * (nx + 1) + nx for j in range(1, nz + 1)],
        *[nz * (nx + 1) + i for i in range(nx - 1, -1, -1)],
        *[j * (nx + 1) for j in range(nz - 1, 0, -1)],
    ]
    for a, b in zip(rim, rim[1:] + rim[:1]):
        faces.append((a, a + stride, b + stride, b))
    return make_mesh("Bound textile divider", verts, faces, smooth=True)


def lathe(name, rings, sides=24):
    verts = [
        (
            r * math.cos(i * 2 * math.pi / sides),
            r * math.sin(i * 2 * math.pi / sides),
            z,
        )
        for r, z in rings
        for i in range(sides)
    ]
    faces = [
        (
            j * sides + i,
            j * sides + (i + 1) % sides,
            (j + 1) * sides + (i + 1) % sides,
            (j + 1) * sides + i,
        )
        for j in range(len(rings) - 1)
        for i in range(sides)
    ]
    faces += [
        tuple(reversed(range(sides))),
        tuple(range((len(rings) - 1) * sides, len(rings) * sides)),
    ]
    return make_mesh(name, verts, faces, smooth=True)


def setup_render(args):
    bpy.ops.wm.read_factory_settings(use_empty=True)
    scene = bpy.context.scene
    scene.render.engine = "CYCLES"
    scene.cycles.samples = args.samples
    scene.cycles.use_denoising = True
    scene.cycles.max_bounces = 4
    scene.cycles.transparent_max_bounces = 2
    scene.render.use_persistent_data = True
    prefs = bpy.context.preferences.addons["cycles"].preferences
    required = (args.require_device or "").casefold()
    runtime = {"host": socket.gethostname(), "type": "CPU", "enabled_devices": []}
    systems = (
        ("OPTIX", "CUDA") if required else ("OPTIX", "METAL", "CUDA", "HIP", "ONEAPI")
    )
    for backend in systems:
        try:
            prefs.compute_device_type = backend
            prefs.refresh_devices()
        except (TypeError, RuntimeError):
            continue
        gpu = [
            d
            for d in prefs.devices
            if d.type == backend and required in d.name.casefold()
        ]
        if gpu:
            for device in prefs.devices:
                device.use = any(
                    device.id == d.id and device.type == d.type for d in gpu
                )
            scene.cycles.device = "GPU"
            scene.cycles.denoising_use_gpu = True
            if backend == "OPTIX":
                scene.cycles.denoiser = "OPTIX"
            runtime = {
                "host": socket.gethostname(),
                "type": backend,
                "enabled_devices": [
                    {"name": d.name, "identifier": d.id} for d in prefs.devices if d.use
                ],
            }
            break
    if required and (scene.cycles.device != "GPU" or not runtime["enabled_devices"]):
        raise RuntimeError(
            f"Required Cycles GPU '{args.require_device}' is unavailable on {socket.gethostname()}"
        )
    if runtime["type"] in ("OPTIX", "CUDA"):
        gpuinfo = subprocess.run(
            [
                "nvidia-smi",
                "--query-gpu=name,uuid,driver_version",
                "--format=csv,noheader",
            ],
            capture_output=True,
            text=True,
            check=True,
        )
        runtime["nvidia_smi"] = gpuinfo.stdout.strip().splitlines()
    scene["render_runtime"] = json.dumps(runtime)
    print("Blender device: " + json.dumps(runtime), flush=True)
    scene.render.resolution_percentage = 100
    scene.render.resolution_x = args.width
    scene.render.resolution_y = args.height
    scene.render.image_settings.file_format = (
        "JPEG"
        if args.still is not None and args.output.suffix.lower() in (".jpg", ".jpeg")
        else "PNG"
    )
    scene.render.image_settings.quality = 94
    scene.render.image_settings.color_mode = "RGB"
    scene.render.image_settings.compression = 12
    scene.world = bpy.data.worlds.new("Assembly hall ambient")
    scene.world.use_nodes = True
    background = scene.world.node_tree.nodes.get("Background")
    background.inputs["Color"].default_value = (0.66, 0.75, 0.86, 1)
    background.inputs["Strength"].default_value = 0.33
    scene.view_settings.view_transform = "AgX"
    scene.view_settings.look = "AgX - Medium High Contrast"

    def light(name, pos, target, energy, sx, sy, color):
        data = bpy.data.lights.new(name, "AREA")
        data.energy, data.shape, data.size, data.size_y = energy, "RECTANGLE", sx, sy
        data.color = color
        obj = object_from(data, name)
        obj.location = pos
        obj.rotation_euler = (
            (Vector(target) - Vector(pos)).to_track_quat("-Z", "Y").to_euler()
        )

    light(
        "Aisle softbox", (-2.9, -1.9, 4.8), (0, 1, 0.6), 420, 3.8, 1.6, (1, 0.91, 0.78)
    )
    light("High windows", (2.8, 2.2, 3.4), (0, 1, 0.7), 520, 4.0, 1.4, (0.78, 0.87, 1))
    light("Bay fill", (-0.8, 5, 3.1), (0, 1, 0.9), 310, 2.5, 2.4, (0.88, 0.94, 1))
    light("Cart edge", (0.3, -3.7, 2.2), (0, 0, 0.9), 155, 1.4, 1.4, (1, 0.95, 0.88))
    cam = object_from(bpy.data.cameras.new("Presentation"), "Presentation")
    cam.data.clip_start = 0.015
    scene.camera = cam
    if getattr(args, "camera", None) == "stock":
        # The inspection photo has its own fill light inside the dark pocket.
        # The simulated robot never receives that presentation light.
        data = bpy.data.lights.new("Inspection fill", "AREA")
        data.shape = "DISK"
        data.size = 0.13
        data.energy = 1.4
        fill = object_from(data, "Inspection fill")
        fill.parent = cam
        fill.location = (0.018, 0.012, -0.004)

    # The wall sits beyond the working cell and closes the presentation set.
    # Keep every surface in the robot's reachable aisle sourced from MJCF.
    def facade_material(name, color, metal=0.0, rough=0.55):
        mat = bpy.data.materials.new(name)
        mat.use_nodes = True
        node = mat.node_tree.nodes.get("Principled BSDF")
        node.inputs["Base Color"].default_value = (*color, 1)
        node.inputs["Roughness"].default_value = rough
        node.inputs["Metallic"].default_value = metal
        return mat

    painted = facade_material("Enamel cladding", (0.41, 0.44, 0.44))
    galvanized = facade_material("Galvanized shutters", (0.30, 0.32, 0.32), 0.45)
    glazing = facade_material("Clerestory", (0.10, 0.18, 0.22), 0.25, 0.19)
    rubber = facade_material("Dock bumper", (0.035, 0.044, 0.044))
    yellow = facade_material("Bollard paint", (0.63, 0.42, 0.075), 0.1)
    far_box = box_mesh()
    far_box.materials.append(painted)

    def panel(name, pos, size, material):
        obj = object_from(far_box, name)
        obj.location = pos
        obj.scale = size
        obj.material_slots[0].link = "OBJECT"
        obj.material_slots[0].material = material

    for y, front in ((8.4, -1), (-8.4, 1)):
        panel("Far wall", (0, y, 2.25), (6.2, 0.08, 2.25), painted)
        for x in (-4.2, -1.2, 1.8, 4.8):
            panel(
                "Loading bay", (x, y + front * 0.10, 1.42), (1.23, 0.035, 1.4), rubber
            )
            panel(
                "Rolling shutter",
                (x, y + front * 0.151, 1.4),
                (1.16, 0.012, 1.37),
                galvanized,
            )
            for z in np.arange(0.12, 2.76, 0.13):
                panel(
                    "Shutter joint",
                    (x, y + front * 0.176, z),
                    (1.15, 0.007, 0.006),
                    rubber,
                )
            panel(
                "High window", (x, y + front * 0.09, 3.51), (1.21, 0.018, 0.32), glazing
            )
            for side in (-1, 1):
                panel(
                    "Dock bollard",
                    (x + side * 1.31, y + front * 0.27, 0.27),
                    (0.037, 0.035, 0.27),
                    yellow,
                )
    return scene, cam


def texture_material(name, image_path):
    material = bpy.data.materials.new(name)
    material.use_nodes = True
    graph = material.node_tree
    shader = graph.nodes.get("Principled BSDF")
    tex = graph.nodes.new("ShaderNodeTexImage")
    tex.image = bpy.data.images.load(str(image_path), check_existing=True)
    graph.links.new(tex.outputs["Color"], shader.inputs["Base Color"])
    shader.inputs["Roughness"].default_value = 0.6
    return material


class ModelObjects:
    def __init__(self, model):
        self.model = model
        self.materials = {}
        self.meshes = {}
        self.primitives = {
            "box": box_mesh(),
            "cylinder": lathe("Cylinder", [(1, -1), (1, 1)]),
            "sphere": lathe(
                "Ball",
                [
                    (max(0.0001, math.cos(a)), math.sin(a))
                    for a in np.linspace(-math.pi / 2, math.pi / 2, 17)
                ],
            ),
        }
        self.bodies = {}
        self.mobile = []
        self.objects = []
        for i in range(model.ngeom):
            self.add_geom(i)

    def geometry_data(self, i):
        m = self.model
        kind = mujoco.mjtGeom(m.geom_type[i]).name.replace("mjGEOM_", "").lower()
        s = m.geom_size[i]
        if kind == "mesh":
            index = m.geom_dataid[i]
            if index not in self.meshes:
                vn, va = m.mesh_vertnum[index], m.mesh_vertadr[index]
                fn, fa = m.mesh_facenum[index], m.mesh_faceadr[index]
                verts = m.mesh_vert[va : va + vn]
                faces = m.mesh_face[fa : fa + fn]
                name = m.mesh(index).name
                data = make_mesh(name, verts.tolist(), faces.tolist(), smooth=fn > 70)
                uv_adr = m.mesh_texcoordadr[index]
                if uv_adr >= 0 and hasattr(m, "mesh_facetexcoord"):
                    uv_ids = m.mesh_facetexcoord[fa : fa + fn].reshape(-1)
                    if np.min(uv_ids) >= 0:
                        uvs = m.mesh_texcoord[uv_ids + uv_adr].copy()
                        uvs[:, 1] = 1 - uvs[:, 1]
                        layer = data.uv_layers.new()
                        layer.data.foreach_set("uv", uvs.flatten())
                self.meshes[index] = data
            return self.meshes[index], (1, 1, 1)
        if kind == "plane" and m.geom(i).name != "floor" and all(s[:2] > 0):
            if "sign" not in self.primitives:
                plane = make_mesh(
                    "Marker",
                    [(-1, -1, 0), (1, -1, 0), (1, 1, 0), (-1, 1, 0)],
                    [(0, 1, 2, 3)],
                )
                layer = plane.uv_layers.new()
                layer.data.foreach_set("uv", [0, 0, 1, 0, 1, 1, 0, 1])
                self.primitives["sign"] = plane
            return self.primitives["sign"], (s[0], s[1], 1)
        if kind == "plane":
            return self.primitives["box"], (max(20, s[0]), max(20, s[1]), 0.00005)
        if kind == "box":
            if (
                m.geom(i).name.startswith("target_cell")
                and "_divider" in m.geom(i).name
            ):
                if "fabric" not in self.primitives:
                    self.primitives["fabric"] = fabric_divider()
                return self.primitives["fabric"], s
            return self.primitives["box"], s
        if kind == "ellipsoid":
            return self.primitives["sphere"], s
        if kind == "sphere":
            return self.primitives["sphere"], (s[0],) * 3
        if kind == "cylinder":
            return self.primitives["cylinder"], (s[0], s[0], s[1])
        if kind == "capsule":
            r, h = s[:2]
            key = ("capsule", round(r, 6), round(h, 6))
            if key not in self.primitives:
                rings = [
                    (max(0.00001, r * math.cos(a)), -h + r * math.sin(a))
                    for a in np.linspace(-math.pi / 2, 0, 7)
                ]
                rings += [
                    (max(0.00001, r * math.cos(a)), h + r * math.sin(a))
                    for a in np.linspace(0, math.pi / 2, 7)
                ]
                self.primitives[key] = lathe(str(key), rings)
            return self.primitives[key], (1, 1, 1)
        raise ValueError(f"Unsupported MuJoCo geom {kind}")

    def material(self, i, body_name):
        m = self.model
        name = m.geom(i).name
        mat_id = m.geom_matid[i]
        original = m.material(mat_id).name if mat_id >= 0 else ""
        if original.startswith(("dock_tag_", "onboard_tag_", "stock_label_")):
            image = original.replace("onboard_tag_", "dock_tag_", 1).replace("stock_label_", "dock_tag_", 1)
            path = Path(__file__).with_name("tags") / (image + ".png")
            try:
                start = m.tex_pathadr[m.texture(original).id]
            except KeyError:
                start = -1
            if start >= 0:
                recorded = Path(m.paths[start:].split(b"\0", 1)[0].decode())
                if recorded.is_file():
                    path = recorded
            if original not in self.materials:
                self.materials[original] = texture_material(original, path)
            return self.materials[original]
        if original.startswith("rack_label_"):
            path = Path(__file__).with_name("cell_labels") / (
                original.removeprefix("rack_label_") + ".png"
            )
            if original not in self.materials:
                self.materials[original] = texture_material(original, path)
            return self.materials[original]
        if original.startswith("ink_"):
            path = (
                Path(__file__).resolve().parents[1]
                / "physics"
                / "labels"
                / (original[4:] + ".png")
            )
            if path.is_file():
                if original not in self.materials:
                    self.materials[original] = texture_material(original, path)
                return self.materials[original]
        color = tuple(
            m.mat_rgba[mat_id][:3]
            if mat_id >= 0 and np.allclose(m.geom_rgba[i], (0.5, 0.5, 0.5, 1))
            else m.geom_rgba[i][:3]
        )
        cloth = (
            name.startswith("target_cell")
            and ("divider" in name or "shelf" in name)
            or "woven_apron" in name
        )
        if cloth:
            color = (0.50, 0.505, 0.48) if "divider" in name else (0.36, 0.375, 0.36)
        dark = max(color) < 0.39
        metal, rough, bump = 0.10, 0.46, 0.0
        robot = body_name.endswith("_link") or "pelvis" in body_name
        if robot:
            metal, rough = (0.27, 0.34) if sum(color) > 1.3 else (0.20, 0.27)
        elif name == "floor":
            color = (0.48, 0.50, 0.51)
            metal, rough, bump = 0.13, 0.36, 0.0006
        elif body_name == "assembly_hall":
            metal, rough = 0.16, 0.46
        elif "part" in body_name or body_name.startswith("stock"):
            metal, rough, bump = 0.09, 0.36, 0.00012
        elif dark or any(s in name for s in ("divider", "shelf", "back", "guide")):
            metal, rough, bump = 0.03, 0.76, 0.00035
        else:
            metal, rough = 0.42, 0.34
        # MuJoCo RGBA is chosen for display. Convert its sRGB UI swatch for Cycles.
        color = tuple(max(0.002, ((float(v) + 0.055) / 1.055) ** 2.4) for v in color)
        key = tuple(round(v, 5) for v in (*color, metal, rough, bump)) + (cloth,)
        if key not in self.materials:
            material = bpy.data.materials.new(name or body_name or "Fixture")
            material.use_nodes = True
            tree = material.node_tree
            shader = tree.nodes.get("Principled BSDF")
            shader.inputs["Base Color"].default_value = (*color, 1)
            shader.inputs["Metallic"].default_value = metal
            shader.inputs["Roughness"].default_value = rough
            if bump:
                noise = tree.nodes.new("ShaderNodeTexNoise")
                noise.inputs["Scale"].default_value = 130 if name == "floor" else 110
                noise.inputs["Detail"].default_value = 2
                tex = tree.nodes.new("ShaderNodeTexCoord")
                tree.links.new(tex.outputs["Object"], noise.inputs["Vector"])
                node = tree.nodes.new("ShaderNodeBump")
                node.inputs["Strength"].default_value = 0.22
                node.inputs["Distance"].default_value = bump
                tree.links.new(noise.outputs["Fac"], node.inputs["Height"])
                tree.links.new(node.outputs["Normal"], shader.inputs["Normal"])
            if cloth:
                # Surface shading only: the solver owns the exact pocket geometry.
                pos = tree.nodes.new("ShaderNodeNewGeometry")
                noise = tree.nodes.new("ShaderNodeTexNoise")
                tree.links.new(pos.outputs["Position"], noise.inputs["Vector"])
                noise.inputs["Scale"].default_value = 78
                noise.inputs["Detail"].default_value = 2.4
                ramp = tree.nodes.new("ShaderNodeValToRGB")
                ramp.color_ramp.elements[0].color = tuple(0.67 * v for v in color) + (
                    1,
                )
                ramp.color_ramp.elements[1].color = tuple(1.22 * v for v in color) + (
                    1,
                )
                tree.links.new(noise.outputs["Fac"], ramp.inputs["Fac"])
                tree.links.new(ramp.outputs["Color"], shader.inputs["Base Color"])
                weave = tree.nodes.new("ShaderNodeTexWave")
                weave.wave_type = "BANDS"
                weave.bands_direction = "Z"
                weave.inputs["Scale"].default_value = 390
                weave.inputs["Distortion"].default_value = 2.2
                tree.links.new(pos.outputs["Position"], weave.inputs["Vector"])
                bumpnode = tree.nodes.new("ShaderNodeBump")
                bumpnode.inputs["Strength"].default_value = 0.22
                bumpnode.inputs["Distance"].default_value = 0.00025
                tree.links.new(weave.outputs["Fac"], bumpnode.inputs["Height"])
                tree.links.new(bumpnode.outputs["Normal"], shader.inputs["Normal"])
                shader.inputs["Sheen Weight"].default_value = 0.24
            self.materials[key] = material
        return self.materials[key]

    def add_geom(self, i):
        m = self.model
        body_id = m.geom_bodyid[i]
        name = m.geom(i).name
        body_name = m.body(body_id).name
        # Invisible collision-only shells must not cover the corresponding visual meshes.
        if m.geom_rgba[i, 3] < 0.04 or name.startswith(("guard_", "pad_")):
            return
        if body_name.endswith("_link") or "pelvis" in body_name:
            indices = range(
                m.body_geomadr[body_id],
                m.body_geomadr[body_id] + m.body_geomnum[body_id],
            )
            if m.geom_contype[i] and any(
                m.geom_type[j] == mujoco.mjtGeom.mjGEOM_MESH and not m.geom_contype[j]
                for j in indices
            ):
                return
        mesh, scale = self.geometry_data(i)
        obj = object_from(mesh, name or f"{body_name}_{i}")
        if body_id not in self.bodies:
            body = object_from(None, body_name or "World")
            self.bodies[body_id] = body
            body.rotation_mode = "QUATERNION"
            if m.body_weldid[body_id] != 0:
                self.mobile.append(body_id)
        obj.parent = self.bodies[body_id]
        obj.location = m.geom_pos[i]
        obj.rotation_mode = "QUATERNION"
        obj.rotation_quaternion = m.geom_quat[i]
        obj.scale = scale
        material = self.material(i, body_name)
        if len(mesh.materials) == 0:
            mesh.materials.append(material)
        obj.material_slots[0].link = "OBJECT"
        obj.material_slots[0].material = material
        self.objects.append(obj)

    def join_rigid_meshes(self):
        """Combine draw calls within the same rigid body without changing poses."""
        bpy.context.view_layer.update()
        parents = {self.bodies[i] for i in self.mobile}
        groups = {}
        for obj in bpy.context.scene.objects:
            if obj.type == "MESH":
                groups.setdefault(
                    obj.parent if obj.parent in parents else None, []
                ).append(obj)
        for parent, items in groups.items():
            anchor = items[0]
            # Shared primitive meshes must retain their original geometry for
            # other bodies. Only the draw mesh for this rigid group is replaced.
            if len(items) > 1:
                anchor.data = anchor.data.copy()
                with bpy.context.temp_override(
                    active_object=anchor,
                    object=anchor,
                    selected_objects=items,
                    selected_editable_objects=items,
                ):
                    bpy.ops.object.join()
            if parent is not None:
                # An explicit collection instance keeps ray-acceleration geometry
                # immutable across joint motion. Only the measured transform moves.
                local_matrix = anchor.matrix_local.copy()
                definition = bpy.data.collections.new(parent.name + " geometry")
                for collection in list(anchor.users_collection):
                    collection.objects.unlink(anchor)
                definition.objects.link(anchor)
                anchor.parent = None
                anchor.matrix_world = local_matrix
                inst = object_from(None, parent.name + " instance")
                inst.instance_type = "COLLECTION"
                inst.instance_collection = definition
                inst.parent = parent
        bpy.context.view_layer.update()

    def pose(self, data, first=False):
        for index in self.bodies if first else self.mobile:
            obj = self.bodies[index]
            obj.location = data.xpos[index]
            obj.rotation_quaternion = data.xquat[index]
        if first:
            self.join_rigid_meshes()


def point_camera(cam, target, pos, lens):
    cam.location = pos
    cam.rotation_euler = (
        (Vector(target) - Vector(pos)).to_track_quat("-Z", "Y").to_euler()
    )
    cam.data.lens = lens


def view_frame(cam, data, mode, phase, part_id, robot_id, stock=None):
    if (
        stock is not None
        and stock.compact
        and mode in {"inventory", "destination", "overview", "portrait"}
    ):
        if mode == "destination":
            point_camera(cam, (-0.13, 2.10, 0.86), (-1.18, -0.14, 1.36), 45)
        else:
            # Both openings face this diagonal position in the common aisle.
            point_camera(cam, (0.09, 0.75, 0.77), (-3.44, -2.05, 1.56), 38)
        return
    if mode in ("inventory", "destination"):
        if stock is None:
            mode = "overview"
        else:
            low, high = stock.aisle if mode == "inventory" else stock.destination
            midpoint = (low + high) * 0.5
            span = max(1.65, high - low)
            depth = max(3.1, 1.30 * span)
            point_camera(
                cam,
                (0.18, midpoint, 0.68),
                (-depth, midpoint + 0.22 * span, 1.25 + min(1.9, 0.25 * span)),
                38,
            )
            return
    if mode == "dock_rgb":
        m = data.model
        ci = m.camera(mode).id
        mujoco.mj_camlight(m, data)
        cam.location = data.cam_xpos[ci]
        q = np.zeros(4)
        mujoco.mju_mat2Quat(q, data.cam_xmat[ci])
        cam.rotation_mode = "QUATERNION"
        cam.rotation_quaternion = q
        cam.data.sensor_fit = "VERTICAL"
        cam.data.lens = cam.data.sensor_height / (
            2 * math.tan(math.radians(m.cam_fovy[ci]) / 2)
        )
        return
    base = data.xpos[robot_id]
    p = data.xpos[part_id]
    if mode == "outcome":
        # Keep the actual failed workpiece and the G1 together even at the farthest cart.
        focus = (0.5 * (p[0] + base[0]), 0.5 * (p[1] + base[1]), 0.45 * p[2] + 0.40)
        point_camera(
            cam, focus, (focus[0] - 1.65, focus[1] - 1.42, focus[2] + 0.65), 36
        )
        return
    if mode == "stock":
        # Aim into the actual rack cell and show its molded profile and grip feature.
        focus = (p[0] + 0.072, p[1], p[2] - 0.025)
        point_camera(cam, focus, (p[0] + 0.145, p[1] - 0.047, p[2] + 0.120), 16)
        return
    if mode == "director":
        if phase.lower() == "walk_to_source":
            mode = "overview"
        elif any(
            x in phase.lower()
            for x in (
                "grasp",
                "extract",
                "lift",
                "insert",
                "release",
                "place",
                "retry",
                "reach",
                "close",
                "enter",
                "lower",
                "open",
                "withdraw",
                "finished",
            )
        ):
            mode = "hands"
        elif any(
            x in phase.lower() for x in ("carry", "walk", "dock", "return", "nav")
        ):
            mode = "side"
        else:
            mode = "overview"
    if mode == "overview":
        point_camera(cam, (0.13, 1.0, 0.69), (-3.62, 2.86, 1.78), 40)
    elif mode == "portrait":
        focus = (0.07, 1.0, 0.72)
        point_camera(cam, focus, (-2.88, -1.28, 1.52), 40)
    elif mode == "side":
        point_camera(
            cam,
            (base[0] + 0.02, base[1] + 0.12, 0.67),
            (base[0] - 1.00, base[1] - 2.80, 1.32),
            32,
        )
    else:
        focus = [
            base[0] * 0.3 + p[0] * 0.7,
            base[1] * 0.25 + p[1] * 0.75,
            0.58 * p[2] + 0.42,
        ]
        point_camera(
            cam, focus, (focus[0] - 0.72, focus[1] - 1.28, focus[2] + 0.34), 52
        )


def run_hardware(summary):
    moves = summary.get("transfers") or [{}]
    backend = (
        summary.get("physics") or summary.get("backend") or moves[0].get("backend")
    )
    gait = (
        summary.get("controller", {}).get("gait")
        or summary.get("gait")
        or moves[0].get("gait")
    )
    return backend, gait


@lru_cache(maxsize=32)
def presentation_font(px, strong=False):
    for item in ("/System/Library/Fonts/HelveticaNeue.ttc", "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf"):
        if Path(item).exists():
            return ImageFont.truetype(item, px, index=1 if strong and item.endswith(".ttc") else 0)
    return ImageFont.load_default(size=px)


def present_frame(path, phase, sim_time, speed, total_time, summary, stock_label=None):
    """A timecode and the actual controller phase identify the evidence on screen."""
    labels = {
        "walk_to_source": "Approach the supply cart",
        "reach_pre": "Align with the source slot",
        "enter": "Move into reach",
        "reach": "Reach into the slot",
        "close": "Close the fingers",
        "lift": "Lift the part",
        "extract": "Pull the part clear",
        "carry": "Walk to the assembly rack",
        "preinsert": "Align with the destination slot",
        "insert": "Insert the part",
        "lower": "Lower onto the shelf",
        "open": "Release the part",
        "withdraw": "Withdraw the hand",
        "finished": "Transfer complete",
        "dropped": "Part dropped",
        "localization_lost": "Stopped after losing the rack position",
        "no_pinch": "Stopped after missing the grasp",
        "orientation_not_reached": "Stopped before the part reached the required angle",
    }
    backend, gait = run_hardware(summary)
    stack = (
        "G1   /   MUJOCO NATIVE"
        if backend == "MuJoCo native"
        else "G1   /   PHYSICS REPLAY"
    )
    if isinstance(backend, dict) and backend.get("backend") == "mujoco_warp.step":
        stack = "G1   /   MUJOCO WARP"
        if "SONIC" in str(gait).upper():
            stack += "   /   NVIDIA SONIC"
        elif "UNITREE" in str(gait).upper():
            stack += "   /   UNITREE GAIT"
    if phase == "finished" and ["right_wrist_yaw_link", "source_shelf"] in summary.get(
        "robot_fixture_contacts", []
    ):
        labels["finished"] = "Part placed. Right wrist touched the source shelf."
    if phase == "finished" and summary.get("success") is False:
        error = summary.get("error_m")
        if isinstance(error, (float, int)) and error > 0.05:
            labels["finished"] = (
                f"Placement error {error * 1000:.1f} mm. The limit is 50 mm."
            )
        else:
            labels["finished"] = "Transfer ended. Placement check failed."
    if stock_label:
        stack += "     ·     " + stock_label
        events = summary.get("batch_events", [])
        placed = sum(
            e.get("type") == "deposited"
            and e.get("t", float("inf")) <= sim_time + 0.001
            for e in events
        )
        planned = summary.get("orders_requested")
        if isinstance(planned, int):
            decisions = summary.get("controller_decisions")
            if decisions is not None:
                confirmed = sum(bool(item.get("measured_success")) and item["t"] <= sim_time + .001 for item in decisions)
                stack += f"     ·     {confirmed}/{planned} CONFIRMED"
            else:
                stack += f"     ·     {placed}/{planned} PLACED"
            if abs(sim_time - total_time) < 0.002:
                count = summary.get("correctly_occupied_targets", placed)
                labels[phase] = f"{count} of {planned} requested slots filled" + (
                    ""
                    if summary.get("success")
                    else " · " + labels.get(phase, phase.replace("_", " ").capitalize())
                )
                last = (summary.get("transfers") or [{}])[-1]
                error = last.get("error_m")
                if (
                    not summary.get("success")
                    and phase == "finished"
                    and isinstance(error, (int, float))
                    and error > 0.05
                ):
                    labels[phase] = (
                        f"{count}/{planned} accepted. Part stopped {error * 1000:.0f} mm from its target."
                    )
    if isinstance(path, Image.Image):
        image = path.convert("RGB")
    else:
        with Image.open(path) as src:
            image = src.convert("RGB")
    w, h = image.size
    if (
        stock_label
        and summary.get("clearance", {}).get("arm_torso_contact_masks_enabled") is False
    ):
        tag = ImageDraw.Draw(image)
        fontpath = (
            "/System/Library/Fonts/HelveticaNeue.ttc"
            if Path("/System/Library/Fonts/HelveticaNeue.ttc").exists()
            else "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf"
        )
        face = ImageFont.truetype(fontpath, round(w * 0.015))
        text = "Development run · Arm–torso contact disabled"
        box = tag.textbbox((16, 10), text, font=face)
        tag.rounded_rectangle(
            (8, 5, box[2] + 8, box[3] + 6), radius=5, fill=(35, 32, 29)
        )
        tag.text((16, 10), text, font=face, fill=(246, 223, 198))
    H = max(55, round(w * 0.065))
    card = Image.new("RGB", (w, h + H), (23, 29, 32))
    card.paste(image)
    d = ImageDraw.Draw(card)

    fsm = presentation_font(round(w * 0.0115))
    flg = presentation_font(round(w * 0.020), True)
    margin = round(w * 0.026)
    d.text(
        (margin, h + round(H * 0.13)),
        stack,
        font=fsm,
        fill=(140, 190, 190),
    )
    d.text(
        (margin, h + round(H * 0.40)),
        labels.get(phase, phase.replace("_", " ").capitalize()),
        font=flg,
        fill=(241, 244, 240),
    )
    d.text(
        (w - margin, h + round(H * 0.19)),
        f"{sim_time:05.1f} s  /  {total_time:.1f} s",
        font=flg,
        fill=(241, 244, 240),
        anchor="rt",
    )
    d.text(
        (w - margin, h + round(H * 0.58)),
        f"{speed:g}× playback",
        font=fsm,
        fill=(183, 191, 193),
        anchor="rt",
    )
    d.rectangle(
        [0, h + H - 3, round(w * sim_time / max(total_time, 0.0001)), h + H - 1],
        fill=(106, 193, 184),
    )
    if card.height % 2:
        card = card.crop((0, 0, card.width, card.height - 1))
    if isinstance(path, Image.Image):
        return card
    card.save(path, compress_level=1)


def checksum(path):
    return sha256(path.read_bytes()).hexdigest()


def run(args):
    if (
        args.width % 2
        or args.height % 2
        or min(args.fps, args.speed, args.width, args.height, args.samples) <= 0
    ):
        raise ValueError("Use positive settings and even image dimensions")
    m = recorded_model(args.scene)
    d = mujoco.MjData(m)
    with np.load(args.trace, allow_pickle=False) as trace:
        qpos = trace["qpos"]
        times = trace["time"].reshape(-1)
        d.qpos[:] = qpos[0]
        mujoco.mj_kinematics(m, d)
        stock = StockMoves.from_trace(m, d, trace)
        phases = (
            trace["phase"].astype(str).reshape(-1)
            if "phase" in trace
            else np.repeat("", len(times))
        )
    if (
        qpos.shape != (len(times), m.nq)
        or len(phases) != len(times)
        or np.any(np.diff(times) < 0)
    ):
        raise ValueError("Trace and scene disagree on shape or chronology")
    for a in np.flatnonzero(np.diff(times) == 0):
        if not np.array_equal(qpos[a], qpos[a + 1]):
            raise ValueError("Different poses at the same physics instant")
    from .blender_priority import interactive_checkpoint
    wait_for_operator = interactive_checkpoint(getattr(args, "yield_to_live", False))
    wait_for_operator()
    scene, cam = setup_render(args)
    if getattr(args, "engine", "cycles") == "eevee":
        from .blender_views import configure_eevee
        configure_eevee(scene, args.require_device or "RTX 5090", args.samples)
    objects = ModelObjects(m)
    start = times[0] if args.start is None else max(args.start, times[0])
    end = times[-1] if args.end is None else min(args.end, times[-1])
    if end < start:
        raise ValueError("Requested time range is empty")
    if args.still is None:
        presentation = np.unique(
            np.r_[np.arange(start, end, args.speed / args.fps), end]
        )
    else:
        if not times[0] - 0.0001 <= args.still <= times[-1] + 0.0001:
            raise ValueError("Still time is outside the trace")
        presentation = np.array([args.still])
    ids = np.searchsorted(times, presentation).clip(0, len(times) - 1)
    left = (ids - 1).clip(0, len(times) - 1)
    ids = np.where(
        abs(times[left] - presentation) < abs(times[ids] - presentation), left, ids
    )
    # Final controller transitions can share a timestamp and a rigid pose.
    ids = np.searchsorted(times, times[ids], side="right") - 1
    args.output.parent.mkdir(parents=True, exist_ok=True)
    robot_id = m.body("pelvis").id
    part_id = m.body("part").id if stock is None else None
    summary_path = args.trace.parent / "summary.json"
    summary = json.loads(summary_path.read_text()) if summary_path.is_file() else {}
    if stock is not None:
        summary["clearance"] = clearance_status(m, args.trace.parent)
    if args.still is None and args.speed == 1 and start != end:
        # One sample per output frame at real time; include the terminal pose,
        # with only the unavoidable fractional-frame rounding at the end.
        duration_frames = max(2, round((end - start) * args.fps))
        ids = ids[:duration_frames]
        ids[-1] = min(len(times) - 1, np.searchsorted(times, end, side="right") - 1)
    state_list = getattr(args, "state_indices", None)
    if state_list is not None:
        ids = np.asarray(json.loads(state_list.read_text()), dtype=int)
        if ids.ndim != 1 or not len(ids) or ids.min() < 0 or ids.max() >= len(times) or np.any(np.diff(ids) < 0):
            raise ValueError("State indices must be ordered and within this trace.")
    phase_changes = []
    with tempfile.TemporaryDirectory() as tmp:
        directory = Path(tmp)
        for j, i in enumerate(ids):
            wait_for_operator()
            d.qpos[:] = qpos[i]
            mujoco.mj_kinematics(m, d)
            objects.pose(d, first=j == 0)
            mode = args.camera
            if stock is not None:
                part_id = int(stock.body_ids[i])
                if mode == "director":
                    mode = stock.camera(i, phases[i], times)
            if args.focus_part:
                if mode != "stock":
                    raise ValueError("--focus-part expects --camera stock")
                part_id = m.body(args.focus_part).id
            if mode == "demonstration":
                # Continuous simulation clock; cut the camera on real controller events.
                mode = "wide" if phases[i] == "walk_to_source" else "grip"
            if mode in ("wide", "robot", "source", "grip"):
                from .blender_views import set_view
                set_view(cam, d, robot_id, mode, part_id)
            else:
                view_frame(cam, d, mode, phases[i], part_id, robot_id, stock)
            changed_item = (
                stock is not None
                and stock.order_index[i] != stock.order_index[ids[j - 1]]
            )
            if j == 0 or phases[i] != phases[ids[j - 1]] or changed_item:
                phase_changes.append(
                    {
                        "frame": j,
                        "time": float(times[i]),
                        "phase": str(phases[i]),
                        **(stock.move(i) if stock is not None else {}),
                    }
                )
            path = args.output if args.still is not None else directory / f"{j:06}.png"
            if j > 0 and args.still is None and i == ids[j - 1]:
                shutil.copyfile(directory / f"{j - 1:06}.png", path)
                continue
            scene.render.filepath = str(path.resolve())
            bpy.ops.render.render(write_still=True)
            if args.still is None:
                present_frame(
                    path,
                    phases[i],
                    float(times[i]),
                    args.speed,
                    float(times[-1]),
                    summary,
                    stock.caption(i, summary.get("orders", ()))
                    if stock is not None
                    else None,
                )
            if j % 24 == 0:
                print(f"Rendered {j + 1}/{len(ids)}", flush=True)
        if args.still is None:
            subprocess.run(
                [
                    imageio_ffmpeg.get_ffmpeg_exe(),
                    "-hide_banner",
                    "-loglevel",
                    "error",
                    "-y",
                    "-framerate",
                    str(args.fps),
                    "-i",
                    str(directory / "%06d.png"),
                    "-an",
                    "-c:v",
                    "libx264",
                    "-preset",
                    "fast",
                    "-crf",
                    "18",
                    "-pix_fmt",
                    "yuv420p",
                    "-movflags",
                    "+faststart",
                    str(args.output),
                ],
                check=True,
            )
    evidence = {
        "physics_backend": run_hardware(summary)[0],
        "locomotion": run_hardware(summary)[1],
        "renderer": "Blender " + bpy.app.version_string + " / " + ("EEVEE" if scene.render.engine == "BLENDER_EEVEE_NEXT" else "Cycles"),
        "render_runtime": json.loads(scene["render_runtime"]),
        **(
            {
                "active_workpieces": sorted(set(stock.names.tolist())),
                "stocked_workpieces": [
                    m.body(b).name
                    for b in range(m.nbody)
                    if m.body(b).name.startswith("part_") and m.body_jntnum[b]
                ],
                "plan_size": summary.get("orders_requested"),
                "clearance": summary["clearance"],
                "placed_at_end_of_run": summary.get("correctly_occupied_targets"),
                "final_phase": summary.get("final_phase"),
                "aisle_y_extent_m": list(stock.aisle),
            }
            if stock is not None
            else {}
        ),
        "scene_sha256": checksum(args.scene),
        "trajectory_sha256": checksum(args.trace),
        "trace_file": args.trace.name,
        "frames": len(ids),
        "source_state_count": len(times),
        "sampled_sim_time": [float(times[ids[0]]), float(times[ids[-1]])],
        "frame_rate": args.fps,
        "playback_speed": args.speed,
        "camera": args.camera,
        **({"focus_part": args.focus_part} if args.focus_part else {}),
        "samples": args.samples,
        "resolution": [
            args.width,
            args.height
            if args.still is not None
            else (args.height + max(55, round(args.width * 0.065))) // 2 * 2,
        ],
        "phase_changes": phase_changes,
        "sampled_indices": ids.tolist(),
    }
    (
        args.output.with_suffix(".render.json")
        if args.still is None
        else args.output.with_name(args.output.name + ".render.json")
    ).write_text(json.dumps(evidence, indent=2) + "\n")


if __name__ == "__main__":
    run(arguments())
