"""Open a recorded MJCF after moving its G1 meshes and marker textures."""

import xml.etree.ElementTree as ET
from pathlib import Path

import mujoco


def recorded_model(scene):
    scene = Path(scene).resolve()
    if scene.suffix == ".mjb":
        return mujoco.MjModel.from_binary_path(str(scene))
    root = ET.parse(scene).getroot()
    # Earlier rack runs predate the head camera. Adding an optical frame leaves
    # joint order, the recorded trajectory and all collision geometry identical.
    from .head_camera import add_head_camera
    if root.find(".//body[@name='torso_link']") is not None:
        add_head_camera(root)
    project = Path(__file__).resolve().parents[2]
    folders = {
        "meshdir": project / "robot/groot/vendor/xr_teleoperate/assets/g1/meshes",
        "tags": project / "sim_kitting/fullstack/tags",
        "cell_labels": project / "sim_kitting/fullstack/cell_labels",
        "labels": project / "sim_kitting/physics/labels",
    }
    compiler = root.find("compiler")
    if compiler is not None and "meshdir" in compiler.attrib:
        original = scene.parent / compiler.get("meshdir")
        compiler.set(
            "meshdir", str(original if original.is_dir() else folders["meshdir"])
        )
    for texture in root.findall("./asset/texture[@file]"):
        original = scene.parent / texture.get("file")
        if original.is_file():
            texture.set("file", str(original))
        elif original.parent.name in ("tags", "labels", "cell_labels"):
            texture.set("file", str(folders[original.parent.name] / original.name))
    return mujoco.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))
