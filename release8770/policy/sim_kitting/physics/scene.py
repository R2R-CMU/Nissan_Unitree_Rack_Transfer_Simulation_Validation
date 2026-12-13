"""Unitree G1/Dex3 kinematics and a metrology rack fixture for MuJoCo."""

import re
import xml.etree.ElementTree as ET
from functools import lru_cache
from pathlib import Path

import mujoco
import numpy as np

PARTS = {
    "air_duct": {
        "half": (0.019, 0.053, 0.047),
        "mass": 0.095,
        "color": (0.06, 0.61, 0.63, 1),
    },
    "a_pillar_trim": {
        "half": (0.016, 0.070, 0.046),
        "mass": 0.076,
        "color": (0.91, 0.51, 0.12, 1),
    },
    "sill_trim": {
        "half": (0.018, 0.082, 0.044),
        "mass": 0.089,
        "color": (0.27, 0.42, 0.83, 1),
    },
}
BASE_PROFILES = tuple(PARTS)
PARTS["ribbed_cover"] = {
    "half": (0.018, 0.054, 0.046),
    "mass": 0.145,
    "color": (0.73, 0.29, 0.65, 1.0),
    "profile": "ribbed_cover",
}
PART_TYPES = list(PARTS)


def register_part(
    part_type,
    half_dimensions_m,
    mass_kg,
    color_rgb,
    base_profile="air_duct",
    friction=1.7,
):
    """Register a shared-grasp-flange proxy. Values use SI units and RGB 0..1."""
    if not isinstance(part_type, str) or not re.fullmatch(
        r"[a-z][a-z0-9_]{1,47}", part_type
    ):
        raise ValueError("Use a lowercase part ID, 2–48 letters, digits or underscores")
    if (
        part_type in (*BASE_PROFILES, "ribbed_cover")
        or base_profile not in BASE_PROFILES
    ):
        raise ValueError("Choose an existing base profile and a new part ID")
    try:
        half = np.asarray(half_dimensions_m, dtype=float)
        rgb = np.asarray(color_rgb, dtype=float)
        mass = float(mass_kg)
        coefficient = float(friction)
    except (ValueError, TypeError) as exc:
        raise ValueError(
            "Part dimensions, RGB, mass and friction must be numeric"
        ) from exc
    if half.shape != (3,) or not np.all(
        np.isfinite(half)
        & (half >= [0.012, 0.035, 0.032])
        & (half <= [0.028, 0.090, 0.056])
    ):
        raise ValueError(
            "Full proxy dimensions must be X 24–56, Y 70–180 and Z 64–112 mm"
        )
    if (
        rgb.shape != (3,)
        or not np.all(np.isfinite(rgb) & (rgb >= 0.0) & (rgb <= 1.0))
        or np.ptp(rgb) < 0.15
    ):
        raise ValueError(
            "Use three RGB channels from 0 to 1, with at least 0.15 difference between lightest and darkest"
        )
    if not 0.025 <= mass <= 2.0 or not 0.15 <= coefficient <= 2.2:
        raise ValueError(
            "Supported mass is 0.025–2 kg and sliding friction is 0.15–2.2"
        )
    profile = {
        "half": tuple(map(float, half)),
        "mass": mass,
        "color": (*map(float, rgb), 1.0),
        "profile": base_profile,
        "friction": coefficient,
    }
    old = PARTS.get(part_type)
    if old is not None and old != profile:
        raise ValueError("A different part already uses that ID")
    PARTS[part_type] = profile
    if old is None:
        PART_TYPES.append(part_type)
    return part_type


RACK_X = 0.36
SHELF_Z = 0.873
DEST_Y = 1.18
INDUSTRIAL_DEST_Y = 2.02
SLOT_PITCH = 0.224
INDUSTRIAL_PITCH = 0.31
HOME_BASE_Y = -0.58
TIP_POS = {
    "thumb": ("0 .036 0", 0.013),
    "index": (".032 0 0", 0.012),
    "middle": (".032 0 0", 0.012),
}
GRASP_SITE = [0.147, 0.055, 0.0]
MODEL_FILE = (
    Path(__file__).resolve().parents[2]
    / "robot/groot/vendor/xr_teleoperate/assets/g1/g1_body29_hand14.xml"
)


def nums(values):
    return " ".join(f"{x:.8g}" for x in values)


def slot_y(slot, target=False, workcell="bench"):
    dest = INDUSTRIAL_DEST_Y if workcell in ("industrial", "open_tote") else DEST_Y
    return (dest if target else 0.0) + (slot - 1) * (
        INDUSTRIAL_PITCH if workcell in ("industrial", "open_tote") else SLOT_PITCH
    )


def _geom(parent, name, pos, size, rgba, **attrs):
    return ET.SubElement(
        parent,
        "geom",
        name=name,
        pos=nums(pos),
        size=nums(size),
        rgba=nums(rgba),
        **attrs,
    )


def _camera(world, name, pos, target):
    a = np.array(target) - np.array(pos)
    a /= np.linalg.norm(a)
    right = np.cross(a, [0, 0, 1])
    right /= np.linalg.norm(right)
    up = np.cross(right, a)
    ET.SubElement(
        world, "camera", name=name, pos=nums(pos), xyaxes=nums([*right, *up]), fovy="37"
    )


@lru_cache(maxsize=8)
def model_for(part_type, stock_layout=(), robot_file=MODEL_FILE, workcell="bench"):
    robot_file = Path(robot_file)
    if not robot_file.is_file():
        raise FileNotFoundError(
            f"Unitree G1 model missing: {robot_file}. See sim_kitting README."
        )
    root = ET.parse(robot_file).getroot()
    root.find("compiler").set("meshdir", str(robot_file.parent / "meshes"))
    for child in list(root):
        if child not in (
            root.find("compiler"),
            root.find("asset"),
            root.find("worldbody"),
        ):
            root.remove(child)
    ET.SubElement(
        root,
        "option",
        timestep=".004",
        integrator="implicitfast",
        solver="Newton",
        iterations="30",
        cone="elliptic",
        gravity="0 0 -9.81",
    )
    visual = ET.SubElement(root, "visual")
    ET.SubElement(
        visual,
        "global",
        offwidth="1280",
        offheight="800",
        azimuth="125",
        elevation="-20",
    )
    ET.SubElement(visual, "quality", shadowsize="1024")
    ET.SubElement(
        visual,
        "headlight",
        ambient=".45 .45 .47",
        diffuse=".55 .55 .55",
        specular=".15 .15 .15",
    )
    ET.SubElement(root, "statistic", center="0 .5 .7", extent="2.3")
    asset = root.find("asset")
    ET.SubElement(
        asset,
        "texture",
        type="skybox",
        builtin="gradient",
        rgb1=".67 .75 .78",
        rgb2=".86 .89 .88",
        width="256",
        height="1536",
    )
    ET.SubElement(
        asset,
        "texture",
        name="floor_grid",
        type="2d",
        builtin="checker",
        rgb1=".53 .58 .59",
        rgb2=".64 .68 .68",
        width="256",
        height="256",
    )
    ET.SubElement(
        asset,
        "material",
        name="ground",
        texture="floor_grid",
        texrepeat="8 8",
        reflectance=".02",
    )
    world = root.find("worldbody")
    for child in list(world):
        if child.tag != "body":
            world.remove(child)
    act = ET.SubElement(root, "actuator")
    pelvis = world.find("body[@name='pelvis']")
    for body in world.iter("body"):
        for geo in list(body.findall("geom")):
            # Retain stock visual mesh once. Rigid bodies are constrained by stock
            # chains; collision interfaces are the named fingertip pads and racks.
            if geo.get("contype") != "0" and any(
                g.get("mesh") == geo.get("mesh") and g is not geo
                for g in body.findall("geom")
            ):
                body.remove(geo)
            else:
                geo.attrib.update(contype="0", conaffinity="0", group="1")
        for j in list(body.findall("joint")):
            name = j.get("name", "")
            arm = name.startswith(("right_shoulder", "right_wrist", "right_elbow"))
            hand = name.startswith("right_hand_")
            if not arm and not hand:
                body.remove(j)
                continue
            j.set("damping", "0.08" if hand else ".7")
            j.set("armature", ".0012" if hand else ".023")
            kp = 4.2 if hand else 330 if "wrist" not in name else 115
            kv = 0.048 if hand else 9.5 if "wrist" not in name else 3.8
            ET.SubElement(
                act,
                "position",
                name=name,
                joint=name,
                kp=str(kp),
                kv=str(kv),
                ctrllimited="true",
                ctrlrange=j.get("range"),
            )
        body.set("gravcomp", "1")
    ET.SubElement(
        pelvis,
        "joint",
        name="base_y",
        type="slide",
        axis="0 1 0",
        damping="45",
        range="-1 2.6",
        armature="1",
    )
    ET.SubElement(
        act,
        "position",
        name="base_y",
        joint="base_y",
        kp="4200",
        kv="550",
        ctrlrange="-1 2.6",
        ctrllimited="true",
    )
    if workcell in ("industrial", "open_tote"):
        ET.SubElement(
            pelvis,
            "joint",
            name="base_x",
            type="slide",
            axis="1 0 0",
            damping="45",
            range="-.55 .08",
            armature="1",
        )
        ET.SubElement(
            act,
            "position",
            name="base_x",
            joint="base_x",
            kp="4200",
            kv="550",
            ctrlrange="-.55 .08",
            ctrllimited="true",
        )
    wrist = world.find(".//body[@name='right_wrist_yaw_link']")
    ET.SubElement(
        wrist,
        "site",
        name="grasp_center",
        pos=nums(GRASP_SITE),
        size=".003",
        rgba="0 0 0 0",
    )
    for finger, (position, radius) in TIP_POS.items():
        last = "2" if finger == "thumb" else "1"
        b = world.find(f".//body[@name='right_hand_{finger}_{last}_link']")
        ET.SubElement(
            b,
            "geom",
            name="pad_" + finger,
            pos=position,
            type="sphere",
            size=str(radius),
            rgba=".22 .23 .24 1",
            group="4",
            contype="1",
            conaffinity="2",
            friction="1.7 .015 .001",
            condim="4",
            solref=".008 1",
            solimp=".95 .995 .0005",
        )
    # Conservative collision envelopes for the wrist/forearm. Contacts against
    # the fixture are observable safety events, separate from grasp contacts.
    for bn, pos, size in [
        ("right_wrist_yaw_link", [0.035, 0, 0], 0.025),
        ("right_elbow_link", [0.035, 0, 0], 0.028),
    ]:
        _geom(
            world.find(f".//body[@name='{bn}']"),
            "guard_" + bn,
            pos,
            [size],
            [0.2, 0.2, 0.2, 0],
            type="sphere",
            group="4",
            contype="4",
            conaffinity="8",
        )
    ET.SubElement(
        world,
        "geom",
        name="floor",
        type="plane",
        size="6 6 .1",
        material="ground",
        contype="8",
        conaffinity="2",
        group="0",
    )
    for target in [False, True]:
        if workcell in ("industrial", "open_tote"):
            from .industrial_cell import make_bay

            make_bay(world, target, open_top=workcell == "open_tote")
            continue
        prefix = "target" if target else "source"
        y0 = DEST_Y if target else 0.0
        rack = ET.SubElement(world, "body", name=prefix + "_rack", pos=nums([0, y0, 0]))
        color = [0.14, 0.25, 0.30, 1] if target else [0.26, 0.31, 0.34, 1]
        contact = {
            "contype": "8",
            "conaffinity": "7",
            "group": "0",
            "type": "box",
            "friction": "1.1 .008 .001",
        }
        _geom(
            rack,
            prefix + "_shelf",
            [RACK_X + 0.045, 0, SHELF_Z - 0.018],
            [0.134, 0.347, 0.018],
            color,
            **contact,
        )
        for k in range(4):
            _geom(
                rack,
                f"{prefix}_divider{k}",
                [RACK_X + 0.055, (k - 1.5) * SLOT_PITCH, SHELF_Z + 0.064],
                [0.126, 0.005, 0.064],
                [0.42, 0.50, 0.53, 1],
                **contact,
            )
        for sign in [-1, 1]:
            _geom(
                rack,
                f"{prefix}_post{sign}",
                [RACK_X + 0.155, sign * 0.342, 0.445],
                [0.017, 0.015, 0.44],
                color,
                **contact,
            )
        _geom(
            rack,
            f"{prefix}_back",
            [RACK_X + 0.172, 0, SHELF_Z + 0.07],
            [0.009, 0.348, 0.07],
            [0.32, 0.39, 0.4, 1],
            **contact,
        )
        for j in range(3):
            _geom(
                rack,
                f"{prefix}_marker{j}",
                [RACK_X - 0.09, (j - 1) * SLOT_PITCH, SHELF_Z - 0.018],
                [0.002, 0.038, 0.008],
                [0.8, 0.85, 0.84, 1],
                type="box",
                group="0",
                contype="0",
                conaffinity="0",
            )
    # Synthetic calibration workpieces. Physical dimensions/masses are proxies
    # and intentionally do not purport to be Nissan CAD.
    make_part = _workpiece
    if workcell in ("industrial", "open_tote"):
        from .factory_visuals import add_factory_details
        from .industrial_cell import make_workpiece

        make_part = make_workpiece
        add_factory_details(
            world, asset, RACK_X, SHELF_Z, INDUSTRIAL_DEST_Y, INDUSTRIAL_PITCH
        )
    make_part(world, "part", part_type, 0.0)
    for i, (rack, slot, stock_part) in enumerate(stock_layout):
        make_part(
            world, f"stock_{i}", stock_part, slot_y(slot, rack == "target", workcell)
        )
    ET.SubElement(
        world,
        "light",
        pos="1.6 -.3 2.9",
        dir="-.5 .15 -1",
        directional="true",
        castshadow="true",
        diffuse=".55 .55 .51",
    )
    _camera(pelvis, "hand_view", [0.015, -0.78, 0.71], [0.36, -0.145, 0.16])
    _camera(world, "overview", [-2.8, 3.4, 2.65], [0.20, 0.94, 0.72]) if workcell in (
        "industrial",
        "open_tote",
    ) else _camera(world, "overview", [-2.1, 2.52, 2.28], [0.20, 0.50, 0.69])
    _camera(world, "rack_view", [-0.68, -0.70, 1.88], [0.32, 0, 0.92])
    dest = INDUSTRIAL_DEST_Y if workcell in ("industrial", "open_tote") else DEST_Y
    _camera(world, "loading_view", [-0.74, dest + 0.87, 1.95], [0.30, dest, 0.94])
    return mujoco.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))


def _workpiece(world, name, part_type, y):
    p = PARTS[part_type]
    profile = p.get("profile", part_type)
    b = ET.SubElement(
        world, "body", name=name, pos=nums([RACK_X, y, SHELF_Z + p["half"][2] + 0.002])
    )
    ET.SubElement(b, "freejoint", name=name + "_free")
    hx, hy, hz = p["half"]

    def work_geom(label, pos, size, frac, angle=0):
        return _geom(
            b,
            name + label,
            pos,
            size,
            p["color"],
            type="box",
            mass=str(p["mass"] * frac),
            group="3",
            contype="2",
            conaffinity="11",
            friction=nums([p.get("friction", 1.7), 0.015, 0.001]),
            condim="4",
            solref=".008 1",
            solimp=".95 .995 .0005",
            euler=nums([0, 0, angle]),
            priority="1" if "friction" in p else "0",
        )

    work_geom("_grasp_face", [0, 0, 0], [hx, hy * 0.55, hz], 0.66)
    for sign in [-1, 1]:
        endw = hx * (
            1.15
            if profile == "air_duct"
            else 0.64
            if profile == "a_pillar_trim"
            else 0.90
        )
        offset = sign * 0.004 if profile == "a_pillar_trim" else 0.0
        work_geom(
            f"_end_{sign}",
            [offset, sign * hy * 0.775, 0],
            [endw, hy * 0.225, hz * (0.86 if profile == "air_duct" else 0.96)],
            0.17,
        )
