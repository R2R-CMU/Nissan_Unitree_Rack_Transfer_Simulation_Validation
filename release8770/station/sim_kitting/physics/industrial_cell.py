"""Physical tote and dunnage fixtures; +X is the insertion direction."""

import xml.etree.ElementTree as ET

from .scene import (
    INDUSTRIAL_DEST_Y,
    PARTS,
    RACK_X,
    SHELF_Z,
    _geom,
    nums,
)
from .scene import (
    INDUSTRIAL_PITCH as SLOT_PITCH,
)

MOUTH_X = 0.273
BAY_REAR = 0.569
BAY_HEIGHT = 0.173
AISLE_X = -0.278


def make_bay(world, target, open_top=False):
    prefix = "target" if target else "source"
    rack = ET.SubElement(
        world,
        "body",
        name=prefix + "_rack",
        pos=nums([0, INDUSTRIAL_DEST_Y if target else 0, 0]),
    )
    steel = (0.35, 0.39, 0.41, 1) if target else (0.63, 0.65, 0.65, 1)
    liner = (0.18, 0.21, 0.22, 1) if target else (0.33, 0.36, 0.36, 1)
    contact = {
        "contype": "8",
        "conaffinity": "7",
        "group": "0",
        "type": "box",
        "friction": "1.1 .008 .001",
    }
    width = 1.5 * SLOT_PITCH + 0.006
    front = MOUTH_X - 0.112 if open_top and not target else MOUTH_X
    x = (front + BAY_REAR) / 2
    depth = (BAY_REAR - front) / 2
    _geom(
        rack,
        prefix + "_shelf",
        [x, 0, SHELF_Z - 0.012],
        [depth, width, 0.012],
        liner,
        **contact,
    )
    if open_top and not target:
        height = 0.110
        for side, xwall in (("front", front), ("back", BAY_REAR)):
            _geom(
                rack,
                "source_" + side + "_wall",
                [xwall, 0, SHELF_Z + height / 2],
                [0.005, width, height / 2],
                steel,
                **contact,
            )
        for k in range(4):
            _geom(
                rack,
                f"source_divider{k}",
                [x, (k - 1.5) * SLOT_PITCH, SHELF_Z + height / 2],
                [depth, 0.004, height / 2],
                liner,
                **contact,
            )
        for j in range(3):
            ET.SubElement(
                rack,
                "site",
                name=f"source_mouth{j}",
                type="box",
                pos=nums([x, (j - 1) * SLOT_PITCH, SHELF_Z + height]),
                size=nums([depth - 0.006, SLOT_PITCH / 2 - 0.004, 0.001]),
                rgba="0 0 0 0",
            )
        return
    _geom(
        rack,
        prefix + "_lip",
        [MOUTH_X + 0.004, 0, SHELF_Z + 0.002],
        [0.004, width, 0.002],
        steel,
        **contact,
    )
    for k in range(4):
        y = (k - 1.5) * SLOT_PITCH
        # A recessed dunnage divider leaves a hand access cutout. The low rail
        # still guides the part from the front lip to the full-height partition.
        relief = MOUTH_X + 0.077
        _geom(
            rack,
            f"{prefix}_divider{k}",
            [(relief + BAY_REAR) / 2, y, SHELF_Z + BAY_HEIGHT / 2],
            [(BAY_REAR - relief) / 2, 0.004, BAY_HEIGHT / 2],
            steel,
            **contact,
        )
        _geom(
            rack,
            f"{prefix}_guide{k}",
            [(MOUTH_X + relief) / 2, y, SHELF_Z + 0.010],
            [(relief - MOUTH_X) / 2, 0.004, 0.010],
            liner,
            **contact,
        )
    # The returnable tote has an open well behind its protective front rail;
    # the destination dunnage has a fully covered shelf at the same service height.
    roof_x = x if target else MOUTH_X + 0.033
    roof_depth = depth if target else 0.033
    _geom(
        rack,
        prefix + "_roof",
        [roof_x, 0, SHELF_Z + BAY_HEIGHT + 0.006],
        [roof_depth, width, 0.006],
        steel,
        **contact,
    )
    _geom(
        rack,
        prefix + "_back",
        [BAY_REAR + 0.005, 0, SHELF_Z + BAY_HEIGHT / 2],
        [0.005, width, BAY_HEIGHT / 2],
        liner,
        **contact,
    )
    for j in range(3):
        ET.SubElement(
            rack,
            "site",
            name=f"{prefix}_mouth{j}",
            type="box",
            pos=nums(
                [MOUTH_X, (j - 1) * SLOT_PITCH, SHELF_Z + (BAY_HEIGHT + 0.004) / 2]
            ),
            size=nums([0.001, SLOT_PITCH / 2 - 0.004, (BAY_HEIGHT - 0.004) / 2]),
            rgba="0 0 0 0",
        )
    if target:
        for j in range(3):
            _geom(
                rack,
                f"target_depth_pad{j}",
                [RACK_X + 0.204, (j - 1) * SLOT_PITCH, SHELF_Z + 0.021],
                [0.004, 0.063, 0.021],
                (0.16, 0.17, 0.17, 1),
                **contact,
            )
        # Additional physical cells above and below the active shelf reproduce
        # a multi-tier dunnage cabinet. Each still has an open service face.
        for sign in (-1, 1):
            z = SHELF_Z + sign * (BAY_HEIGHT + 0.018)
            _geom(
                rack,
                f"target_tier_{sign}",
                [x, 0, z - 0.008],
                [depth, width, 0.008],
                steel,
                **contact,
            )
            for side in (-1, 1):
                _geom(
                    rack,
                    f"target_cheek_{sign}_{side}",
                    [x, side * (width - 0.007), z + BAY_HEIGHT / 2],
                    [depth, 0.008, BAY_HEIGHT / 2],
                    steel,
                    **contact,
                )
        _geom(
            rack,
            "target_cap",
            [x, 0, SHELF_Z + 2 * (BAY_HEIGHT + 0.018) - 0.008],
            [depth, width, 0.008],
            steel,
            **contact,
        )
    else:
        for side in (-1, 1):
            _geom(
                rack,
                f"source_tote_side{side}",
                [x, side * (width + 0.003), SHELF_Z - 0.06],
                [depth, 0.008, 0.062],
                steel,
                **contact,
            )
        _geom(
            rack,
            "source_tote_skirt",
            [MOUTH_X + 0.006, 0, SHELF_Z - 0.053],
            [0.006, width, 0.053],
            steel,
            **contact,
        )


def make_workpiece(world, name, part_type, y):
    """Molded rigid proxy with a real grasp boss, product envelope and optical tag."""
    p = PARTS[part_type]
    profile = p.get("profile", part_type)
    hx, hy, hz = p["half"]
    body = ET.SubElement(
        world, "body", name=name, pos=nums([RACK_X, y, SHELF_Z + hz + 0.002])
    )
    ET.SubElement(body, "freejoint", name=name + "_free")
    shell = (
        (0.26, 0.285, 0.29, 1)
        if profile == "air_duct"
        else (0.33, 0.335, 0.345, 1)
        if profile == "sill_trim"
        else (0.26, 0.27, 0.285, 1)
    )
    shell = p.get("shell", shell)
    rib = (0.38, 0.39, 0.40, 1)
    friction = nums([p.get("friction", 1.7), 0.015, 0.001])

    def solid(label, pos, half, weight, color=shell, angle=0.0):
        return _geom(
            body,
            name + "_" + label,
            pos,
            half,
            color,
            type="box",
            mass=str(p["mass"] * weight),
            euler=nums([0, 0, angle]),
            group="3",
            contype="2",
            conaffinity="11",
            friction=friction,
            condim="4",
            solref=".008 1",
            solimp=".95 .995 .0005",
            priority="1" if "friction" in p else "0",
        )

    solid("grasp_face", [0, 0, 0], [hx, hy * 0.55, hz], 0.58)
    solid("neck", [0.041, 0, -hz + 0.006], [0.039, 0.011, 0.006], 0.05)
    if p.get("nissan_shape"):
        from ..fullstack.nissan_parts import molded_shell
        molded_shell(solid, p["nissan_shape"], hz, shell)
    elif profile == "ribbed_cover":
        # Full 244 mm span across the stiffened, stepped automotive cover.
        solid("cover_skin", [0.101, 0, -hz + 0.005], [0.033, 0.122, 0.005], 0.18)
        solid("cover_tongue", [0.144, 0, -hz + 0.007], [0.023, 0.092, 0.005], 0.04)
        for edge in [-1, 1]:
            solid(
                "folded_ear" + str(edge),
                [0.100, edge * 0.117, -hz + 0.014],
                [0.030, 0.005, 0.014],
                0.024,
            )
            solid(
                "mounting_boss" + str(edge),
                [0.134, edge * 0.086, -hz + 0.011],
                [0.015, 0.010, 0.007],
                0.012,
                rib,
            )
        for i, y in enumerate([-0.078, -0.043, 0.0, 0.043, 0.078]):
            solid(
                "pressed_rib" + str(i),
                [0.113, y, -hz + 0.013],
                [0.040, 0.003, 0.009],
                0.0156,
                rib,
            )
    elif profile == "air_duct":
        solid("duct_floor", [0.111, 0, -hz + 0.005], [0.042, hy, 0.005], 0.15)
        for sign in [-1, 1]:
            solid(
                "duct_wall" + str(sign),
                [0.112, sign * (hy - 0.003), -hz * 0.45],
                [0.042, 0.003, hz * 0.51],
                0.065,
            )
        solid("duct_crossrib", [0.13, 0, -hz * 0.62], [0.004, hy, 0.013], 0.09, rib)
    elif profile == "a_pillar_trim":
        solid("tapered_base", [0.088, 0, -hz + 0.007], [0.019, hy, 0.007], 0.17)
        solid(
            "angled_skin",
            [0.132, 0.008, -hz + 0.012],
            [0.032, hy * 0.72, 0.008],
            0.12,
            angle=0.11,
        )
        solid(
            "raised_edge",
            [0.110, -hy * 0.63, -hz * 0.60],
            [0.040, 0.004, hz * 0.22],
            0.08,
            rib,
        )
    else:
        solid("rail_floor", [0.117, 0, -hz + 0.006], [0.047, hy * 0.9, 0.006], 0.17)
        for sign in [-1, 1]:
            solid(
                "return_flange" + str(sign),
                [0.117, sign * hy * 0.82, -hz * 0.63],
                [0.047, 0.004, hz * 0.26],
                0.07,
            )
        solid("stiffener", [0.13, 0, -hz * 0.74], [0.030, 0.005, hz * 0.19], 0.06, rib)
    for i, (color, point) in enumerate(metrology_points(part_type)):
        _geom(
            body,
            name + "_datum_post" + str(i),
            [point[0], point[1], -hz * 0.37],
            [0.004, 0.027],
            rib,
            type="cylinder",
            group="3",
            contype="0",
            conaffinity="0",
            mass="0",
        )
        _geom(
            body,
            name + "_inspection_" + str(i),
            point,
            [0.0065],
            color,
            type="sphere",
            group="3",
            contype="0",
            conaffinity="0",
            mass="0",
        )
    # Two coplanar colored badges on the front of the boss are seen through the
    # bay mouth by a calibrated RGB-D camera. They carry no grasping load.
    for sign in [-1, 1]:
        _geom(
            body,
            name + "_mark" + str(sign),
            [-hx - 0.0004, sign * 0.44 * hy, 0.012],
            [0.0004, 0.005, 0.008],
            p["color"],
            type="box",
            group="3",
            contype="0",
            conaffinity="0",
            mass="0",
        )


def metrology_points(part_type):
    hy = PARTS[part_type]["half"][1]
    return [
        (color, [x, y, 0.009])
        for color, x, y in [
            ((0.97, 0.18, 0.15, 1), 0.084, -0.36 * hy),
            ((0.85, 0.90, 0.11, 1), 0.084, 0.36 * hy),
            ((0.22, 0.37, 0.98, 1), 0.146, 0.0),
        ]
    ]
