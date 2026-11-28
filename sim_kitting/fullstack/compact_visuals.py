"""Dress the compact supplier rack and the sequencing dolly from the recorded layout.

The caller supplies the load-bearing dividers, shelves and marker positions. All
decorative geoms are fixed to their rack. Coordinates are local, +X into a cell.
"""

import xml.etree.ElementTree as ET
from pathlib import Path

from ..physics.factory_visuals import box, numbers, shape

ASSETS = Path(__file__).with_name("cell_labels")
STEEL = (0.56, 0.60, 0.59)
DARK_STEEL = (0.30, 0.34, 0.34)
TIRE = (0.12, 0.135, 0.14)
ROLL = (0.28, 0.32, 0.31)
SOURCE_COAT = (0.71, 0.73, 0.69)
TARGET_COAT = (0.34, 0.42, 0.40)
WEBBING = (0.16, 0.18, 0.18)
LINER = (0.42, 0.44, 0.42)
MOUTH = 0.273
REAR = 0.64


def name(station, item):
    return f"compact_{station}_{item}"


def decal(asset, body, station, label, pos, width, height, quat=None):
    mat = "rack_label_" + label
    if asset.find(f"material[@name='{mat}']") is None:
        png = ASSETS / (label + ".png")
        if not png.is_file():
            raise FileNotFoundError(png)
        ET.SubElement(asset, "texture", type="2d", name=mat, file=str(png))
        ET.SubElement(
            asset, "material", name=mat, texture=mat, specular=".12", emission=".035"
        )
    mesh = f"compact_decal_{round(width * 1000)}_{round(height * 1000)}"
    if asset.find(f"mesh[@name='{mesh}']") is None:
        verts = [
            (0, width / 2, -height / 2),
            (0, -width / 2, -height / 2),
            (0, -width / 2, height / 2),
            (0, width / 2, height / 2),
            (0.0006, 0, 0),
        ]
        ET.SubElement(
            asset,
            "mesh",
            name=mesh,
            vertex=numbers(n for pt in verts for n in pt),
            texcoord="0 1 1 1 1 0 0 0 .5 .5",
            face="0 1 2 0 2 3 0 4 1 1 4 2 2 4 3 3 4 0",
        )
    attrs = {
        "type": "mesh",
        "mesh": mesh,
        "pos": numbers(pos),
        "material": mat,
        "group": "2",
        "contype": "0",
        "conaffinity": "0",
    }
    if quat:
        attrs["quat"] = numbers(quat)
    return ET.SubElement(body, "geom", **attrs)


def caster(body, x, y, sign, station, code):
    # Fixed in the photographed docking pose, with a fork and brake lever.
    for desc, z, r, thick, rgb in (
        ("tire", 0.079, 0.074, 0.022, TIRE),
        ("rim", 0.079, 0.047, 0.0235, ROLL),
        ("axle", 0.079, 0.013, 0.0295, STEEL),
    ):
        shape(
            body,
            "cylinder",
            (x, y, z),
            (r, thick),
            rgb,
            quat=".70710678 .70710678 0 0",
            name=name(station, f"{desc}_{code}"),
        )
    for side in (-1, 1):
        box(
            body,
            (x + 0.011, y + side * 0.027, 0.119),
            (0.017, 0.003, 0.046),
            STEEL,
            euler="0 .19 0",
        )
    box(body, (x + 0.02, y, 0.166), (0.039, 0.034, 0.006), DARK_STEEL)
    box(
        body,
        (x - 0.042, y + sign * 0.022, 0.123),
        (0.029, 0.011, 0.004),
        STEEL,
        euler="0 -.26 0",
    )


def rack(asset, body, station, floors, pitch, roof):
    target = station == "target"
    half = 2.5 * pitch
    outer = half + 0.024
    plate = TARGET_COAT if target else SOURCE_COAT
    front, rear = MOUTH - 0.007, REAR + 0.017
    depth, xc = (rear - front) / 2, (rear + front) / 2
    for edge, x in enumerate((front, rear)):
        for side, sign in enumerate((-1, 1)):
            y = sign * outer
            box(
                body,
                (x, y, (roof + 0.191) / 2),
                (0.014, 0.017, (roof - 0.191) / 2),
                plate,
                name=name(station, f"upright_{edge}_{side}"),
            )
            caster(
                body,
                x + (0.046 if edge == 0 else -0.049),
                y - sign * 0.072,
                sign,
                station,
                f"{edge}_{side}",
            )
        for level, z in enumerate((0.190, roof + 0.015)):
            box(
                body,
                (x, 0, z),
                (0.020, outer + 0.019, 0.022),
                plate,
                name=name(station, f"crossmember_{edge}_{level}"),
            )
    for side, sign in enumerate((-1, 1)):
        y = sign * outer
        for level, z in enumerate((0.190, 0.235, roof + 0.015)):
            box(
                body,
                (xc, y, z),
                (depth, 0.016, 0.018),
                plate,
                name=name(station, f"side_rail_{side}_{level}"),
            )
        # The exterior lies outside the modeled pocket walls.
        side_height = (roof - 0.245) / 2
        box(
            body,
            (xc, y, (roof + 0.245) / 2),
            (depth - 0.012, 0.005, side_height),
            STEEL if target else (0.50, 0.52, 0.50),
            name=name(
                station, f"checker_plate_{side}" if target else f"side_canvas_{side}"
            ),
        )
        if target:
            quat = (0.70710678, 0, 0, 0.70710678 if sign < 0 else -0.70710678)
            decal(
                asset,
                body,
                station,
                "pressed_checker",
                (xc, y + sign * 0.0056, (roof + 0.245) / 2),
                2 * (depth - 0.016),
                2 * (side_height - 0.005),
                quat,
            )
            for i, z in enumerate((0.31, 0.60, 0.90, 1.19, roof - 0.06)):
                for x in (front + 0.029, rear - 0.025):
                    shape(
                        body,
                        "cylinder",
                        (x, y + sign * 0.009, z),
                        (0.0062, 0.003),
                        DARK_STEEL,
                        quat=".70710678 .70710678 0 0",
                    )
        else:
            for z in (floors[-1] - 0.050, roof - 0.085):
                box(
                    body,
                    (xc, y + sign * 0.006, z),
                    (depth - 0.012, 0.003, 0.007),
                    WEBBING,
                )
    # A low returnable carrier tray and reinforced lower frame keep wheels in sight.
    box(body, (xc, 0, 0.217), (depth - 0.012, outer - 0.012, 0.014), STEEL)
    box(body, (front + 0.018, 0, 0.237), (0.006, outer - 0.015, 0.017), DARK_STEEL)
    for row, floor in enumerate(floors):
        for col in range(5):
            y = (col - 2) * pitch
            # A thin sewn binding stays below the support surface at each mouth.
            shade = LINER if target else WEBBING
            box(
                body,
                (MOUTH - 0.001, y, floor - 0.012),
                (0.005, pitch / 2 - 0.005, 0.007),
                shade,
                name=name(station, f"bound_hem_{row}_{col}"),
            )
            label = f"pocket_{'d' if target else 's'}{row * 5 + col + 1:02}"
            decal(
                asset,
                body,
                station,
                label,
                (MOUTH - 0.007, y, floor - 0.010),
                0.060 if target else 0.053,
                0.023,
            )
    sign = "compact_assembly" if target else "compact_supplier"
    decal(
        asset,
        body,
        station,
        sign,
        (front - 0.021, 0, roof + 0.013),
        0.48 if target else 0.41,
        0.040,
    )
    # A modest cloth apron lives below the lowest active opening rather than
    # inventing extra slots our robot cannot service.
    h = floors[-1] - 0.270
    if h > 0:
        box(
            body,
            (front + 0.017, 0, 0.267 + h / 2),
            (0.004, half - 0.002, h / 2),
            (0.34, 0.37, 0.36) if target else (0.345, 0.36, 0.36),
            name=name(station, "woven_apron"),
        )
        for sign in (-1, 1):
            box(
                body,
                (front + 0.012, sign * (half - 0.008), 0.267 + h / 2),
                (0.004, 0.007, h / 2),
                WEBBING,
            )
        for z in (0.284, floors[-1] - 0.027):
            box(body, (front + 0.012, 0, z), (0.004, half - 0.008, 0.004), WEBBING)


def style_racks(root, source_body, target_body):
    """Add fixed visual detail; source and target are MJCF body elements."""
    asset = root.find("asset")
    rack(asset, source_body, "source", (1.067, 0.873, 0.679), 0.310, 1.25)
    rack(asset, target_body, "target", (1.181, 0.873, 0.565), 0.225, 1.48)
