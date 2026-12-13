"""Visible shop-floor context for the automotive sorting cell (SI meters)."""

from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np

LABELS = Path(__file__).parent / "labels"
STEEL = (0.68, 0.72, 0.70)
FRAME = (0.82, 0.84, 0.80)
DARK = (0.105, 0.13, 0.14)
FOAM = (0.16, 0.18, 0.185)
BLUE = (0.12, 0.36, 0.52)
AMBER = (0.82, 0.59, 0.14)


def numbers(values):
    return " ".join(f"{n:.6f}" for n in values)


def body(parent, name, pos):
    return ET.SubElement(parent, "body", name=name, pos=numbers(pos))


def shape(parent, kind, pos, size, color, **attrs):
    return ET.SubElement(
        parent,
        "geom",
        type=kind,
        pos=numbers(pos),
        size=numbers(size),
        rgba=numbers((*color, 1)),
        contype="0",
        conaffinity="0",
        group="2",
        **attrs,
    )


def box(parent, pos, half, color, **attrs):
    return shape(parent, "box", pos, half, color, **attrs)


def beam(parent, one, two, radius, color):
    return ET.SubElement(
        parent,
        "geom",
        type="capsule",
        fromto=numbers([*one, *two]),
        size=str(radius),
        rgba=numbers((*color, 1)),
        contype="0",
        conaffinity="0",
        group="2",
    )


def caster(parent, x, y):
    # All production carts are docked while a transfer is active.
    box(parent, (x, y, 0.158), (0.038, 0.035, 0.047), STEEL)
    for dz, radius, thickness, color in [
        (0.085, 0.078, 0.023, (0.13, 0.17, 0.18)),
        (0.085, 0.057, 0.025, BLUE),
        (0.085, 0.022, 0.027, STEEL),
    ]:
        shape(
            parent,
            "cylinder",
            (x, y, dz),
            (radius, thickness),
            color,
            euler="1.570796 0 0",
        )


def decal(parent, asset, text, pos, width, height):
    # Quads face the aisle (-X). U increases toward -Y as seen from the aisle.
    stem = text.lower()
    if asset.find(f"./texture[@name='decal_{stem}']") is None:
        ET.SubElement(
            asset,
            "texture",
            name="decal_" + stem,
            type="2d",
            file=str(LABELS / (stem + ".png")),
        )
        ET.SubElement(
            asset,
            "material",
            name="ink_" + stem,
            texture="decal_" + stem,
            emission=".13",
            specular=".05",
        )
    mesh = "plate_" + stem
    if asset.find(f"./mesh[@name='{mesh}']") is None:
        # Add a thin backing for a nondegenerate convex hull in MuJoCo.
        verts = [
            (0, width / 2, -height / 2),
            (0, -width / 2, -height / 2),
            (0, -width / 2, height / 2),
            (0, width / 2, height / 2),
            (0.0008, 0, 0),
        ]
        ET.SubElement(
            asset,
            "mesh",
            name=mesh,
            vertex=numbers(v for pt in verts for v in pt),
            texcoord="0 1 1 1 1 0 0 0 .5 .5",
            face="0 1 2 0 2 3 0 4 1 1 4 2 2 4 3 3 4 0",
        )
    ET.SubElement(
        parent,
        "geom",
        type="mesh",
        mesh=mesh,
        pos=numbers(pos),
        material="ink_" + stem,
        contype="0",
        conaffinity="0",
        group="2",
    )


def mobile_base(parent, rack_x, width, deep=0.26):
    x0 = rack_x + 0.05
    box(parent, (x0, 0, 0.225), (deep, width, 0.045), DARK)
    box(parent, (x0, 0, 0.286), (deep - 0.008, width - 0.01, 0.025), FRAME)
    for x in (x0 - deep + 0.062, x0 + deep - 0.062):
        for y in (-width + 0.078, width - 0.078):
            caster(parent, x, y)


def stock_trolley(parent, x, y, angle=0):
    cart = body(parent, "staging_" + str(len(parent)), (x, y, 0))
    cart.set("euler", f"0 0 {angle}")
    mobile_base(cart, 0, 0.53, 0.33)
    box(cart, (0.06, 0, 0.51), (0.322, 0.52, 0.204), FRAME)
    box(cart, (0.06, 0, 0.733), (0.322, 0.52, 0.019), STEEL)
    for yslot in np.linspace(-0.4, 0.4, 6):
        box(cart, (0.05, yslot, 0.815), (0.215, 0.011, 0.075), FOAM, euler="0 .09 0")
    box(cart, (-0.265, 0, 0.38), (0.008, 0.43, 0.024), DARK)
    for yslot in (-0.51, 0.51):
        beam(cart, (-0.24, yslot, 0.7), (-0.24, yslot, 0.89), 0.012, STEEL)


def add_factory_details(world, asset, rack_x, shelf_z, dest_y, slot_pitch):
    # A uniform epoxy surface and expansion seams keep a reliable sense of scale.
    ground = asset.find("material[@name='ground']")
    if ground is not None:
        ground.attrib.pop("texture", None)
        ground.set("rgba", ".46 .50 .51 1")
        ground.set("reflectance", ".035")
        ground.set("specular", ".25")
        ground.set("shininess", ".35")
    floor = world.find("geom[@name='floor']")
    if floor is not None:
        floor.set("size", "20 20 .1")
    hall = body(world, "assembly_hall", (0, 0, 0))
    for y in np.arange(-8, 9, 2.4):
        box(hall, (0.7, y, 0.001), (6.5, 0.003, 0.0007), (0.31, 0.34, 0.35))
    for x in [-3, -0.98, 0.82, 3.1, 5.4]:
        box(hall, (x, 0, 0.001), (0.003, 8, 0.0007), (0.31, 0.34, 0.35))
    for x in [-0.97, 0.78]:
        box(hall, (x, 0.45, 0.0018), (0.012, 2.10, 0.0007), (0.91, 0.71, 0.20))
    for y in [-0.62, dest_y + 0.62]:
        box(hall, (0.41, y, 0.0018), (0.37, 0.014, 0.0008), (0.91, 0.71, 0.20))
    ET.SubElement(
        world,
        "light",
        name="aisle_fill",
        directional="true",
        dir=".65 -.15 -.72",
        diffuse=".19 .20 .21",
        ambient=".11 .115 .12",
        specular=".03 .03 .03",
        castshadow="false",
    )
    # Production building, repetitive steel bays and high windows behind the cell.
    box(hall, (4.5, 0, 1.95), (0.065, 8, 1.95), (0.73, 0.75, 0.73))
    box(hall, (4.425, 0, 1.0), (0.012, 8, 0.075), (0.34, 0.39, 0.38))
    for y in [-6, -3, 0, 3, 6]:
        box(hall, (4.39, y, 2.84), (0.012, 1.27, 0.42), (0.54, 0.66, 0.70))
        box(hall, (3.78, y, 2.0), (0.085, 0.09, 2.0), (0.73, 0.75, 0.72))
        box(hall, (0.4, y, 3.88), (3.46, 0.076, 0.09), (0.68, 0.70, 0.69))
        box(hall, (0.3, y + 0.11, 3.7), (2.85, 0.035, 0.018), (0.94, 0.96, 0.92))
        beam(hall, (3.72, y, 3.38), (3.12, y, 3.85), 0.038, STEEL)
        for dy in (-0.9, -0.28, 0.34, 0.94):
            box(hall, (4.39, y + dy, 2.84), (0.018, 0.018, 0.43), FRAME)
    # Service conduits and waist-high production windows break up the long backing wall.
    for h in (2.03, 2.09):
        beam(hall, (4.31, -7.8, h), (4.31, 7.8, h), 0.011, (0.50, 0.56, 0.55))
    for y in (-4.6, -1.8, 1.1, 4.1):
        box(hall, (4.38, y, 1.44), (0.018, 0.73, 0.29), (0.31, 0.42, 0.44))
        for dy in (-0.72, 0, 0.72):
            box(hall, (4.35, y + dy, 1.44), (0.016, 0.013, 0.30), FRAME)
        box(hall, (4.34, y, 1.15), (0.028, 0.74, 0.011), STEEL)
    for x in (1.7, 2.6):
        box(hall, (x, 0, 3.85), (0.03, 8, 0.045), STEEL)
    for x, y, a in [
        (2.3, -2.5, 0.13),
        (2.6, -0.75, 0),
        (2.9, 1.2, -0.18),
        (2.35, 3.0, 0),
        (1.4, 4.6, 0),
    ]:
        stock_trolley(hall, x, y, a)
    # Source tote has an enclosed skirt. Destination dolly has exposed frame,
    # extra rows of parked dunnage and a top rail above the reachable live row.
    for dest in [False, True]:
        cart = body(
            world,
            "sequencing_dolly_frame" if dest else "supply_cart_frame",
            (0, dest_y if dest else 0, 0),
        )
        half = slot_pitch * 1.5 + 0.033
        mobile_base(cart, rack_x, half, 0.21)
        rear = rack_x + 0.21
        front = rack_x - 0.102
        upper = shelf_z + 0.35 if dest else shelf_z + 0.145
        for y in (-half, half):
            for x in (rear, front):
                box(
                    cart,
                    (x, y, (upper + 0.308) / 2),
                    (0.015, 0.014, (upper - 0.308) / 2),
                    FRAME,
                )
            box(
                cart,
                ((front + rear) / 2, y, upper),
                ((rear - front) / 2 + 0.014, 0.016, 0.014),
                STEEL,
            )
        if dest:
            for z in (0.41, 0.595, 0.765):
                box(cart, (rack_x + 0.055, 0, z), (0.15, half, 0.013), FRAME)
                for y in np.linspace(-half + 0.038, half - 0.038, 7):
                    box(
                        cart,
                        (rack_x + 0.06, y, z + 0.069),
                        (0.135, 0.009, 0.056),
                        FOAM,
                        euler="0 -.08 0",
                    )
            box(
                cart,
                (rear + 0.01, 0, (upper + 0.31) / 2),
                (0.012, half, (upper - 0.31) / 2),
                (0.56, 0.60, 0.60),
            )
        else:
            box(
                cart,
                (front + 0.012, 0, 0.58),
                (0.012, half - 0.017, 0.22),
                (0.76, 0.78, 0.73),
            )
            for y in (-half, half):
                box(
                    cart,
                    (rack_x + 0.04, y, 0.58),
                    (0.14, 0.008, 0.22),
                    (0.77, 0.79, 0.75),
                )
            box(cart, (front - 0.004, 0, 0.405), (0.008, half, 0.027), DARK)
        for j in range(3):
            y = (j - 1) * slot_pitch
            decal(
                cart,
                asset,
                ("D" if dest else "S") + str(j + 1),
                (front - 0.006, y, shelf_z - 0.027),
                0.095,
                0.04,
            )
        if dest:
            box(cart, (front, 0, upper), (0.013, half, 0.035), FRAME)
        decal(
            cart,
            asset,
            "ASSEMBLY" if dest else "SUPPLY",
            (front - 0.019, 0, upper if dest else 0.621),
            0.33,
            0.066,
        )

    def camera(name, pos, target, fovy):
        direction = np.asarray(target) - np.asarray(pos)
        direction /= np.linalg.norm(direction)
        right = np.cross(direction, [0, 0, 1])
        right /= np.linalg.norm(right)
        up = np.cross(right, direction)
        ET.SubElement(
            world,
            "camera",
            name=name,
            pos=numbers(pos),
            xyaxes=numbers([*right, *up]),
            fovy=str(fovy),
        )

    camera(
        "factory_view", (-2.95, dest_y + 0.98, 1.53), (0.15, dest_y * 0.48, 0.80), 37
    )
    camera("carry_view", (0.23, -2.35, 1.49), (-0.12, dest_y * 0.46, 0.81), 37)
