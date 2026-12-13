"""Attach unique, readable slot numbers to the copied racks in the MuJoCo scene."""

import xml.etree.ElementTree as ET
from pathlib import Path

LABELS = Path(__file__).with_name("cell_labels")


def label_cells(root, source_centers, target_centers):
    asset = root.find("asset")
    world = root.find("worldbody")
    for station, centers, letter, fascia in (
        ("source", source_centers, "s", "supply"),
        ("target", target_centers, "d", "assembly"),
    ):
        for bank in range(len(centers)):
            frame = next(
                (
                    b
                    for b in world.findall("body")
                    if b.get("name", "").startswith(f"{station}_b{bank}_")
                    and "frame" in b.get("name", "")
                ),
                None,
            )
            if frame is None:
                raise ValueError(f"Missing {station} frame for bank {bank + 1}")
            for geom in frame.findall("geom"):
                old = geom.get("material", "")
                if old == f"ink_{fascia}":
                    label = f"{fascia}_{bank + 1}"
                elif old in (f"ink_{letter}1", f"ink_{letter}2", f"ink_{letter}3"):
                    label = f"{letter}{bank * 3 + int(old[-1])}"
                else:
                    continue
                material = f"rack_label_{label}"
                png = LABELS / (label + ".png")
                if not png.is_file():
                    raise FileNotFoundError(f"Rack label missing: {png}")
                if asset.find(f"material[@name='{material}']") is None:
                    ET.SubElement(
                        asset, "texture", type="2d", name=material, file=str(png)
                    )
                    ET.SubElement(
                        asset,
                        "material",
                        name=material,
                        texture=material,
                        emission=".13",
                        specular=".05",
                    )
                geom.set("material", material)
