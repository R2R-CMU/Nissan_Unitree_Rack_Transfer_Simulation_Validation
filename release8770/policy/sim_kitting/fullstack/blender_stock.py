"""Show the three order families as they sit in the recorded supply rack."""

import argparse
import json
import subprocess
import sys
import tempfile
from pathlib import Path

from PIL import Image, ImageDraw, ImageFont

FAMILIES = {
    "lh_upper_b_pillar": "Left upper B-pillar trim",
    "upper_hatch_finisher": "Upper hatch finisher",
    "back_door_finisher": "Back-door finisher",
}


def font(size, bold=False):
    for path in (
        "/System/Library/Fonts/HelveticaNeue.ttc",
        "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf",
    ):
        if Path(path).exists():
            return ImageFont.truetype(
                path, size, index=1 if bold and path.endswith(".ttc") else 0
            )
    return ImageFont.load_default(size=size)


def stock_plate(scene, trace, filename):
    summary = json.loads((trace.parent / "summary.json").read_text())
    chosen = {}
    for order in summary["orders"]:
        if order["family"] in FAMILIES:
            chosen.setdefault(order["family"], order)
    if set(chosen) != set(FAMILIES):
        raise ValueError(
            "A presentation of all three families requires an order containing each family."
        )
    page = Image.new("RGB", (1500, 540), (242, 242, 236))
    ink = (25, 34, 37)
    quiet = (71, 83, 84)
    draw = ImageDraw.Draw(page)
    draw.text((28, 18), "Parts in the supply rack", fill=ink, font=font(33, True))
    draw.text(
        (1471, 33),
        "MUJOCO STATE AT 0.0 s     /     BLENDER CYCLES",
        fill=quiet,
        font=font(14),
        anchor="rt",
    )
    rendered = []
    with tempfile.TemporaryDirectory() as temp:
        for col, (family, label) in enumerate(FAMILIES.items()):
            order = chosen[family]
            frame = Path(temp) / (family + ".jpg")
            subprocess.run(
                [
                    sys.executable,
                    "-m",
                    "sim_kitting.fullstack.blender_replay",
                    "--trace",
                    str(trace),
                    "--scene",
                    str(scene),
                    "--output",
                    str(frame),
                    "--camera",
                    "stock",
                    "--focus-part",
                    order["unit"],
                    "--still",
                    "0",
                    "--width",
                    "816",
                    "--height",
                    "608",
                    "--samples",
                    "20",
                ],
                check=True,
            )
            lower_x = 28 + col * 487
            with Image.open(frame) as photo:
                page.paste(
                    photo.resize((472, 351), Image.Resampling.LANCZOS), (lower_x, 77)
                )
            draw.text((lower_x, 441), label, font=font(23, True), fill=ink)
            draw.text(
                (lower_x, 476),
                f"Supply slot S{order['source'] + 1}",
                font=font(17),
                fill=quiet,
            )
            rendered.append(
                json.loads(frame.with_suffix(".jpg.render.json").read_text())
            )
    draw.text(
        (28, 515),
        "Rigid trim proxies with a grasp tab and three tracking markers, shown under an inspection light. Factory dimensions are unmeasured.",
        font=font(15),
        fill=quiet,
    )
    filename.parent.mkdir(parents=True, exist_ok=True)
    page.save(filename, quality=94, subsampling=0)
    filename.with_suffix(".render.json").write_text(
        json.dumps(
            {
                "source": "Recorded initial state in the supply rack",
                "families": chosen,
                "renders": rendered,
            },
            indent=2,
        )
        + "\n"
    )


if __name__ == "__main__":
    args = argparse.ArgumentParser(description=__doc__)
    for name in ("scene", "trace", "output"):
        args.add_argument("--" + name, type=Path, required=True)
    opt = args.parse_args()
    stock_plate(opt.scene, opt.trace, opt.output)
