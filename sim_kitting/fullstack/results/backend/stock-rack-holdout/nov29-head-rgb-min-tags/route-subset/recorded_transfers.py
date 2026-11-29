"""Extract two complete 13-tag D08 trials from the recordings used on the team station."""
import argparse
from hashlib import sha256
from io import BytesIO
import json
from pathlib import Path
import subprocess

from PIL import Image, ImageDraw, ImageFont


STUDY = Path(__file__).resolve().parent
RUNS = [
    (2554518947, "Previously tested start", [8.8, 14.2, 20.2, 40.1]),
    (2071254244, "New start", [9.2, 14.8, 18.7, 83.9]),
]
VIEWS = ["Robot head at pickup", "Right hand leaving the rack", "Carry between racks", "After release"]


def read(path):
    return json.loads(path.read_text())


def add_text(draw, xy, content, size, bold=False, color="#1c2b32"):
    font = ImageFont.truetype("DejaVuSans" + ("-Bold" if bold else "") + ".ttf", size)
    draw.text(xy, content, font=font, fill=color)


def camera_frame(folder, manifest, camera, seconds):
    entry = manifest["views"][camera]
    path = folder / "recordings-final" / entry["file"]
    assert sha256(path.read_bytes()).hexdigest() == entry["sha256"]
    timestamp = round(seconds * 25) / 25
    frame = subprocess.check_output(["ffmpeg", "-v", "error", "-threads", "1", "-ss", str(timestamp),
                                     "-i", str(path), "-frames:v", "1", "-f", "image2pipe", "-c:v", "png", "pipe:1"])
    image = Image.open(BytesIO(frame)).convert("RGB")
    assert image.size == (768, 486)
    return image.crop((0, 0, 768, 432)), {
        "camera": camera, "time_s": timestamp, "source": str(path.relative_to(folder)),
        "source_sha256": entry["sha256"], "crop_xyxy": [0, 0, 768, 432],
    }


def build(runs):
    canvas = Image.new("RGB", (1760, 800), "#f8f8f4")
    draw = ImageDraw.Draw(canvas)
    add_text(draw, (34, 18), "One head camera and 13 rack tags", 40, True)
    add_text(draw, (36, 75), "Left upper B-pillar   /   Source 08 to destination 08   /   Two starting poses", 23)
    for column, title in enumerate(VIEWS):
        add_text(draw, (36 + 425 * column, 122), title, 22, True)
    proof = []
    for row, (seed, name, times) in enumerate(RUNS):
        folder = runs / f"stock-route-sparse-bk-{seed}-head-rgb-s08"
        score = read(folder / "onboard-score.json")
        manifest = read(folder / "recordings-final/film-views.json")
        run_hash = score["provenance"]["trajectory_sha256"]
        assert read(folder / "recordings-final/film-verified.json")["trace_sha256"] == manifest["trajectory_sha256"] == run_hash
        result = score["by_order"][0]
        assert result["source"] == result["destination"] == 8 and result["physically_released"]
        assert (result["accepted"], result["drop"], result["operator_intervention"]) == ((True, False, False) if row == 0 else (False, True, True))
        outcome = "Placed without help" if result["accepted"] else "Dropped and needed help"
        y = 167 + row * 301
        add_text(draw, (36, y), f"{name}   /   {outcome}   /   {score['sim_seconds']:.2f} s", 23, True,
                 "#205950" if result["accepted"] else "#904025")
        exposures = read(folder / "sensors/exposures.json")
        shot = min(exposures, key=lambda s: abs(s["t"] - times[0]))
        rgb = Image.open(folder / "sensors" / shot["rgb"]).convert("RGB")
        assert sha256(rgb.tobytes()).hexdigest() == shot["rgb_sha256"]
        frames = [(rgb, {"camera": "policy-head", "time_s": shot["t"], "source": "sensors/" + shot["rgb"],
                          "original_rgb_sha256": shot["rgb_sha256"]})]
        frames.extend(camera_frame(folder, manifest, camera, t) for camera, t in zip(["grip", "wide", "grip"], times[1:]))
        for i, (image, provenance) in enumerate(frames):
            x = 36 + 425 * i
            canvas.paste(image.resize((416, 234), Image.Resampling.LANCZOS), (x, y + 38))
            camera = ["Head RGB", "Grip camera", "Wide view", "Grip camera"][i]
            add_text(draw, (x, y + 273), f"{camera}   {provenance['time_s']:.2f} s", 16, color="#4b6062")
            proof.append({"run": folder.name, "trajectory_sha256": run_hash, **provenance})
    add_text(draw, (36, 767), "The first column shows the actual camera input. The other views replay the same simulated motion in Blender.", 19)
    canvas.save(STUDY / "D08-recorded-transfers.jpg", quality=92, subsampling=0)
    (STUDY / "D08-recorded-transfers.json").write_text(json.dumps(proof, indent=2) + "\n")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("runs", type=Path)
    build(parser.parse_args().runs)
