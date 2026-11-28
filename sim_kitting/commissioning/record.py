"""Record two synchronized MuJoCo cameras and the control state for one complete order."""

import argparse
import json
import math
from pathlib import Path
import shutil

import imageio_ffmpeg
import numpy as np
from PIL import Image, ImageDraw, ImageFont
from ..kitting_sim import KittingSim

HERE = Path(__file__).resolve().parents[1]
PHASES = [
    ("Locate the source part", ("ready", "navigate_source", "approach")),
    ("Reach in and grip", ("enter_source", "reach", "close_hand")),
    (
        "Pull clear of the cart",
        ("unseat", "lift_from_tote", "retract_source", "lift_clear", "lift"),
    ),
    ("Carry across the aisle", ("carry",)),
    ("Insert into the rack", ("preplace", "insert_target", "place", "release")),
    (
        "Verify the slot",
        (
            "clear_grasp_boss",
            "retract_target",
            "clear_fixture",
            "verify_placement",
            "return_home",
            "completed",
        ),
    ),
]


def font(px, bold=False):
    names = [
        "/System/Library/Fonts/Supplemental/Arial Bold.ttf"
        if bold
        else "/System/Library/Fonts/Supplemental/Arial.ttf",
        "DejaVuSans-Bold.ttf" if bold else "DejaVuSans.ttf",
    ]
    for name in names:
        try:
            return ImageFont.truetype(name, px)
        except OSError:
            continue
    return ImageFont.load_default(size=px)


def record(
    out, workcell="industrial", part_type="air_duct", seed=715, source=1, target=2
):
    out = Path(out)
    out.mkdir(parents=True, exist_ok=True)
    sim = KittingSim(
        workcell=workcell,
        part_type=part_type,
        source_slot=source,
        target_slot=target,
        seed=seed,
        stock=[
            {"rack": "source", "slot": slot, "part_type": name}
            for slot, name in zip(
                [j for j in range(3) if j != source], ["a_pillar_trim", "sill_trim"]
            )
        ],
    )
    fps = 12.5
    stem = "open-tote-transfer" if workcell == "open_tote" else "rack-transfer"
    if part_type == "ribbed_cover":
        stem = "ribbed-cover-transfer"
    video = out / (stem + ".mp4")
    temp = out / (stem + ".partial.mp4")
    writer = imageio_ffmpeg.write_frames(
        str(temp),
        size=(1280, 720),
        fps=fps,
        codec="libx264",
        quality=8,
        macro_block_size=1,
        output_params=["-movflags", "+faststart"],
        ffmpeg_log_level="error",
    )
    writer.send(None)
    fsmall, flabel, fbody, ftitle = (
        font(20),
        font(20, True),
        font(28, True),
        font(41, True),
    )
    stage = 0
    saved = False
    sim.command("start")
    try:
        for i in range(800):
            state = sim.snapshot()
            phase = state["phase"]
            stage = next(
                (j for j, (_, items) in enumerate(PHASES) if phase in items), stage
            )
            wide = "factory_view"
            close = (
                "rack_view"
                if stage < 2
                else "hand_view"
                if stage <= 3
                else "loading_view"
            )
            if stage == 5 and phase in ("return_home", "completed"):
                close = "loading_view"
            w = Image.fromarray(sim.render(800, 480, wide)).resize(
                (800, 480), Image.Resampling.LANCZOS
            )
            detail = Image.fromarray(sim.render(800, 480, close))
            if close == "hand_view":
                detail = detail.crop((120, 70, 720, 430))
            detail = detail.resize((414, 254), Image.Resampling.LANCZOS)
            sheet = Image.new("RGB", (1280, 720), (245, 246, 242))
            d = ImageDraw.Draw(sheet)
            d.text(
                (25, 18),
                "Reel to Real   /   Factory simulation",
                font=flabel,
                fill="#41665d",
            )
            d.text((24, 45), "Automotive rack sequencing", font=ftitle, fill="#172a28")
            d.text(
                (1252, 60),
                f"{state['sim_time']:05.1f} s",
                font=fbody,
                fill="#243a36",
                anchor="ra",
            )
            sheet.paste(w, (24, 108))
            sheet.paste(detail, (842, 108))
            d.text(
                (842, 370),
                {
                    "rack_view": "Supply cart",
                    "hand_view": "Dex3 hand",
                    "loading_view": "Sequencing rack",
                }[close],
                font=flabel,
                fill="#355c51",
            )
            d.text(
                (842, 418),
                part_type.replace("_", " ").capitalize(),
                font=ftitle,
                fill="#172a28",
            )
            d.text(
                (842, 481),
                f"Supply slot {source + 1}   →   Rack slot {target + 1}",
                font=fsmall,
                fill="#243c37",
            )
            d.text((842, 525), "Finger contact", font=fsmall, fill="#47605a")
            d.text(
                (1250, 525),
                "Yes" if state["gripper_contact"] else "No",
                font=flabel,
                fill="#203d35",
                anchor="ra",
            )
            d.text((842, 559), "Grasp attempts", font=fsmall, fill="#47605a")
            d.text(
                (1250, 559),
                str(state["attempts"]),
                font=flabel,
                fill="#203d35",
                anchor="ra",
            )
            d.text((24, 607), f"{stage + 1} / 6", font=flabel, fill="#37695c")
            d.text(
                (103, 597),
                (
                    "Lift above the tote"
                    if stage == 2 and workcell == "open_tote"
                    else PHASES[stage][0]
                ),
                font=ftitle,
                fill="#172a28",
            )
            for j in range(6):
                x = 24 + j * 207
                d.rectangle(
                    (x, 678, x + 191, 686), fill="#368970" if j <= stage else "#cdd9d1"
                )
            frame = np.ascontiguousarray(np.asarray(sheet))
            writer.send(frame)
            if not saved and phase == "carry" and sim._phase_elapsed > 2:
                sheet.save(out / (stem + ".jpg"), quality=92)
                saved = True
            if state["status"] != "running":
                for _ in range(math.ceil(fps)):
                    writer.send(frame)
                break
            sim.step(0.08)
        final = sim.truth()
        error = math.dist(final["part_xyz"], final["target_xyz"])
        evidence = {
            "workcell": workcell,
            "part_type": part_type,
            "status": sim.status,
            "seed": sim.seed,
            "target_slot": sim.target_slot,
            "cycle_s": state["cycle_time_s"],
            "release_error_mm": round(error * 1000, 2),
            "released": final["released"],
            "video_rate": "1 simulated second per playback second",
            "events": sim.events,
        }
    finally:
        writer.close()
        sim.close()
    if not (evidence["status"] == "completed" and error <= 0.05 and final["released"]):
        raise RuntimeError(
            f"Recorded trial did not finish: {evidence['status']}, {error:.3f} m"
        )
    temp.replace(video)
    (out / (stem + ".json")).write_text(json.dumps(evidence, indent=2) + "\n")
    print(video, evidence["cycle_s"], evidence["release_error_mm"])


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--out", type=Path, default=HERE / "media")
    p.add_argument(
        "--workcell", choices=["industrial", "open_tote"], default="industrial"
    )
    p.add_argument("--part", default="air_duct")
    p.add_argument("--seed", type=int, default=715)
    p.add_argument("--source", type=int, choices=range(3), default=1)
    p.add_argument("--target", type=int, choices=range(3), default=2)
    args = p.parse_args()
    record(args.out, args.workcell, args.part, args.seed, args.source, args.target)
