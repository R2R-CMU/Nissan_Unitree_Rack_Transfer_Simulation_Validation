"""Independently compare visible physical part pixels between MuJoCo and the Blender scene."""

import argparse, json, os
from pathlib import Path

os.environ.setdefault("MUJOCO_GL", "egl")
from .blender_live import CameraRig
from .head_camera import sensor_scene_options
from .blender_priority import interactive_checkpoint
from .blender_replay import checksum
import mujoco, numpy as np
from PIL import Image, ImageDraw, ImageFont


def native_camera(renderer, model, data, qpos, camera, part, options):
    data.qpos[:] = qpos
    mujoco.mj_forward(model, data)
    ci = model.camera("dock_rgb").id
    model.cam_fovy[ci] = np.degrees(
        2 * np.arctan((36 * 9 / 16) / (2 * camera.data.lens))
    )
    data.cam_xpos[ci] = camera.location
    data.cam_xmat[ci] = np.asarray(camera.rotation_euler.to_matrix()).ravel()
    renderer.update_scene(data, camera=ci, scene_option=options)
    renderer.disable_segmentation_rendering()
    rgb = renderer.render().copy()
    renderer.enable_segmentation_rendering()
    seg = renderer.render()
    renderer.disable_segmentation_rendering()
    gids = seg[..., 0].clip(0, model.ngeom - 1)
    mask = (seg[..., 1] == int(mujoco.mjtObj.mjOBJ_GEOM)) & (
        model.geom_bodyid[gids] == part
    )
    return rgb, mask


def stats(mask):
    y, x = np.where(mask)
    return {
        "pixels": len(x),
        "bbox": [int(x.min()), int(y.min()), int(x.max()), int(y.max())]
        if len(x)
        else None,
    }


def audit(folder, output, device, yield_to_live):
    wait = interactive_checkpoint(yield_to_live)
    wait()
    rig = CameraRig(folder, device, 800, 450)
    model, data = rig.model, mujoco.MjData(rig.model)
    options = sensor_scene_options()
    renderer = mujoco.Renderer(model, height=450, width=800)
    rig.sensor_current = True
    with np.load(folder / "trajectory.npz") as tr:
        t, q, ph, units = (tr[k] for k in ("time", "qpos", "phase", "active_part"))
    stages = (
        ("Grasp", 10.1),
        ("Pull clear", 14.4),
        ("Carry", 18.7),
        ("Turn", 24.6),
        ("Place", 31.7),
        ("Released", 35.8),
    )
    title = "Recorded part transfer"
    summary = json.loads((folder / "summary.json").read_text())
    plan = summary.get("orders", [])
    if len(plan) == 1:
        order = plan[0]
        names = {
            "lh_upper_b_pillar": "B-pillar trim",
            "upper_hatch_finisher": "Upper hatch finisher",
            "back_door_finisher": "Back-door finisher",
        }
        family = names.get(order["family"], order["family"])
        title = f"{family} from S{order['source'] + 1:02d} to D{order['target'] + 1:02d}"
        stages = []
        for label, phase, fraction in (
            ("Grasp","close",.50), ("Pull clear","extract",.80),
            ("Carry","carry",.50), ("Turn","orient_payload",.50),
            ("Place","lower",.50), ("Released","withdraw",.98),
        ):
            captured = np.flatnonzero(ph == phase)
            if len(captured):
                stages.append((label,float(t[captured[round((len(captured)-1)*fraction)]])))
    if len(plan) == 3:
        labels = {
            "lh_upper_b_pillar": "B-pillar",
            "upper_hatch_finisher": "Hatch finisher",
            "back_door_finisher": "Back-door finisher",
        }
        stages = []
        accepted = sum(bool(x.get("success")) for x in summary["transfers"])
        for order, transfer in zip(plan, summary["transfers"]):
            members = np.flatnonzero(units.astype(str) == order["unit"])
            family = labels.get(order["family"], order["family"])
            if not len(members):
                continue
            selected = members[ph[members] == "carry"]
            label = "carry"
            if not len(selected):
                selected = members[ph[members] == "close"]
                if not len(selected):
                    selected = members
                label = "pickup attempt"
            stages.append((family + " · " + label, float(t[selected[len(selected)//2]])))
            if transfer.get("success"):
                released = members[ph[members] == "withdraw"]
                last = released[-1] if len(released) else members[-1]
                stages.append((family + " · placed", float(t[last])))
            else:
                stages.append((family + " · order stopped", float(t[members[-1]])))
        title = f"Three-part rack order · {accepted} of {len(plan)} placed"
    grid = Image.new("RGB", (3 * 500, 2 * 350 + 54), (234, 236, 233))
    draw = ImageDraw.Draw(grid)
    fontfile = "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf"
    face = ImageFont.truetype(fontfile, 19)
    small = ImageFont.truetype(fontfile, 13)
    stages_out = []
    for j, (label, when) in enumerate(stages):
        wait()
        i = int(np.argmin(abs(t - when)))
        name = str(units[i])
        part = model.body(name).id
        rig.pose(q[i], name)
        rig.factory_context()
        rgb = rig.image("grip")
        rig.viewport.program["mask_body"].value = part
        try:
            mask = np.asarray(rig.image("grip"))[:, :, 0] > 127
        finally:
            rig.viewport.program["mask_body"].value = -1
        native, nmask = native_camera(
            renderer, model, data, q[i], rig.camera, part, options
        )
        # The native sensor made its own GL context current.
        rig.sensor_current = True
        overlap = (mask & nmask).sum() / max(1, (mask | nmask).sum())
        stages_out.append(
            {
                "label": label,
                "time": float(t[i]),
                "phase": str(ph[i]),
                "part": name,
                "viewport": stats(mask),
                "native": stats(nmask),
                "mask_IoU": float(overlap),
                "qpos_position_m": rig.data.xpos[part].tolist(),
            }
        )
        x = (j % 3) * 500
        y = 54 + (j // 3) * 350
        grid.paste(rgb.resize((492, 277)), (x + 4, y))
        draw.text(
            (x + 9, y + 282), f"{label}     {t[i]:.1f} s", font=face, fill=(24, 31, 29)
        )
        draw.text(
            (x + 9, y + 310),
            f"{mask.sum():,} workpiece pixels  ·  MuJoCo / Blender overlap {overlap:.1%}",
            font=small,
            fill=(49, 66, 65),
        )
        if j in (1, 2, 5):
            Image.fromarray(native).save(
                output.parent / f"{output.stem}-{j}-mujoco.jpg", quality=92
            )
            rgb.save(output.parent / f"{output.stem}-{j}-blender.jpg", quality=92)
    renderer.close()
    rig.factory_context()
    rig.close()
    draw.text(
        (10, 12),
        title,
        font=ImageFont.truetype(fontfile, 26),
        fill=(23, 32, 29),
    )
    grid.save(output, quality=94)
    report = {
        "physics": summary.get("physics")
        or (summary.get("transfers") or [{}])[0].get("backend"),
        "accepted": summary.get("correctly_occupied_targets"),
        "orders_requested": summary.get("orders_requested"),
        "scene_sha256": checksum(folder / "scene.xml"),
        "trajectory_sha256": checksum(folder / "trajectory.npz"),
        "size": [800, 450],
        "method": "Independent MuJoCo visible geom-ID pass vs a binary body-ID pass from Blender scene on identical projection, with MSAA edges thresholded.",
        "render_device": rig.viewport.runtime,
        "frames": stages_out,
    }
    (output.with_suffix(".json")).write_text(json.dumps(report, indent=2) + "\n")
    print(
        json.dumps(
            [
                (a["label"], a["viewport"]["pixels"], round(a["mask_IoU"], 3))
                for a in stages_out
            ]
        )
    )


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("folder", type=Path)
    p.add_argument("image", type=Path)
    p.add_argument("--device", default="RTX 5090")
    p.add_argument("--yield-to-live", action="store_true")
    a = p.parse_args()
    audit(a.folder, a.image, a.device, a.yield_to_live)
