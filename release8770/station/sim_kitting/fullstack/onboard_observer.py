"""Render requested spectator angles from the scorer's latest pose on the RTX station."""
import argparse
import json
import os
from pathlib import Path
import time

from .blender_live import CameraRig, read_json, write_json
from .blender_views import VIEWS as FACTORY_VIEWS
from .head_camera import sensor_scene_options

VIEWS = (*FACTORY_VIEWS, "eye")


def watched(folder, name, now):
    try:
        return now - (folder / ("watch-" + name)).stat().st_mtime < 2.5
    except FileNotFoundError:
        return False


def run(run_dir, fps=20):
    from PIL import Image, ImageOps
    import mujoco
    run_dir = run_dir.resolve()
    folder = run_dir / "observer"
    folder.mkdir(exist_ok=True)
    parent = os.getppid()
    def active():
        return (os.getppid() == parent and not (folder / "stop").exists()
                and not (run_dir / "onboard-score.json").exists())
    while active() and not (run_dir / "scene.xml").is_file():
        time.sleep(.05)
    if not active():
        return
    width, height = 640, 360
    rig = CameraRig(run_dir, "5090", width, height, live=True)
    docking = None
    opt = sensor_scene_options()
    rendered = {}
    recent = {k: [] for k in VIEWS}
    counts = {k: 0 for k in VIEWS}
    first_wall, first_sim = {}, {}
    last_source = None
    try:
        while active():
            start = time.monotonic()
            now = time.time()
            choices = [name for name in VIEWS if watched(folder, name, now)]
            if not choices:
                time.sleep(.08)
                continue
            pose = read_json(folder / "pose.json")
            if not pose or now-pose["wall_s"] > 1.5:
                time.sleep(.025)
                continue
            seq = pose["sequence"]
            choices = [name for name in choices if rendered.get(name) != seq]
            if not choices:
                time.sleep(.008)
                continue
            if last_source != seq:
                rig.pose(pose["qpos"], pose["unit"])
                last_source = seq
            factory = tuple(k for k in choices if k != "eye")
            frames = rig.factory_images(factory) if factory else {}
            if "eye" in choices:
                if docking is None:
                    docking = mujoco.Renderer(rig.model, height=360, width=480)
                docking._gl_context.make_current()
                rig.sensor_current = True
                mujoco.mj_comPos(rig.model, rig.data)
                mujoco.mj_camlight(rig.model, rig.data)
                docking.update_scene(rig.data, camera="dock_rgb", scene_option=opt)
                frames["eye"] = ImageOps.pad(Image.fromarray(docking.render()),
                                             (width, height), color=(21, 27, 30))
            for name, image in frames.items():
                dest = folder / f"{name}-{seq}.jpg"
                tmp = dest.with_suffix(".tmp")
                image.save(tmp, "JPEG", quality=85)
                tmp.replace(dest)
                stamp = time.time()
                counts[name] += 1
                first_wall.setdefault(name, stamp)
                first_sim.setdefault(name, pose["sim_s"])
                write_json(folder / (name+".json"), dict(file=dest.name,
                    seq=seq,sim_s=pose["sim_s"],phase=pose["phase"],capture_wall_s=pose["wall_s"],
                    published_s=stamp,count=counts[name],first_wall_s=first_wall[name],
                    first_sim_s=first_sim[name]))
                rendered[name] = seq
                recent[name].append(dest)
                if len(recent[name]) > 3:
                    recent[name].pop(0).unlink(missing_ok=True)
            time.sleep(max(0, 1/fps - (time.monotonic()-start)))
    finally:
        if docking is not None:
            docking.close()
        rig.close()
        write_json(folder / "summary.json", dict(frames_published=counts))


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run",type=Path)
    run(parser.parse_args().run)
