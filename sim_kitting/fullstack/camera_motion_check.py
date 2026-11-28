"""Verify chase clearance and physical head-camera motion on every recorded pose."""

import argparse
import json
from pathlib import Path
import mujoco
import numpy as np
from .blender_model import recorded_model
from .chase_camera import chase_pose
from .head_camera import NAME, POSITION


def check(folder):
    model = recorded_model(folder / "scene.xml")
    data = mujoco.MjData(model)
    carts = {model.body(k).id for k in ("source_cart", "target_cart")}
    model.geom_group[:] = [5 if b in carts else 0 for b in model.geom_bodyid]
    groups = np.asarray([0, 0, 0, 0, 0, 1], np.uint8)
    gid = np.zeros(1, np.int32)
    head = model.camera(NAME).id
    pelvis = model.body("pelvis").id
    torso = model.body("torso_link").id
    marks = {
        "pelvis": pelvis,
        "torso": torso,
        "left foot": model.body("left_ankle_roll_link").id,
        "right foot": model.body("right_ankle_roll_link").id,
    }
    obscured = {k: 0 for k in (*marks, "head")}
    outside = {k: 0 for k in obscured}
    local_mount = []
    local_axes = []
    heading = []
    centers = []
    optics = []
    chase = []
    with np.load(folder / "trajectory.npz") as tr:
        poses, t = tr["qpos"], tr["time"]
    for q in poses:
        data.qpos[:] = q
        mujoco.mj_kinematics(model, data)
        mujoco.mj_camlight(model, data)
        h = data.cam_xpos[head]
        R = data.xmat[torso].reshape(3, 3)
        local_mount.append(R.T @ (h - data.xpos[torso]))
        local_axes.append(R.T @ data.cam_xmat[head].reshape(3, 3))
        pelvis_forward = data.xmat[pelvis].reshape(3, 3)[:, 0]
        heading.append(np.arctan2(pelvis_forward[1], pelvis_forward[0]))
        optics.append(h.copy())
        centers.append(data.xpos[pelvis].copy())
        subject, camera, lens = chase_pose(data, pelvis)
        camera = np.array(camera)
        subject = np.array(subject)
        chase.append(camera)
        look = subject - camera
        look /= np.linalg.norm(look)
        side = np.cross(look, [0.0, 0.0, 1.0])
        side /= np.linalg.norm(side)
        up = np.cross(side, look)
        locations = {k: data.xpos[i] for k, i in marks.items()}
        locations["head"] = h
        for k, point in locations.items():
            direction = point - camera
            length = np.linalg.norm(direction)
            ray = direction / length
            hit = mujoco.mj_ray(model, data, camera, ray, groups, True, -1, gid)
            obscured[k] += int(0 <= hit < length - 0.025)
            z = direction @ look
            xx = (direction @ side) * lens / z / 18
            yy = (direction @ up) * lens / z / (18 * 9 / 16)
            outside[k] += int(z <= 0 or abs(xx) > 1 or abs(yy) > 1)
    result = {
        "states": len(poses),
        "trace_seconds": float(t[-1]),
        "pelvis_heading_span_deg": float(np.degrees(np.ptp(np.unwrap(heading)))),
        "pelvis_motion_xyz_span_m": np.ptp(centers, axis=0).tolist(),
        "chase_motion_xyz_span_m": np.ptp(chase, axis=0).tolist(),
        "head_motion_xyz_span_m": np.ptp(optics, axis=0).tolist(),
        "max_head_mount_position_error_m": float(
            np.max(np.linalg.norm(np.asarray(local_mount) - POSITION, axis=1))
        ),
        "max_head_mount_rotation_change": float(
            np.max(abs(np.asarray(local_axes) - local_axes[0]))
        ),
        "chase_rack_occlusion_counts": obscured,
        "chase_outside_picture_counts": outside,
        "head_sensor": NAME,
        "docking_sensor": "dock_rgb",
    }
    (folder / "camera-motion.json").write_text(json.dumps(result, indent=2) + "\n")
    print(json.dumps(result, indent=2))


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("folder", type=Path)
    check(p.parse_args().folder)
