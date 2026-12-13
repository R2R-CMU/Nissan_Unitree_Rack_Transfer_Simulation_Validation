"""Calibrated overhead RGB-D proxy: ray-cast pixels, then color and depth only."""

import mujoco
import numpy as np

from .scene import DEST_Y, PARTS, RACK_X, SHELF_Z, slot_y


# MuJoCo added an optional output for surface normals between 3.3 and 3.5.
# Both pinned simulator environments use the same depth and color observations.
_RAY_NORMAL = (None,) if "normal:" in mujoco.mj_multiRay.__doc__.splitlines()[0] else ()


def observe(model, data, part_type, slot, target=False):
    y = slot_y(slot, target)
    camera = np.array([RACK_X, DEST_Y if target else 0.0, SHELF_Z + 0.87])
    # Sample the calibrated slot crop from one fixed pinhole camera per rack.
    u, v = np.meshgrid(
        np.linspace(RACK_X - 0.090, RACK_X + 0.090, 47),
        np.linspace(y - 0.107, y + 0.107, 57),
    )
    intercept = np.stack((u, v, np.full_like(u, SHELF_Z + 0.04)), axis=-1).reshape(
        -1, 3
    )
    rays = intercept - camera
    rays /= np.linalg.norm(rays, axis=1)[:, None]
    ids = np.empty(len(rays), dtype=np.int32)
    depth = np.empty(len(rays))
    groups = np.array([1, 0, 0, 1, 1, 0], dtype=np.uint8)
    mujoco.mj_multiRay(
        model, data, camera, rays.ravel(), groups, 1, -1, ids, depth, *_RAY_NORMAL, len(rays), 1.5
    )
    col = np.asarray(PARTS[part_type]["color"][:3])
    pixels = (
        (ids >= 0)
        & (depth > 0)
        & (np.linalg.norm(model.geom_rgba[ids, :3] - col, axis=1) < 0.025)
    )
    if pixels.sum() < 20:
        return None
    points = camera + rays[pixels] * depth[pixels, None]
    # Use the top face of the central grasp flange, which is common to all parts.
    top = np.percentile(points[:, 2], 98)
    plane = points[points[:, 2] >= top - 0.0014]
    if len(plane) < 15:
        return None
    xy = plane[:, :2].mean(axis=0)
    _eig, vec = np.linalg.eigh(np.cov(plane[:, :2].T))
    axis = vec[:, -1]
    yaw = (np.arctan2(axis[1], axis[0]) - np.pi / 2 + np.pi / 2) % np.pi - np.pi / 2
    return {
        "xyz": [*map(float, xy), float(top - PARTS[part_type]["half"][2])],
        "yaw": float(yaw),
        "pixels": int(pixels.sum()),
        "sensor": "rack_rgbd_raycast",
    }


def observe_front(model,data,part_type,slot,target=False,center_y=None,shelf_z=SHELF_Z,
                  camera_lateral=.023,height_only=False):
    """Estimate a boss pose from two colored front markers through the bay mouth."""
    from .industrial_cell import MOUTH_X

    y = slot_y(slot, target, "industrial") if center_y is None else center_y
    eye = np.array([MOUTH_X - 0.25, y + camera_lateral, shelf_z + 0.125])
    yy, zz = np.meshgrid(
        np.linspace(y - 0.113, y + 0.113, 101),
        np.linspace(shelf_z + 0.016, shelf_z + 0.146, 69),
    )
    samples = np.stack((np.full_like(yy, RACK_X - 0.018), yy, zz), axis=-1).reshape(
        -1, 3
    )
    rays = samples - eye
    rays /= np.linalg.norm(rays, axis=1)[:, None]
    ids = np.empty(len(rays), dtype=np.int32)
    depth = np.empty(len(rays))
    groups = np.array([1, 0, 0, 1, 1, 0], dtype=np.uint8)
    mujoco.mj_multiRay(
        model, data, eye, rays.ravel(), groups, 1, -1, ids, depth, *_RAY_NORMAL, len(rays), 0.58
    )
    color = np.asarray(PARTS[part_type]["color"][:3])
    mask = (
        (ids >= 0)
        & (depth > 0)
        & (np.linalg.norm(model.geom_rgba[ids, :3] - color, axis=1) < 0.025)
    )
    if height_only:
        # A single visible colored front bead suffices for vertical displacement.
        # No yaw, complete six-axis pose or identity is inferred from a single bead.
        if mask.sum()<5:return None
        hits=eye+rays[mask]*depth[mask,None]
        return float(np.median(hits[:,2])-.012)
    if mask.sum() < 18:
        return None
    points = eye + rays[mask] * depth[mask, None]
    # Split the two physical marker clusters along their widest image-space gap.
    points = points[np.argsort(points[:, 1])]
    gaps = np.diff(points[:, 1])
    split = int(np.argmax(gaps)) + 1
    if min(split, len(points) - split) < 7 or np.max(gaps) < 0.006:
        return None
    a, b = points[:split].mean(axis=0), points[split:].mean(axis=0)
    segment = b - a
    if np.linalg.norm(segment[:2]) < 0.5 * PARTS[part_type]["half"][1]:
        return None
    yaw = float(np.arctan2(-segment[0], segment[1]))
    front = PARTS[part_type]["half"][0] + 0.0008
    center = (a + b) * 0.5 + np.array(
        [np.cos(yaw) * front, np.sin(yaw) * front, -0.012]
    )
    return {
        "xyz": center.tolist(),
        "yaw": yaw,
        "pixels": int(mask.sum()),
        "sensor": "front_marker_rgbd_raycast",
    }


def observed_in_hand(model, data, part_type, tool, view_rotation=None):
    """Fit the shell frame to three keyed optical markers while clear of the rack."""
    from .industrial_cell import metrology_points

    aim = tool + np.array([0.075, 0.0, -0.012])
    eye = aim + np.array([0.09, 0.033, 0.335])
    xs, ys = np.meshgrid(
        np.linspace(aim[0] - 0.16, aim[0] + 0.16, 115),
        np.linspace(aim[1] - 0.14, aim[1] + 0.14, 101),
    )
    points = np.stack((xs, ys, np.full_like(xs, aim[2])), axis=-1).reshape(-1, 3)
    if view_rotation is not None:
        # The inspection view can be oriented with the sensed wrist when a
        # grasped part turns edge-on. Rotate both rays and pinhole together.
        eye=tool+view_rotation@(eye-tool)
        points=tool+np.einsum("ij,nj->ni",view_rotation,points-tool,optimize=False)
    rays = points - eye
    rays /= np.linalg.norm(rays, axis=1)[:, None]
    return _marker_pose(model,data,part_type,eye,rays)


def _marker_pose(model,data,part_type,eye,rays):
    from .industrial_cell import metrology_points
    ids = np.empty(len(rays), dtype=np.int32)
    depth = np.empty(len(rays))
    groups = np.array([1, 0, 0, 1, 1, 0], dtype=np.uint8)
    mujoco.mj_multiRay(
        model, data, eye, rays.ravel(), groups, 1, -1, ids, depth, *_RAY_NORMAL, len(rays), 0.65
    )
    refs = []
    hits = []
    for color, local in metrology_points(part_type):
        mask = (
            (ids >= 0)
            & (depth > 0)
            & (np.linalg.norm(model.geom_rgba[ids, :3] - color[:3], axis=1) < 0.012)
        )
        if mask.sum() < 6:
            return None
        actual = eye + rays[mask] * depth[mask, None]
        # Known-radius optical beads; recover each center from the visible
        # spherical cap using differences of squared Euclidean distances.
        a = actual - actual.mean(0)
        b = (actual * actual).sum(1)
        b -= b.mean()
        centroid = np.linalg.lstsq(2 * a, b, rcond=None)[0]
        if np.linalg.norm(centroid - actual.mean(0)) > 0.010:
            return None
        refs.append(local)
        hits.append(centroid)
    refs = np.array(refs)
    hits = np.array(hits)
    if (
        abs(np.linalg.norm(refs[0] - refs[1]) - np.linalg.norm(hits[0] - hits[1]))
        > 0.003
    ):
        return None
    u, _, vt = np.linalg.svd((refs - refs.mean(0)).T @ (hits - hits.mean(0)))
    orientation = vt.T @ np.diag([1, 1, np.linalg.det(vt.T @ u.T)]) @ u.T
    origin = hits.mean(0) - orientation @ refs.mean(0)
    return origin, orientation
