"""A shoulder camera that turns with the G1 and stays in the common aisle."""

import math


def chase_pose(data, pelvis):
    base = data.xpos[pelvis]
    heading = data.xmat[pelvis].reshape(3, 3)[:, 0]
    yaw = math.atan2(heading[1], heading[0])
    fx, fy = math.cos(yaw), math.sin(yaw)
    x = base[0] - 1.85 * fx - 0.66 * fy
    y = base[1] - 1.85 * fy + 0.66 * fx
    # Keep the lens on the aisle side of both perpendicular rack fronts.
    # Every point between this camera and the pelvis then has a clear sightline.
    model = data.model
    try:
        source = model.geom("source_cell01_shelf")
        target = model.geom("target_cell01_shelf")
    except KeyError:
        source = target = None
    if source is not None:
        x = min(x, data.geom_xpos[source.id, 0] - source.size[0] - 0.32)
        y = min(y, data.geom_xpos[target.id, 1] - target.size[0] - 0.32)
    dx, dy = x - base[0], y - base[1]
    if math.hypot(dx, dy) < 1.80:
        x = base[0] - math.sqrt(max(0, 1.80**2 - dy**2))
    subject = (base[0] + 0.10 * fx, base[1] + 0.10 * fy, base[2] - 0.035)
    return subject, (x, y, base[2] + 0.49), 25.0
