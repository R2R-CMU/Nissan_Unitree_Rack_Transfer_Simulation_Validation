"""Frame the actual free trim part and G1 right fingertips through contact and release."""

import numpy as np


def hand_and_part_pose(data, part, pelvis):
    model = data.model
    if isinstance(part, str):
        part = model.body(part).id
    if part is None or part < 0:
        raise ValueError("Hand camera requires the active physical stock body")
    ids = np.arange(
        model.body_geomadr[part], model.body_geomadr[part] + model.body_geomnum[part]
    )
    # The geometric center includes the long visible trim beyond its small grasp tab.
    vertices = data.geom_xpos[ids]
    grasp = data.xpos[part]
    center = 0.5 * (np.max(vertices, axis=0) + np.min(vertices, axis=0))
    name = lambda n: model.body(n).id
    tips = (
        data.xpos[name("right_hand_thumb_2_link")]
        + data.xpos[name("right_hand_index_1_link")]
        + data.xpos[name("right_hand_middle_1_link")]
    ) / 3
    near = float(np.clip(1.0 - np.linalg.norm(tips - grasp) / 0.32, 0, 1))
    target = 0.8 * center + 0.2 * grasp + 0.13 * near * (tips - grasp)
    heading = data.xmat[pelvis].reshape(3, 3)[:, 0].copy()
    heading[2] = 0.0
    heading /= np.linalg.norm(heading)
    left = np.array([-heading[1], heading[0], 0.0])
    offset = 0.11 * heading - 0.51 * left + np.array([0.0, 0.0, 0.15])
    source_front = dest_front = None
    try:
        source = model.geom("source_cell01_shelf")
        dest = model.geom("target_cell01_shelf")
        source_front = data.geom_xpos[source.id, 0] - source.size[0]
        dest_front = data.geom_xpos[dest.id, 1] - dest.size[0]
        source_weight = np.clip(
            (target[0] - source_front + 0.35) / 0.38, 0, 1
        ) * np.clip((1.05 - abs(target[1])) / 0.20, 0, 1)
        dest_weight = np.clip((target[1] - dest_front + 0.38) / 0.41, 0, 1) * np.clip(
            (1.00 - abs(target[0] + 0.12)) / 0.25, 0, 1
        )
        offset = (1.0 - source_weight) * offset + source_weight * np.array(
            [-0.50, -0.20, 0.095]
        )
        offset = (1.0 - dest_weight) * offset + dest_weight * np.array(
            [0.22, -0.51, 0.11]
        )
    except KeyError:
        pass
    # Near a rack, two candidate directions can partially cancel. Keep the lens
    # far enough away that turning the workpiece cannot cut off its far edge.
    offset *= max(1.0, 0.51 / np.linalg.norm(offset))
    if source_front is not None:
        camera = target + offset
        source_clear = (
            source_front - 0.10 + max(0.0, min(camera[1], target[1]) - 0.93) * 4.0
        )
        if camera[0] > source_clear:
            offset[0] = source_clear - target[0]
            tangent = max(0.0, 0.51**2 - offset[0] ** 2 - offset[2] ** 2) ** 0.5
            if abs(offset[1]) < tangent:
                offset[1] = tangent * (1.0 if offset[1] > 0.02 else -1.0)
        camera = target + offset
        dest_clear = dest_front - 0.09 + max(0.0, abs(camera[0] + 0.12) - 0.77) * 4.0
        if camera[1] > dest_clear:
            offset[1] = dest_clear - target[1]
            tangent = max(0.0, 0.51**2 - offset[1] ** 2 - offset[2] ** 2) ** 0.5
            if abs(offset[0]) < tangent:
                offset[0] = -tangent
    # Wider mouldings need horizontal clearance as the wrist turns them upright.
    span = np.ptp(model.geom_pos[ids], axis=0)
    focal_length = 42.0 / max(1.0, min(1.25, span[1] / 0.085))
    return target, target + offset, focal_length
