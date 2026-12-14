"""Visibility gate for rack-frame AprilTag plates, from kinematics and projection only.

No image is rendered. For every dock (all 30 source and 18 destination openings, from
observe_qpos) and for base offsets along the walk, a square plate on the robot-facing
front plane of the rack is projected through the head camera. A plate counts as visible
when its centre is in frame, faces the camera, lies in front of it and is not occluded
by a robot or rack geom before the plate.

Plates are placed only in the bands of the front plane that no opening covers (the
openings span z 0.52-1.31 on the source rack and 0.46-1.31 on the destination rack, and
the plate lies at x=-0.012, outside the cell volume of the opening).

Ground truth is not used by any policy. The output is the gate result that decides
whether a tag layout can serve as a dock reference.
"""
import argparse
import json
from collections import Counter
from pathlib import Path

import mujoco as mj
import numpy as np

from .motion import observe_qpos
from .vision import _kinematics, intrinsics

PLATE_X = -0.012           # plate centre, metres in front of the rack front plane (x=0)
PLATE_SIZE = .06           # plate edge, metres (60 mm tag36h11 plate)
WALK_OFFSETS = (-.94, -.6, -.3, -.12, 0.)   # base x offsets from the dock, metres
MIN_FACING = .5            # cosine between plate normal and the camera direction
OCCLUSION_MARGIN = .012    # a hit closer than this to the plate centre counts as the plate itself
Z_BANDS = {'source': (.22, .28, .34, .40, .46), 'destination': (.20, .26, .32, .38, .44)}


def _camera(model, data, q):
    data.qpos[:] = q
    mj.mj_forward(model, data)
    cam = data.cam('g1_head_rgb')
    R = cam.xmat.reshape(3, 3) @ np.diag([1., -1., -1.])
    return R, cam.xpos.copy()


def visible(model, data, head_body, K, q, centre, normal, size=.06):
    """(state, projected_edge_px) for one plate from one stance. state is 'ok' when usable."""
    R, origin = _camera(model, data, q)
    p = R.T @ (centre - origin)
    if p[2] < .25:
        return 'too close or behind', 0.
    uv = K @ p
    uv = uv[:2] / uv[2]
    px = K[0, 0] * size / p[2]
    to_cam = (origin - centre) / np.linalg.norm(origin - centre)
    if not (0 <= uv[0] < 960 and 0 <= uv[1] < 540):
        return 'out of frame', float(px)
    if float(normal @ to_cam) < MIN_FACING:
        return 'oblique', float(px)
    ray = centre - origin
    dist = np.linalg.norm(ray)
    geom = np.zeros(1, np.int32)
    hit = mj.mj_ray(model, data, origin, ray / dist, None, 1, head_body, geom)
    if 0 <= hit < dist - OCCLUSION_MARGIN:
        return 'occluded by ' + model.geom(geom[0]).name, float(px)
    return 'ok', float(px)


def _walk_stances(root, slot):
    goal = observe_qpos(root, slot)
    for dx in WALK_OFFSETS:
        q = goal.copy()
        q[0] = goal[0] + dx
        yield dx, q


def run(root, out):
    root = Path(root).resolve()
    scene = json.loads((root / 'scene.json').read_text())
    model = _kinematics(str(root))
    data = mj.MjData(model)
    K = intrinsics((540, 960))
    head_body = model.cam_bodyid[model.cam('g1_head_rgb').id]
    normal = np.array([-1., 0., 0.])
    result = {}
    for rack in scene['racks']:
        name = rack['id']
        slots = rack['slots']
        # One plate per physical column: drop centres closer than the plate size (60 mm),
        # so two overlapping plates cannot both count toward the two-plate rule.
        ys = []
        for y in sorted({round(s['pos'][1], 4) for s in slots}):
            if not ys or y - ys[-1] >= PLATE_SIZE:
                ys.append(y)
        docks = [s['id'] for s in slots]
        for z in Z_BANDS[name]:
            stop = Counter()
            walk = Counter()
            reasons = Counter()
            for sid in docks:
                for dx, q in _walk_stances(root, sid):
                    seen = 0
                    bucket = stop if dx == 0. else walk if dx == -.6 else None
                    for yc in ys:
                        state, _ = visible(model, data, head_body, K, q,
                                           np.array([PLATE_X, yc, z]), normal, PLATE_SIZE)
                        seen += state == 'ok'
                        if bucket is not None:
                            reasons[state if state == 'ok' else state.split(' by ')[0]] += 1
                    if bucket is not None:
                        bucket['poses'] += 1
                        bucket['>=1 plate'] += seen >= 1
                        bucket['>=2 plates'] += seen >= 2
            result[f'{name} z={z:.2f}'] = dict(
                stop={k: round(v / stop['poses'], 3) for k, v in stop.items() if k != 'poses'} | {'poses': stop['poses']},
                walk_minus_0p6={k: round(v / walk['poses'], 3) for k, v in walk.items() if k != 'poses'} | {'poses': walk['poses']},
                plate_states=dict(reasons))
    out = Path(out)
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(result, indent=1, sort_keys=True) + '\n')
    return result


if __name__ == '__main__':
    ap = argparse.ArgumentParser()
    ap.add_argument('--root', type=Path, required=True)
    ap.add_argument('--out', type=Path, required=True)
    a = ap.parse_args()
    for key, val in run(a.root, a.out).items():
        print(key, val['stop'], val['walk_minus_0p6'])
