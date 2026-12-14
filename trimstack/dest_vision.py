"""Destination occupancy from the head camera. Empty-map residual plus CAD registration.

The empty map is the release kinematic model (approach.xml), which contains the robot
and both empty racks but no parts. From the estimated base and encoders, rays are cast
through every pixel to give the depth the empty scene should produce. Measured samples
nearer than that by more than RESID_M, inside an opening, are foreign material
(an inserted part). Samples matching the map inside an opening show it is visible and free.

Decision per opening, in this order:
  occupied   -- CAD registration of the opening's family passes the same gates as the source.
  occupied, no pose -- foreign material present, but no registration passes.
  empty      -- the opening is fully in frame (not cut by the image edge), enough samples match the
                the empty map, and no foreign material.
  unknown    -- neither. Never reported as empty.
"""
from functools import lru_cache
from pathlib import Path
import numpy as np
import mujoco as mj
from .vision import _kinematics, _inputs, _roi, mask_points, estimate, intrinsics

RESID_M = .015   # measured sample nearer than the empty map by this is foreign material
SURF_M = .008    # measured sample within this of the empty map is free space
FOREIGN_MIN = 60  # foreign samples needed to call an opening occupied without a pose
FREE_FRACTION_MIN = .25  # fraction of sampled opening pixels matching the empty map for "empty"


def expected_depth(root, q, K, shape):
    """Empty-map expected OpenCV depth for every pixel, plus the hit geometry id (-1 for no hit)."""
    m = _kinematics(str(Path(root).resolve()))
    d = mj.MjData(m)
    d.qpos[:] = q
    mj.mj_forward(m, d)
    cam = d.cam('g1_head_rgb')
    R = cam.xmat.reshape(3, 3) @ np.diag([1., -1., -1.])
    h, w = shape
    v, u = np.mgrid[0:h, 0:w].astype(float)
    dirs = np.stack([(u - K[0, 2]) / K[0, 0], (v - K[1, 2]) / K[1, 1], np.ones_like(u)], -1).reshape(-1, 3)
    unit_z = 1. / np.linalg.norm(dirs, axis=1)
    world = dirs @ R.T
    world /= np.linalg.norm(world, axis=1, keepdims=True)
    n = len(world)
    geom = np.zeros(n, np.int32)
    dist = np.zeros(n)
    mj.mj_multiRay(m, d, np.ascontiguousarray(cam.xpos, float), world.ravel().copy(), None, True,
                   int(m.cam_bodyid[cam.id]), geom, dist, None, n, 100.)
    expected = np.where(dist > 0, dist * unit_z, 3.)  # no hit: treat as far
    return expected.reshape(h, w), geom.reshape(h, w)


def opening_features(rgb, depth, spec, expected, geom):
    """Residual counts inside one destination opening. spec['slot'] is a D id."""
    s, p, path, T = _inputs(spec)
    K = np.asarray(spec.get('K', intrinsics(rgb.shape[:2])))
    roi = _roi(rgb.shape[:2], s, T, K)
    if roi is None:
        return dict(visible=False, full=False, foreign=0, free=0, grid=0)
    x0, y0, x1, y1, _ = roi
    h_img, w_img = rgb.shape[:2]
    full = bool(x0 > 0 and y0 > 0 and x1 < w_img - 1 and y1 < h_img - 1)
    v, u = np.mgrid[y0:y1 + 1:2, x0:x1 + 1:2]
    v, u = v.ravel(), u.ravel()
    z = depth[v, u]
    ok = np.isfinite(z) & (z > .06) & (z < 3.)
    v, u, z = v[ok], u[ok], z[ok]
    ez = expected[v, u]
    resid = z - ez
    C = np.column_stack([(u - K[0, 2]) * z / K[0, 0], (v - K[1, 2]) * z / K[1, 1], z])
    P = (C - T[:3, 3]) @ T[:3, :3]
    _, yc, zc = s['pos']
    _, wid, height = s['size']
    inside = ((P[:, 0] > .01) & (P[:, 0] < .24) & (np.abs(P[:, 1] - yc) < wid / 2 - .004) &
              (P[:, 2] > zc - height / 2 + .004) & (P[:, 2] < zc + height / 2 - .004))
    foreign = inside & (resid < -RESID_M)
    free = (np.abs(resid) < SURF_M) & (geom[v, u] >= 0)
    return dict(visible=True, full=full, foreign=int(foreign.sum()), free=int(free.sum()), grid=int(len(z)))


def classify(rgb, depth, spec, expected, geom, slot):
    """Occupancy decision for one opening from one head view. Returns a dict for auditing."""
    sp = dict(spec, slot=slot)
    feat = opening_features(rgb, depth, sp, expected, geom)
    reg = estimate(rgb, depth, sp)
    out = dict(slot=slot, features=feat, registration=dict(ok=reg['ok'], reason=reg['reason'],
               confidence=reg.get('confidence')))
    if reg['ok'] and feat['full']:
        # A partly cut-off opening never yields a destination pose: a dev partial view was 325 mm off.
        out.update(decision='occupied', T_camera_part=reg['T_camera_part'])
    elif reg['ok'] or feat['foreign'] >= FOREIGN_MIN:
        out.update(decision='occupied_no_pose')
    elif feat['full'] and feat['grid'] > 0 and feat['free'] / feat['grid'] >= FREE_FRACTION_MIN:
        out.update(decision='empty')
    else:
        out.update(decision='unknown')
    return out
