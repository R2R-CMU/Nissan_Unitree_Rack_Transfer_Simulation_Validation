"""Destination occupancy from the head camera. Empty-map residual plus CAD registration.

The empty map is the release kinematic model (approach.xml), which contains the robot
and both empty racks but no parts. From the estimated base and encoders, rays are cast
through every pixel to give the depth and 3D hit point the empty scene should produce.

Pixels whose expected hit lies inside an opening's cell volume are "cell pixels".
  foreign  -- a valid measured sample nearer than the empty map by RESID_M on a cell pixel
              (an inserted part, or anything else in the opening).
  matched  -- a valid measured sample within SURF_M of the empty map on a cell pixel.

Decision per opening, in this order:
  occupied          -- registration passes its gates, the pose is inside the cell, the
                       coverage is sufficient, and the opening is fully in frame.
  occupied_no_pose  -- foreign material, or a registration that fails the destination checks.
  empty             -- the empty surface is PROVEN: at least EMPTY_MIN_CELL_PIXELS cell pixels,
                       at least EMPTY_COVERAGE of them valid and matched, zero foreign,
                       fully in frame.
  unknown           -- anything else. A placement policy must treat unknown as "do not place,
                       reobserve".
"""
from pathlib import Path
import numpy as np
import mujoco as mj
from .vision import _kinematics, _inputs, _roi, estimate, intrinsics, _cad

RESID_M = .015   # measured sample nearer than the empty map by this is foreign material
SURF_M = .008    # measured sample within this of the empty map is matched free space
FOREIGN_MIN = 60  # foreign samples on cell pixels that alone make an opening occupied_no_pose
EMPTY_MIN_CELL_PIXELS = 200
EMPTY_COVERAGE = .90
CELL_MARGIN_M = .01  # inward margin from the cell walls for the cell-pixel test
POSE_MARGIN_M = .02  # allowed excursion of the fitted part outside the cell bounds
POSE_MIN_INLIER = .90  # registration inlier fraction required for a destination pose
POSE_MIN_POINTS = 150


def expected_depth(root, q, K, shape, cam_name='g1_head_rgb'):
    """Empty-map expected OpenCV depth, world hit point and geometry id for every pixel.

    Rays are cast from the head camera through the pixel grid. Misses get depth 3 m and a
    NaN hit point, so they are never counted as cell pixels.
    """
    m = _kinematics(str(Path(root).resolve()))
    d = mj.MjData(m)
    d.qpos[:] = q
    mj.mj_forward(m, d)
    cam = d.cam(cam_name)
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
    origin = np.ascontiguousarray(cam.xpos, float)
    mj.mj_multiRay(m, d, origin, world.ravel().copy(), None, True,
                   (int(m.cam_bodyid[cam.id]) if m.cam_bodyid[cam.id] else -1), geom, dist, None, n, 100.)
    hit = dist > 0
    expected = np.where(hit, dist * unit_z, 3.)
    points = np.where(hit[:, None], origin + world * dist[:, None], np.nan)
    return expected.reshape(h, w), geom.reshape(h, w), points.reshape(h, w, 3)


def _cell_bounds(s):
    """Cell volume in rack/world coordinates from the empty map slot record."""
    x0, y0, z0 = s['pos']
    depth, wid, height = s['size']
    return dict(x=(0., depth), y=(y0 - wid / 2, y0 + wid / 2),
                z=(z0 - height / 2, z0 + height / 2))


def _in_cell(pts, s, margin):
    b = _cell_bounds(s)
    return ((pts[..., 0] > b['x'][0] + margin) & (pts[..., 0] < b['x'][1] - margin) &
            (pts[..., 1] > b['y'][0] + margin) & (pts[..., 1] < b['y'][1] - margin) &
            (pts[..., 2] > b['z'][0] - margin) & (pts[..., 2] < b['z'][1] + margin))


def opening_features(rgb, depth, spec, expected, geom, points):
    """Cell-pixel evidence inside one destination opening. spec['slot'] is a D id."""
    s, p, path, T = _inputs(spec)
    K = np.asarray(spec.get('K', intrinsics(rgb.shape[:2])))
    roi = _roi(rgb.shape[:2], s, T, K)
    if roi is None:
        return dict(visible=False, full=False, cell=0, matched=0, foreign=0)
    x0, y0, x1, y1, _ = roi
    h_img, w_img = rgb.shape[:2]
    full = bool(x0 > 0 and y0 > 0 and x1 < w_img - 1 and y1 < h_img - 1)
    v, u = np.mgrid[y0:y1 + 1:2, x0:x1 + 1:2]
    v, u = v.ravel(), u.ravel()
    hit = points[v, u]
    finite = np.isfinite(hit).all(axis=1)
    cell = finite & _in_cell(np.where(finite[:, None], hit, 0.), s, CELL_MARGIN_M)
    v, u, hit = v[cell], u[cell], hit[cell]
    z = depth[v, u]
    valid = np.isfinite(z) & (z > .06) & (z < 3.)
    resid = np.where(valid, z - expected[v, u], np.nan)
    foreign = valid & (resid < -RESID_M)
    matched = valid & (np.abs(resid) < SURF_M) & (geom[v, u] >= 0)
    return dict(visible=True, full=full, cell=int(len(v)), valid=int(valid.sum()),
                matched=int(matched.sum()), foreign=int(foreign.sum()))


def _pose_in_cell(T, reg, path, s):
    """Destination sanity check on a registered pose. T maps rack to camera."""
    A = np.linalg.inv(T) @ np.asarray(reg['T_camera_part'])
    V, _, _ = _cad(path)
    pts = V[::25] @ A[:3, :3].T + A[:3, 3]
    b = _cell_bounds(s)
    lo = np.array([b['x'][0], b['y'][0], b['z'][0]]) - POSE_MARGIN_M
    hi = np.array([b['x'][1], b['y'][1], b['z'][1]]) + POSE_MARGIN_M
    inside = bool(np.all(pts >= lo) and np.all(pts <= hi))
    return inside, pts.min(axis=0).round(4).tolist(), pts.max(axis=0).round(4).tolist()


def classify(rgb, depth, spec, expected, geom, points, slot):
    """Occupancy decision for one opening from one head view, with the audit trail."""
    sp = dict(spec, slot=slot)
    feat = opening_features(rgb, depth, sp, expected, geom, points)
    reg = estimate(rgb, depth, sp)
    out = dict(slot=slot, features=feat,
               registration=dict(ok=reg['ok'], reason=reg['reason'], confidence=reg.get('confidence')))
    s, _, path, T = _inputs(sp)
    if reg['ok']:
        inside, lo, hi = _pose_in_cell(T, reg, path, s)
        coverage_ok = (reg.get('inlier_fraction', 0.) >= POSE_MIN_INLIER and
                       reg.get('points', 0) >= POSE_MIN_POINTS)
        out['registration'].update(pose_in_cell=inside, pose_lo=lo, pose_hi=hi, coverage_ok=coverage_ok)
        if inside and coverage_ok and feat['full']:
            out.update(decision='occupied', T_camera_part=reg['T_camera_part'])
            return out
        out.update(decision='occupied_no_pose')
        return out
    if feat.get('foreign', 0) >= FOREIGN_MIN:
        out.update(decision='occupied_no_pose')
        return out
    cell = feat.get('cell', 0)
    proven = (feat.get('full', False) and cell >= EMPTY_MIN_CELL_PIXELS and
              feat['matched'] >= EMPTY_COVERAGE * cell and feat['foreign'] == 0)
    out.update(decision='empty' if proven else 'unknown')
    return out
