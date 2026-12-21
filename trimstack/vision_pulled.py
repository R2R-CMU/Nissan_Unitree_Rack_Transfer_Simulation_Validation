"""Head RGB-D re-estimate of a part that has been pulled partly out of its opening and released on the shelf
(development; dev flag shelf_regrasp only). OpenCV camera axes: right, down, forward.

Inputs: head depth, sensor timestamps, encoder FK at the estimated stance (make_spec), the public slot/CAD
description and a prior part pose from the policy's own state (the wrist pose from encoders at release composed
with the grasp hypothesis). No simulator pose, contact or ID enters this module.

The seated-part estimator (vision.estimate) keeps only points inside the mouth and assumes the part rests on the
opening floor. A pulled part sticks out of the mouth and tips on the shelf lip, so this variant keeps points in a
box around the prior that extends outside the mouth, and fits all six degrees of freedom from the prior
(point-to-plane ICP, several starts in insertion offset and pitch).
"""
from time import perf_counter

import numpy as np
from scipy.spatial.transform import Rotation

from .vision import _cad, _inputs, _project, intrinsics

MIN_POINTS = 150
GATE_MEDIAN_MM = 2.5
GATE_INLIER = .55
STARTS_X = (0., -.02, .02)
STARTS_PITCH_DEG = (0., -4., 4., -8., 8.)
STARTS_Z = (0., -.01, -.02)   # m; a released part can only drop or tip down from the prior, never rise (NOTES 24)
TIE_SCORE_M = 2e-5   # fits this close to the best score are tied: the visible middle has a near-constant section
SIDE_CROP_M = .006   # lateral crop inside the opening's side walls (a wall surface 3 mm in pulled 428's fit, NOTES 24)


MIN_FRONT_FRACTION = .5   # of the prior's CAD samples at least 0.05 m in front of the camera


def _points(depth, s, T, K, prior, V):
    """Camera points inside a rack-frame box around the prior part pose (rack frame = world)."""
    h, w = depth.shape
    Vp = V[::40] @ prior[:3, :3].T + prior[:3, 3]
    cam = Vp @ T[:3, :3].T + T[:3, 3]
    # The pulled part's front end can reach beside the head from a near stance: crop with the prior vertices in
    # front of the camera, and refuse only when most of the part is not (NOTES 20).
    front = cam[:, 2] >= .05
    if front.mean() < MIN_FRONT_FRACTION:
        return np.empty((0, 3))
    uv = _project(Vp[front], T, K)
    x0, y0 = np.maximum(np.floor(uv.min(0)) - 30, 0).astype(int)
    x1, y1 = np.minimum(np.ceil(uv.max(0)) + 30, [w - 1, h - 1]).astype(int)
    if x1 - x0 < 12 or y1 - y0 < 12:
        return np.empty((0, 3))
    v, u = np.mgrid[y0:y1 + 1, x0:x1 + 1].reshape(2, -1)
    z = depth[v, u]
    ok = np.isfinite(z) & (z > .06) & (z < 3.)
    v, u, z = v[ok], u[ok], z[ok]
    C = np.column_stack([(u - K[0, 2]) * z / K[0, 0], (v - K[1, 2]) * z / K[1, 1], z])
    P = (C - T[:3, 3]) @ T[:3, :3]
    _, yc, zc = s['pos']
    _, wid, height = s['size']
    floor = zc - height / 2
    lo, hi = Vp.min(0), Vp.max(0)
    keep = (P[:, 0] > lo[0] - .04) & (P[:, 0] < min(hi[0] + .01, .24))
    keep &= np.abs(P[:, 1] - yc) < wid / 2 - SIDE_CROP_M
    keep &= P[:, 2] < zc + height / 2 - .003
    inside = P[:, 0] > -.005
    # Inside the opening the floor is a known support plane; outside it the part may droop below the floor level.
    keep &= np.where(inside, P[:, 2] > floor + .0035, P[:, 2] > lo[2] - .02)
    return P[keep]


def _icp(Q, A0, V, N, tree, iters=30):
    R, x = A0[:3, :3].copy(), A0[:3, 3].copy()
    for step in range(iters):
        A = (Q - x) @ R
        dist, j = tree.query(A)
        B = V[j]
        normals = N[j] @ R.T
        pred = B @ R.T + x
        J = np.column_stack([normals, np.cross(pred - x, normals)])
        err = np.einsum('ij,ij->i', normals, Q - pred)
        W = 1 / (1 + (dist / (.01 if step < 8 else .003)) ** 2)
        dx = np.linalg.solve(J.T @ (J * W[:, None]) + np.diag([.02, .02, .02, .002, .002, .002]), J.T @ (err * W))
        x += np.clip(dx[:3], -.01, .01)
        R = Rotation.from_rotvec(np.clip(dx[3:], -.05, .05)).as_matrix() @ R
        if np.linalg.norm(dx[:3]) < 2e-5 and np.linalg.norm(dx[3:]) < 2e-4:
            break
    dist, _ = tree.query((Q - x) @ R)
    A = np.eye(4)
    A[:3, :3], A[:3, 3] = R, x
    return A, dist


def estimate_pulled(rgb, depth_m, spec, T_rack_part_prior):
    """Return a camera-frame part pose (T_camera_part) only when the fit passes the gates."""
    tic = perf_counter()
    base = dict(ok=False, T_camera_part=None, frame_s=float(spec['frame_s']), source='G1 head',
                method='depth CAD registration, pulled part (prior-seeded 6-DOF)')

    def done(reason, **kw):
        return dict(base, reason=reason, elapsed_ms=round((perf_counter() - tic) * 1000, 3), **kw)

    age = float(spec['now_s']) - float(spec['frame_s'])
    if not 0 <= age <= .150:
        return done('stale frame')
    if depth_m is None:
        return done('depth required')
    s, p, path, T = _inputs(spec)
    K = np.asarray(spec.get('K', intrinsics(depth_m.shape)))
    V, N, tree = _cad(path)
    prior = np.asarray(T_rack_part_prior, float)
    P = _points(depth_m, s, T, K, prior, V)
    base['points'] = int(len(P))
    if len(P) < MIN_POINTS:
        return done('insufficient visible surface')
    Q = P[np.linspace(0, len(P) - 1, min(len(P), 900)).astype(int)]
    fits = []
    for dx in STARTS_X:
        for pitch in STARTS_PITCH_DEG:
            for dz in STARTS_Z:
                A0 = prior.copy()
                A0[:3, :3] = Rotation.from_euler('y', pitch, degrees=True).as_matrix() @ prior[:3, :3]
                A0[0, 3] += dx
                A0[2, 3] += dz
                A, dist = _icp(Q, A0, V, N, tree)
                fits.append((float(np.mean(np.minimum(dist, .008))), A, dist))
    # The score is flat along the part's long axis over the visible middle (constant section; neither end is in
    # view from the stance): among the fits tied with the best, take the long-axis position the starts agree on
    # (the median), not the single lowest score.
    top = min(f[0] for f in fits)
    tied = [f for f in fits if f[0] <= top + TIE_SCORE_M]
    along = np.array([(f[1][:3, 3] - prior[:3, 3]) @ prior[:3, 0] for f in tied])
    _, A, dist = tied[int(np.argsort(along)[len(along) // 2])]
    med = float(np.median(dist) * 1000)
    inl = float((dist < .003).mean())
    base.update(median_mm=round(med, 3), inlier_fraction=round(inl, 4),
                prior_shift_mm=round(float(np.linalg.norm(A[:3, 3] - prior[:3, 3]) * 1000), 2),
                prior_rot_deg=round(float(np.degrees(np.linalg.norm(
                    Rotation.from_matrix(A[:3, :3] @ prior[:3, :3].T).as_rotvec()))), 3))
    if med > GATE_MEDIAN_MM or inl < GATE_INLIER:
        return done('weak CAD match')
    base.update(ok=True, T_camera_part=(T @ A).tolist(), T_rack_part=A.tolist())
    return done('registered')
