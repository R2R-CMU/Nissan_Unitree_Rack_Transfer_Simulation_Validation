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


GUARD_SPAN_M = .016        # dev guard (lateral_walls): span along the long axis of the fits tied with the best; normal max 10.6 mm + 5 mm (NOTES 54)
GUARD_ALONG_M = .024        # dev guard: along-axis shift from the release prior (normal recaptures: -13.6 to +0.7 mm, NOTES 54)


def estimate_pulled(rgb, depth_m, spec, T_rack_part_prior, guard=False):
    """Return a camera-frame part pose (T_camera_part) only when the fit passes the gates.

    guard=True (dev flag lateral_walls, default off): also refuse when a distinct fit scores about as well as the
    chosen one, or when the fit moves the part along its long axis from the release prior by more than
    GUARD_ALONG_M. A refusal means look again; the caller decides."""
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
    along_shift = float((A[:3, 3] - prior[:3, 3]) @ prior[:3, 0])
    base.update(tied_span_mm=round(float(along.max() - along.min()) * 1000, 2), tied=len(tied),
                along_shift_mm=round(along_shift * 1000, 2))
    base.update(median_mm=round(med, 3), inlier_fraction=round(inl, 4),
                prior_shift_mm=round(float(np.linalg.norm(A[:3, 3] - prior[:3, 3]) * 1000), 2),
                prior_rot_deg=round(float(np.degrees(np.linalg.norm(
                    Rotation.from_matrix(A[:3, :3] @ prior[:3, :3].T).as_rotvec()))), 3))
    if med > GATE_MEDIAN_MM or inl < GATE_INLIER:
        return done('weak CAD match')
    if guard:
        if GUARD_SPAN_M is None or float(along.max() - along.min()) > GUARD_SPAN_M:
            return done('guard: fits tied with the best are spread along the long axis')
        if abs(along_shift) > GUARD_ALONG_M:
            return done('guard: along-axis shift from the release prior outside the envelope')
    base.update(ok=True, T_camera_part=(T @ A).tolist(), T_rack_part=A.tolist())
    return done('registered')


# ---- front-end look (dev flag shelf_regrasp: the long-axis constraint from a second image, NOTES 26) -------------
END_WINDOW_M = .06       # model and image window along the long axis, back from the predicted near end
END_BEYOND_M = .05       # image points kept this far past the predicted end
END_SEARCH_M = .04       # long-axis offsets searched: +-END_SEARCH_M in END_STEP_M steps
END_STEP_M = .001
END_CAP_M = .008         # point-to-CAD distance cap
END_FREE_M = .01         # a model sample is contradicted where the measured depth is this much farther
END_MIN_POINTS = 300     # image points in the window
END_MIN_SAMPLES = 300    # camera-facing model samples projected inside the image
END_MARGIN = .05         # cost rise required END_PROBE_M either side of the minimum
END_PROBE_M = .008
END_EDGE_M = .035        # an offset beyond this is at the search edge: refused


def _near_end(spec, T_rack_part):
    """CAD samples and normals of the window at the part end nearer the camera, the sign of that end along the part
    x axis, its coordinate along that sign, and the camera position (rack frame)."""
    s, p, path, Tc = _inputs(spec)
    V, N, tree = _cad(path)
    A = np.asarray(T_rack_part, float)
    R, t = A[:3, :3], A[:3, 3]
    cam = -Tc[:3, :3].T @ Tc[:3, 3]
    x_lo, x_hi = float(V[:, 0].min()), float(V[:, 0].max())
    sgn = -1. if np.linalg.norm(R @ [x_lo, 0, 0] + t - cam) < np.linalg.norm(R @ [x_hi, 0, 0] + t - cam) else 1.
    u_e = x_hi if sgn > 0 else -x_lo
    win = sgn * V[:, 0] > u_e - END_WINDOW_M
    return V, N, tree, Tc, R, t, cam, sgn, u_e, win


def end_in_view(spec, T_rack_part, shape, margin_px=20):
    """Camera-facing CAD samples of the near-end window that project inside the image (margin_px from the border)
    at the camera pose of spec: the look-pose test (no image needed)."""
    V, N, _, Tc, R, t, cam, _, _, win = _near_end(spec, T_rack_part)
    h, w = shape
    K = np.asarray(spec.get('K', intrinsics(shape)))
    Wm = V[win][::2] @ R.T + t
    facing = np.einsum('ij,ij->i', cam - Wm, N[win][::2] @ R.T) > 0
    C = Wm[facing] @ Tc[:3, :3].T + Tc[:3, 3]
    C = C[C[:, 2] > .05]
    if not len(C):
        return 0
    q = C @ K.T
    uv = q[:, :2] / q[:, 2:3]
    return int(np.sum((uv[:, 0] >= margin_px) & (uv[:, 0] < w - margin_px) & (uv[:, 1] >= margin_px)
                      & (uv[:, 1] < h - margin_px)))


def fit_front_end(depth_m, spec, T_rack_part):
    """Long-axis offset of the part from a head image that sees its near end. Two terms over a window at that end,
    as functions of a shift of the CAD along its own long axis: the image points' capped distance to the CAD
    (penalises a CAD shorter than the seen part), and the fraction of camera-facing CAD samples where the measured
    depth is farther than predicted, i.e. where the camera sees past the CAD (penalises a CAD longer than the seen
    part). Nearer measured depth (occluders) and missing depth carry no evidence. Returns the offset (m, along the
    part's +x axis) only when the minimum is clear and inside the search range."""
    tic = perf_counter()
    base = dict(ok=False, delta_m=None, frame_s=float(spec['frame_s']))

    def done(reason, **kw):
        return dict(base, reason=reason, elapsed_ms=round((perf_counter() - tic) * 1000, 3), **kw)

    if depth_m is None:
        return done('depth required')
    K = np.asarray(spec.get('K', intrinsics(depth_m.shape)))
    V, N, tree, Tc, R, t, cam, sgn, u_e, win = _near_end(spec, T_rack_part)
    Ms, Mn = V[win][::2], N[win][::2]
    h, w = depth_m.shape
    W0 = Ms @ R.T + t
    front = (W0 @ Tc[:3, :3].T + Tc[:3, 3])[:, 2] > .05
    if front.sum() < END_MIN_SAMPLES:
        return done('near end behind the camera')
    uv = _project(W0[front], Tc, K)
    x0, y0 = np.maximum(np.floor(uv.min(0)) - 40, 0).astype(int)
    x1, y1 = np.minimum(np.ceil(uv.max(0)) + 40, [w - 1, h - 1]).astype(int)
    if x1 - x0 < 12 or y1 - y0 < 12:
        return done('near end outside the image')
    v, u = np.mgrid[y0:y1 + 1, x0:x1 + 1].reshape(2, -1)
    z = depth_m[v, u]
    ok = np.isfinite(z) & (z > .06) & (z < 3.)
    v, u, z = v[ok], u[ok], z[ok]
    C = np.column_stack([(u - K[0, 2]) * z / K[0, 0], (v - K[1, 2]) * z / K[1, 1], z])
    L = ((C - Tc[:3, 3]) @ Tc[:3, :3] - t) @ R
    lo, hi = V.min(0), V.max(0)
    keep = (sgn * L[:, 0] > u_e - END_WINDOW_M) & (sgn * L[:, 0] < u_e + END_BEYOND_M)
    keep &= (L[:, 1] > lo[1] - .01) & (L[:, 1] < hi[1] + .01) & (L[:, 2] > lo[2] + .003) & (L[:, 2] < hi[2] + .01)
    L = L[keep]
    base['points'] = int(len(L))
    if len(L) < END_MIN_POINTS:
        return done('insufficient near-end surface')
    L = L[np.linspace(0, len(L) - 1, min(len(L), 2000)).astype(int)]
    grid = np.arange(-END_SEARCH_M, END_SEARCH_M + END_STEP_M / 2, END_STEP_M)
    cost, counts = [], []
    for dl in grid:
        dist, _ = tree.query(L - [sgn * dl, 0, 0])
        a = float(np.mean(np.minimum(dist, END_CAP_M))) / END_CAP_M
        Wm = W0 + sgn * dl * R[:, 0]
        facing = np.einsum('ij,ij->i', cam - Wm, Mn @ R.T) > 0
        Cm = Wm[facing] @ Tc[:3, :3].T + Tc[:3, 3]
        ahead = Cm[:, 2] > .05
        q = Cm[ahead] @ K.T
        px = np.round(q[:, :2] / q[:, 2:3]).astype(int)
        inside = (px[:, 0] >= 0) & (px[:, 0] < w) & (px[:, 1] >= 0) & (px[:, 1] < h)
        D = depth_m[px[inside, 1], px[inside, 0]]
        zc = Cm[ahead][inside, 2]
        valid = np.isfinite(D) & (D > .06) & (D < 3.)
        b = float(np.mean(valid & (D > zc + END_FREE_M))) if inside.any() else 1.
        cost.append(a + b)
        counts.append(int(inside.sum()))
    cost = np.asarray(cost)
    k = int(np.argmin(cost))
    probe = int(round(END_PROBE_M / END_STEP_M))
    rise = min(cost[max(k - probe, 0)], cost[min(k + probe, len(grid) - 1)]) - cost[k]
    delta = float(sgn * grid[k])
    base.update(samples=counts[k], cost=round(float(cost[k]), 4), rise=round(float(rise), 4),
                delta_mm=round(1000 * delta, 1), near_end='+x' if sgn > 0 else '-x')
    if counts[k] < END_MIN_SAMPLES:
        return done('near end not in view')
    if abs(grid[k]) > END_EDGE_M:
        return done('offset at the search edge')
    if rise < END_MARGIN:
        return done('no clear long-axis minimum')
    base.update(ok=True, delta_m=delta)
    return done('near end registered')
