"""Rack-referenced lateral position of the base from the head depth frame (dev flag lateral_walls, default off).

Inputs to the wall fit: the rack model (wall plates read from the policy's own rack geoms, selected by a name
prefix supplied by the caller, e.g. 'source'), the head depth image, and a camera pose guess (odometry pose through
make_spec). Output: the lateral offset of the walls in the guessed camera frame, the wall count, the spread between
walls, the pitch margin, and an optional yaw slope. No simulator pose, segmentation or part pose enters.

Method. Depth points are kept when their surface normal (rack frame, from neighbouring depth pixels) is lateral,
|n_y| > NY_MIN: this selects the wall faces and rejects shelf plates, the rack back and the front plane. For each
offset w within one wall-to-wall spacing of the model, points within WALL_BAND_M of (wall + w) are counted, walls with
enough points first. The best w is the lateral offset of the walls in the guessed camera frame. Each wall's own peak
is then taken near w; the fit is refused unless MIN_WALLS walls agree within WALL_SPREAD_M and |w| is well inside
half a spacing (AMBIG_MARGIN_M), so the odometry choice of period is unambiguous.

Wall face term. The camera sees the face of each wall on its own side, so the measured face sits half a wall
thickness from the wall centre. For a wall at y_k with camera y_c the expected face offset is +t/2 when y_c > y_k and
-t/2 otherwise, with t from the model geom. The remaining offset (RESID_M) is an empirical residual, not derived here;
it is calibrated on S07 recaptures and tested on S08 (NOTES 54). The base lateral error is
e = w - face_term - RESID_M (guessed minus true, metres), so the corrected base y is nom_y - e.
"""
import numpy as np
import mujoco as mj
from scipy.ndimage import median_filter, uniform_filter

NY_MIN = .8
WALL_BAND_M = .0025
DELTA_STEP_M = .0005
MIN_WALL_POINTS = 60
MIN_WALLS = 2
WALL_SPREAD_M = .003
AMBIG_MARGIN_M = .030
MIN_POINTS = 800
PEAK_WIN_M = .006
EDGE_JUMP_M = .03
X_PAD_M = (.03, .02)
RESID_M = .00191       # wall-face residual, calibrated on the 70 S07 recaptures with the nominal depth noise draw (NOTES 54)
MAX_THICK_M = .005
WALL_MERGE_M = .005    # plates whose centres are closer than this are one wall
LAT_AGREE_M = .003    # after the correction, the wall fit must agree with the corrected base within this (NOTES 54)


def rack_walls(m, d, rack):
    """Wall plates of a rack from the model: geoms named `rack`+'divider'/'cheek' that are thin in y.
    Returns dict(y: sorted lateral centres, t: plate thickness per wall, x: usable depth range, z: height range)."""
    mj.mj_kinematics(m, d)
    rows = []
    for g in range(m.ngeom):
        name = m.geom(g).name or ''
        if not name.startswith(rack) or not ('divider' in name or 'cheek' in name):
            continue
        R = d.geom_xmat[g].reshape(3, 3)
        ext = np.abs(R) @ m.geom_size[g]
        if 2 * ext[1] > 2 * MAX_THICK_M:
            continue
        c = d.geom_xpos[g]
        rows.append((float(c[1]), float(2 * ext[1]), float(c[0] - ext[0]), float(c[0] + ext[0]),
                     float(c[2] - ext[2]), float(c[2] + ext[2])))
    if len(rows) < MIN_WALLS:
        return None
    rows = np.asarray(rows)
    # one physical wall can appear as several plates (centres within a few mm): merge them into one wall
    order = np.argsort(rows[:, 0])
    rows = rows[order]
    groups, cur = [], [0]
    for i in range(1, len(rows)):
        if rows[i, 0] - rows[cur[-1], 0] < WALL_MERGE_M:
            cur.append(i)
        else:
            groups.append(cur)
            cur = [i]
    groups.append(cur)
    ys = np.array([rows[g, 0].mean() for g in groups])
    thick = np.array([rows[g, 1].max() for g in groups])
    # the plates of each wall, with their height ranges: the thickness that faces the camera depends on the height
    # (outer cheeks are thicker only in the lower bands), so the fit selects the plates at the points' height
    plates = [rows[g][:, [0, 1, 4, 5]] for g in groups]
    return dict(y=ys, t=thick, plates=plates,
                x=(float(rows[:, 2].max() + X_PAD_M[0]), float(rows[:, 3].min() - X_PAD_M[1])),
                z=(float(rows[:, 4].min()), float(rows[:, 5].max())))


def spacing(ys):
    return float(np.median(np.diff(ys))) if len(ys) > 1 else np.inf


def wall_points(depth, K, T, walls):
    h, w = depth.shape
    v, u = np.mgrid[0:h, 0:w]
    z = depth
    with np.errstate(invalid='ignore'):
        valid = np.isfinite(z) & (z > .15) & (z < 3.)
        # normals from a 5x5 median of the depth (noise draws of the nominal sensor model; NOTES 54), kept only where
        # the whole 5x5 neighbourhood is valid
        z = median_filter(np.where(valid, z, 0.), size=5)
        valid &= uniform_filter(valid.astype(float), size=5) > .999
        C = np.dstack([(u - K[0, 2]) * z / K[0, 0], (v - K[1, 2]) * z / K[1, 1], z])
        dzu = np.zeros_like(C)
        dzv = np.zeros_like(C)
        dzu[:, 3:-3] = C[:, 6:] - C[:, :-6]
        dzv[3:-3, :] = C[6:, :] - C[:-6, :]
        n = np.cross(dzu, dzv)
        n = n / (np.linalg.norm(n, axis=2, keepdims=True) + 1e-12)
        ok = valid.copy()
        ok[:, :3] = ok[:, -3:] = False
        ok[:3, :] = ok[-3:, :] = False
        ok &= np.maximum(np.abs(dzu[..., 2]), np.abs(dzv[..., 2])) < EDGE_JUMP_M
    P = (C[ok] - T[:3, 3]) @ T[:3, :3]
    N = n[ok] @ T[:3, :3]
    keep = np.abs(N[:, 1]) > NY_MIN
    keep &= (P[:, 0] > walls['x'][0]) & (P[:, 0] < walls['x'][1])
    keep &= (P[:, 2] > walls['z'][0]) & (P[:, 2] < walls['z'][1])
    keep &= (P[:, 1] > walls['y'][0] - .03) & (P[:, 1] < walls['y'][-1] + .006)
    return P[keep]


def _visible_face(walls, j, g, s, z):
    """Visible-face displacement of wall j (side s) from its own plates in the height band z of the points: the
    outer face of the plates whose z range holds z (all plates if none does), plus RESID_M towards the camera."""
    pl = walls.get('plates')
    if pl is None:
        return s * (.5 * walls['t'][j] + RESID_M)
    P_ = np.asarray(pl[j], float)
    band = P_[(P_[:, 2] <= z) & (z <= P_[:, 3])]
    if len(band) == 0:
        band = P_
    if s > 0:
        return float(np.max(band[:, 0] + band[:, 1] / 2) - g + RESID_M)
    return -float(g - np.min(band[:, 0] - band[:, 1] / 2) + RESID_M)


# NOTES 55.9 (pre-registered): visibility rule V and runner-up rule R, dev flag visibility_check (default off)
VIS_DEPTH_AGREE_M = 4 * WALL_BAND_M    # 10 mm: measured depth against the predicted nearest face along each ray
VIS_MIN_PIXELS = 400                   # pixels assigned to the nearest wall on a side before that side is tested
VIS_AGREE_FRAC = .5                    # fraction of those pixels that must agree
RUNNER_UP_M = .010                     # offsets at least this far from the chosen one are the runner-up candidates
RUNNER_UP_FRAC = .9                    # a runner-up scoring at least this fraction of the best refuses the fit


def _check_visibility(depth, K, T, walls, grid, w0, w_ref, disp, cam_y, score, deltas):
    """Rule R then rule V. Returns a refusal reason, or '' when the fit may stand.
    Rule V is evaluated at the refined offset w_ref (the fit's own median), not the coarse search offset: a face error
    of 1.5 mm is a depth error of about 17 mm on the oblique rays, so a coarse offset would refuse good fits.
    Rule V: each valid pixel is assigned to the first predicted visible face its ray hits (rack model extents). For the
    nearest wall on each side of the camera with enough assigned pixels, the measured depth must agree with the
    predicted depth for at least VIS_AGREE_FRAC of them."""
    far = np.abs(deltas - w0) >= RUNNER_UP_M
    if far.any() and score[far].max() >= RUNNER_UP_FRAC * score.max():
        return 'lock ambiguous'
    valid = np.isfinite(depth) & (depth > .15) & (depth < 3.)
    v, u = np.nonzero(valid)
    R = np.asarray(T)[:3, :3]
    c_r = -R.T @ np.asarray(T)[:3, 3]                       # camera centre, rack frame
    dirs = np.column_stack([(u - K[0, 2]) / K[0, 0], (v - K[1, 2]) / K[1, 1], np.ones(len(u))])
    d_r = dirs @ R                                          # ray directions, rack frame
    f = np.asarray(grid, float) + w_ref + disp               # predicted visible faces at the refined offset
    with np.errstate(divide='ignore', invalid='ignore'):
        S = (f[None, :] - c_r[1]) / d_r[:, 1:2]
        px = c_r[0] + S * d_r[:, 0:1]
        pz = c_r[2] + S * d_r[:, 2:3]
    hit = (S > 0) & (px > walls['x'][0]) & (px < walls['x'][1]) & (pz > walls['z'][0]) & (pz < walls['z'][1])
    Sh = np.where(hit, S, np.inf)
    first = np.argmin(Sh, axis=1)
    has = np.isfinite(Sh[np.arange(len(first)), first])
    z = depth[v, u]
    sides = [(f > cam_y), (f < cam_y)]
    for side, pick in zip(sides, (np.argmin, np.argmax)):
        cand = np.nonzero(side)[0]
        if len(cand) == 0:
            continue
        j = cand[pick(f[cand])]
        sel = has & (first == j)
        if np.count_nonzero(sel) < VIS_MIN_PIXELS:
            continue
        agree = np.abs(z[sel] - Sh[sel, j]) < VIS_DEPTH_AGREE_M
        if agree.mean() < VIS_AGREE_FRAC:
            return 'face not confirmed'
    return ''


def fit_walls(depth, K, T, walls, visible_face=False, visibility_check=False):
    """Wall fit. In: depth, intrinsics K, camera-to-rack guess T (4x4), rack walls (from rack_walls).
    Out: dict with ok, reason, w_m (guessed-minus-true offset before face term), face_term_m, e_m (base lateral
    error, guessed minus true, after the face term and RESID_M), spread_mm, walls, margin_mm, yaw_slope_rad, points.

    visible_face (dev flag lateral_visible_face, default False; NOTES 55): the face the camera sees is predicted as
    wall + offset + s * (half + RESID_M), with s = +1 when the camera is on the +y side of that face and -1 otherwise.
    The offset search and the per-wall peak window use the median plate thickness of the rack (half = t_median / 2).
    The per-wall face term uses the outer face of the wall's plates in the height band of its observed points
    (_visible_face; the plates of a wall can differ in thickness and height). The separate RESID_M subtraction is not
    applied (e_m = median of the per-wall residuals; face_term_m includes RESID_M in this mode). Walls without a peak
    are skipped, as in the legacy fit; a wall that is skipped can hide a false lock on a subset of walls (NOTES 55.0a).
    With visible_face False the output is the legacy computation, unchanged."""
    out = dict(ok=False, reason='', w_m=None, face_term_m=None, e_m=None, spread_mm=None, walls=0,
               margin_mm=None, yaw_slope_rad=None, points=0)
    if walls is None:
        out['reason'] = 'no rack walls in the model'
        return out
    P = wall_points(depth, K, T, walls)
    out['points'] = int(len(P))
    if len(P) < MIN_POINTS:
        out['reason'] = 'insufficient wall points'
        return out
    grid = walls['y']
    pitch = spacing(grid)
    deltas = np.arange(-pitch / 2, pitch / 2, DELTA_STEP_M)
    cam_y = float(np.linalg.inv(T)[1, 3])     # camera centre, rack frame
    # search and peak window: the median plate thickness of the rack, symmetric (the per-height choice comes after
    # the peak is found; on the S10 to S12 frames the median gives spreads of 1.9 to 2.5 mm, the merged maximum 3.3 to 3.8)
    half_m = .5 * float(np.median(walls['t'])) + RESID_M
    score = np.empty(len(deltas))
    for i, d in enumerate(deltas):
        if visible_face:
            pred = grid + d + np.where(cam_y > grid + d, half_m, -half_m)
        else:
            pred = grid + d
        dist = np.abs(P[:, 1:2] - pred[None, :])
        k = np.argmin(dist, axis=1)
        hit = dist[np.arange(len(P)), k] < WALL_BAND_M
        cnt = np.bincount(k[hit], minlength=len(grid))
        score[i] = 1e6 * np.count_nonzero(cnt >= MIN_WALL_POINTS) + np.count_nonzero(hit)
    w0 = float(deltas[int(np.argmax(score))])
    offs, faces, xs, peak_j = [], [], [], []
    for j, g in enumerate(grid):
        if visible_face:
            s = 1. if cam_y > g + w0 else -1.
            c = g + w0 + s * half_m
        else:
            c = g + w0
        sel = P[np.abs(P[:, 1] - c) < PEAK_WIN_M]
        if len(sel) < MIN_WALL_POINTS:
            continue
        h, e = np.histogram(sel[:, 1], bins=np.arange(c - PEAK_WIN_M, c + PEAK_WIN_M + .0005, .0005))
        centre = e[int(np.argmax(h))] + .00025
        near = sel[np.abs(sel[:, 1] - centre) < WALL_BAND_M]
        if len(near) < MIN_WALL_POINTS:
            continue
        if visible_face:
            face = _visible_face(walls, j, g, s, float(np.median(near[:, 2])))
        else:
            face = 0.5 * walls['t'][j] * (1. if cam_y > g else -1.)
        offs.append(float(np.median(near[:, 1]) - g))
        faces.append(face)
        peak_j.append(j)
        xs.append(float(np.median(near[:, 0])))
    out['walls'] = len(offs)
    if len(offs) < MIN_WALLS:
        out['reason'] = 'too few walls'
        return out
    if visibility_check:
        if not visible_face:
            raise ValueError('visibility_check needs visible_face')
        w_ref = float(np.median(np.asarray(offs) - np.asarray(faces)))
        disp = np.where(cam_y > np.asarray(grid) + w_ref, 1., -1.) * half_m     # walls without a peak: symmetric
        for j, fc in zip(peak_j, faces):
            disp[j] = fc
        why = _check_visibility(depth, K, T, walls, grid, w0, w_ref, disp, cam_y, score, deltas)
        if why:
            out['reason'] = why
            return out
    offs, faces, xs = np.asarray(offs), np.asarray(faces), np.asarray(xs)
    raw = offs - faces                    # the face term is removed per wall before comparing walls
    spread = float(raw.max() - raw.min())
    w = float(np.median(offs))
    out.update(spread_mm=round(spread * 1000, 2), margin_mm=round((pitch / 2 - abs(w)) * 1000, 1),
               w_m=float(np.median(raw)) + float(np.median(faces)), face_term_m=float(np.median(faces)))
    if np.ptp(xs) > .02:
        # depth leverage across the walls: slope of wall offset against depth gives the camera yaw
        out['yaw_slope_rad'] = float(np.polyfit(xs, offs - faces, 1)[0])
    if spread > WALL_SPREAD_M:
        out['reason'] = 'walls disagree'
        return out
    if abs(w) > pitch / 2 - AMBIG_MARGIN_M:
        out['reason'] = 'period ambiguous'
        return out
    e = float(np.median(raw)) if visible_face else float(np.median(raw)) - RESID_M
    out.update(ok=True, reason='walls', e_m=e)
    return out
