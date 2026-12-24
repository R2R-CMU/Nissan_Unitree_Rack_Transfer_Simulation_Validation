"""Start choice for the feet gate: score candidate poses by the CAD-rendered depth on one fixed pixel set.

The pixel set (measured depth valid and below MAX_DEPTH_M, on a GRID_STEP pixel grid, without the robot's own arm, hand and
part as seen in the CAD render) is computed once from the first picture. For each candidate pelvis pose the expected depth of
the CAD scene at those pixels is found by ray casting (mj_multiRay, the same pinhole model as the fit). The score is the mean
over ALL pixels of the set of min(|measured - expected|, TRUNC_M); a pixel where the CAD expects no surface counts TRUNC_M.
Lowest score wins; a second, different solution within AMBIGUOUS_FRAC of the best is 'ambiguous'.
"""
import math

import mujoco as mj
import numpy as np

from .rest_pose import euler_zyx_to_quat
from .transfer_place import PLACE_BASE_Z

TRUNC_M = 0.030
SATURATED_FRAC = 0.9                     # a best score at 90 % of the truncation: no pixel agrees with the CAD: refused by name
MAX_DEPTH_M = 1.6
GRID_STEP = 4
AMBIGUOUS_FRAC = 0.20
ROBOT_BODY_PREFIXES = ('right_', 'left_')
PART_NAME_HINTS = ('part', 'S15')   # the approach model has no held-part body: these match nothing there (the part is NOT masked)


def _camera(m, d, range_fit, lat_fit, yaw_deg, q_joints, roll, pitch, base_qpos=None):
    """Pelvis pose and robot joints set on top of base_qpos (the recorded scene: part and objects in place)."""
    if base_qpos is not None:
        d.qpos[:] = np.asarray(base_qpos, float)
    d.qpos[0:3] = [-float(range_fit), float(lat_fit), PLACE_BASE_Z]
    d.qpos[3:7] = euler_zyx_to_quat(math.radians(float(yaw_deg)), pitch, roll)
    d.qpos[7:7 + len(q_joints)] = np.asarray(q_joints, float)
    mj.mj_kinematics(m, d)
    mj.mj_camlight(m, d)
    c = m.cam('g1_head_rgb').id
    return d.cam_xpos[c].copy(), d.cam_xmat[c].reshape(3, 3).copy(), float(m.cam_fovy[c])


def _cast(m, d, origin, pix_v, pix_u, shape, fovy, xmat):
    """Depth along the optical axis (z) and hit body id for the pixels (pix_v, pix_u) of an image of the given shape."""
    H, W = shape
    f = .5 * H / np.tan(np.radians(fovy) / 2)
    a = np.stack([(pix_u - (W - 1) / 2) / f, -(pix_v - (H - 1) / 2) / f, -np.ones(pix_u.shape[0])], -1)
    n = np.linalg.norm(a, axis=1)
    w = np.ascontiguousarray((a / n[:, None]) @ xmat.T)
    gid = np.full(pix_u.shape[0], -1, np.int32)
    s = np.full(pix_u.shape[0], -1.0)
    mj.mj_multiRay(m, d, np.asarray(origin, float), w.ravel(), None, 1, -1, gid, s, None, pix_u.shape[0], 10.0)
    depth = np.where(s > 0, s / n, np.nan)
    body = np.where(gid >= 0, m.geom_bodyid[np.clip(gid, 0, None)], -1)
    return depth, body


def own_bodies(m):
    """Body ids of the robot arms and the held part (names from the model)."""
    out = set()
    for b in range(m.nbody):
        name = mj.mj_id2name(m, mj.mjtObj.mjOBJ_BODY, b) or ''
        if name.startswith(ROBOT_BODY_PREFIXES) or any(h in name for h in PART_NAME_HINTS):
            out.add(b)
    return out


def pixel_set(m, measured, range_fit, lat_fit, yaw_deg, q_joints, roll, pitch, base_qpos=None):
    """Fixed pixel set from the first picture: dict(v, u, meas, shape, fovy). Built once. range_fit is the positive range (the
    camera setup negates it). The held part is not masked: the approach model has no part body (see PART_NAME_HINTS)."""
    d = mj.MjData(m)
    origin, xmat, fovy = _camera(m, d, range_fit, lat_fit, yaw_deg, q_joints, roll, pitch, base_qpos)
    meas_full = np.asarray(measured, float)
    H, W = meas_full.shape
    v, u = np.mgrid[0:H:GRID_STEP, 0:W:GRID_STEP]
    v = v.ravel(); u = u.ravel()
    meas = meas_full[v, u]
    _, body = _cast(m, d, origin, v.astype(float), u.astype(float), (H, W), fovy, xmat)
    own = np.isin(body, list(own_bodies(m)))
    keep = (meas > 0.05) & (meas < MAX_DEPTH_M) & ~own
    return dict(v=v[keep].astype(float), u=u[keep].astype(float), meas=meas[keep], shape=(H, W))


def score(m, pix, range_fit, lat_fit, yaw_deg, q_joints, roll, pitch, base_qpos=None):
    """Mean over the fixed pixel set of min(|measured - expected|, TRUNC_M)."""
    d = mj.MjData(m)
    origin, xmat, fovy = _camera(m, d, range_fit, lat_fit, yaw_deg, q_joints, roll, pitch, base_qpos)
    depth, _ = _cast(m, d, origin, pix['v'], pix['u'], pix['shape'], fovy, xmat)
    diff = np.where(np.isfinite(depth), np.abs(pix['meas'] - depth), TRUNC_M)
    return float(np.mean(np.minimum(diff, TRUNC_M)))


SAME_LAT_M = 0.005
SAME_YAW_DEG = 0.5
RANGE_SEEDS_M = (-0.040, 0.0, 0.040)     # offsets from the odometry range (the transit fit has no lateral input: it is pinned at y=0)
MIN_PIXELS = 2000                         # fewer pixels in the fixed set: refused by name (no choice on a near-empty picture)
LAT_CANDIDATES_MM = (-60, -30, 0, 30, 60) # lateral candidates around the odometry lateral: scored per candidate as the post check
POST_CHECK_M = 0.070                      # the best lateral candidate must lie within half the 141 mm post pitch of the fit lateral


def coarse_start(m, root, depth, joints, q_att, odo_range, odo_lat, fit=None, imu_roll_pitch=None, quat_yaw_deg=None):
    """Coarse start on the first picture. Returns dict(status, reason, range, lat, yaw_deg, score, second, ...).

    The transit rest fit does not take a lateral seed (its pelvis is pinned at y=0 and the lateral comes from the post edge), so the
    fits are cached per range seed (3 distinct fits at most). Each distinct solution is scored on the fixed pixel set at its own pose
    (score = the choice). The score is also evaluated at each lateral candidate (odometry lateral + LAT_CANDIDATES_MM) with the fit's
    range and yaw: the candidate with the lowest score must lie within POST_CHECK_M of the fit lateral, else refused 'post mismatch'
    (the independent check of which post was used). Lowest score wins; a second distinct solution within AMBIGUOUS_FRAC of the best
    gives 'ambiguous'. The odometry guard is applied by the caller (centred on the odometry, not on the choice).
    fit: callable (depth, joints, q, b, root, model=) -> (range, heading_rad, lateral) or None (default: rest_feet.transit_rest_fit).
    """
    import math
    from . import rest_feet as F
    fit = fit or F.transit_rest_fit
    imu_rp = imu_roll_pitch or F.imu_roll_pitch
    yaw_att = (quat_yaw_deg or _quat_yaw_deg)(q_att)
    roll, pitch = imu_rp(q_att)
    pix = pixel_set(m, depth, float(odo_range), float(odo_lat), yaw_att, joints, roll, pitch)
    if pix['meas'].size < MIN_PIXELS:
        return dict(status='refused', reason='too few pixels for the choice (%d)' % pix['meas'].size)
    sols = []
    for dr in RANGE_SEEDS_M:
        out = fit(depth, joints, q_att, float(odo_range) + dr, root, model=m)
        if out is None:
            continue
        rng, h, lat = out
        if not (math.isfinite(rng) and math.isfinite(h) and math.isfinite(lat)):
            continue                                   # a non-finite fit is not a solution (counted by the caller as no fit)
        yaw = yaw_att + math.degrees(h)
        if any(abs(lat - s['lat']) <= SAME_LAT_M and abs(yaw - s['yaw']) <= SAME_YAW_DEG and abs(rng - s['range']) <= SAME_LAT_M
               for s in sols):
            continue
        sc = score(m, pix, rng, lat, yaw, joints, roll, pitch)
        cand = []
        for c in LAT_CANDIDATES_MM:
            lc = float(odo_lat) + c * 1e-3
            cand.append((score(m, pix, rng, lc, yaw, joints, roll, pitch), lc))
        if not (math.isfinite(sc) and all(math.isfinite(v) for v, _ in cand)):
            return dict(status='refused', reason='score not finite')
        sols.append(dict(range=rng, lat=lat, yaw=yaw, score=sc, seed=dr, cand=cand))
    if not sols:
        return dict(status='refused', reason='no fit from any range seed')
    sols.sort(key=lambda s: s['score'])
    best = sols[0]
    if best['score'] >= SATURATED_FRAC * TRUNC_M:
        return dict(status='refused', reason='no pixel agreement (score %.4f m)' % best['score'])
    second = sols[1] if len(sols) > 1 else None
    if second is not None and second['score'] <= best['score'] * (1 + AMBIGUOUS_FRAC):
        return dict(status='refused', reason='ambiguous', best=best, second=second)
    lc = min(best['cand'])[1]
    if not (abs(lc - best['lat']) <= POST_CHECK_M):     # NaN-safe
        return dict(status='refused', reason='post mismatch', best=best, cand_lat=lc)
    return dict(status='accepted', range=best['range'], lat=best['lat'], yaw_deg=best['yaw'], score=best['score'],
                second=None if second is None else second['score'], seed=best['seed'], cand_lat=lc)


def _quat_yaw_deg(q):
    from .rest_pose import quat_yaw_deg
    return quat_yaw_deg(q)
