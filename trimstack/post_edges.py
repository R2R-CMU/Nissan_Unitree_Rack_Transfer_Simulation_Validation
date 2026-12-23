"""Second feature for the rest fit: the front face of the target post, read from the head depth picture at the stand.

Rack CAD (front faces at x = 0, nominal design; rack frame lateral y):
  target post, visible front face from E1 at y -0.150 toward -y:
    upper band z 0.744 to 1.310 (and z 1.035 to 1.300 top rows): ends at E2 y -0.180, width 30 mm
    lower band z 0.552 to 0.738: ends at E2 y -0.202, width 52 mm
Per image row the face is the longest run (dropped pixels bridged) of depth points with |x| < FACE_XTOL (on the plane x = 0) and the row's band
z range. E1 is the run end at the larger y. The lateral is lat_fit + (E1_design - E1_observed), so a fit pose that is off by a
pelvis shift is corrected by the picture itself.

Acceptance (all fixed before the planted and perturbed cases were run):
  a band is used only with at least MIN_ROWS rows (image step 2), median width within WIDTH_TOL_M of its design width,
  and the two bands' lateral values agree within BAND_AGREE_M.
  A refusal names the first failing check. Exchanged or wrong-width edges fail the width check; a deleted E1 or an arm over E2
  shortens the run and fails the width check.

Limits: yaw error goes straight into lat (about 8 mm per degree at the stand, measured on one walk), so a yaw error is not
removed by this feature; consumers must carry the yaw bound. Both bands are required: a band with too few rows or the wrong width refuses the
measure (no single-band fallback; the source rack post shares the upper width, so the lower band is the only check against it).
A deleted E1 strip smaller than about 2.7 mm is not detected by the width check.
Fit shifts of about +0.09 m and beyond refuse on the lower band width (its far end moves): fail-safe, outside the odometry window. Lateral moves of more than FIT_LAT_LIMIT_M from the fit are refused.

Evaluation on the seven walks (truth pose, end_sensor.npz 540 x 960): E1 at -0.1500 to -0.1501 in every walk, widths 29.7 and
51.7 mm, mount perturbation of 2 mm and 0.5 deg gives a median lateral error of about 1 mm with max 5.7 mm (not removed by this
feature: the camera mount error moves both edges together).
"""
import math

import mujoco as mj
import numpy as np

from .rest_pose import euler_zyx_to_quat
from .transfer_place import PLACE_BASE_Z, imu_roll_pitch
from .vision import intrinsics

Y_E1_RACK = -0.150   # same edge as rest_pose.POST_EDGE_Y (rack frame)
UPPER_Z = (0.744, 1.310)
LOWER_Z = (0.552, 0.738)
WIDTH_UPPER_M = 0.030
WIDTH_LOWER_M = 0.052
WIDTH_TOL_M = 0.003
FACE_XTOL_M = 0.012
MIN_RUN = 5
ROW_STEP = 2
MIN_ROWS = 15
BAND_AGREE_M = 0.003
FIT_LAT_LIMIT_M = 0.10          # refuse when the picture moves the lateral by more than this from the fit
Y_WINDOW = (-0.30, -0.02)       # run search window in rack y (wide enough for a 0.12 m fit error)


def _pose_camera(m, range_fit, lat_fit, yaw_fit, q_joints, roll, pitch):
    d = mj.MjData(m)
    d.qpos[0:3] = [-float(range_fit), float(lat_fit), PLACE_BASE_Z]
    d.qpos[3:7] = euler_zyx_to_quat(math.radians(float(yaw_fit)), pitch, roll)
    d.qpos[7:] = np.asarray(q_joints, float)
    mj.mj_kinematics(m, d)
    mj.mj_camlight(m, d)
    return d.cam('g1_head_rgb')


def face_points(m, depth, range_fit, lat_fit, yaw_fit, q_joints, imu_wxyz):
    """Rack-frame points for every image pixel (H, W, 3) and the valid mask. yaw_fit in degrees (record convention)."""
    roll, pitch = imu_roll_pitch(imu_wxyz)
    cam = _pose_camera(m, range_fit, lat_fit, yaw_fit, q_joints, roll, pitch)
    dep = np.asarray(depth, float)
    H, W = dep.shape
    K = intrinsics(dep.shape).astype(float)
    v, u = np.mgrid[0:H, 0:W]
    P = np.stack([(u - K[0, 2]) * dep / K[0, 0], (K[1, 2] - v) * dep / K[1, 1], -dep], -1)
    P = P @ cam.xmat.reshape(3, 3).T + cam.xpos
    ok = (dep > 0.05) & (dep < 3.0)
    return P, ok


MAX_DROPPED_PX = 2      # runs separated by at most this many dropped pixels are one face (depth dropout)


def band_rows(P, ok, zlo, zhi, ylo=Y_WINDOW[0], yhi=Y_WINDOW[1]):
    """Per row (step ROW_STEP): (y at E1 side, y at E2 side) of the longest face run inside the band. A run is a set of face
    points (|x| < FACE_XTOL_M, band z, inside the y window) with at most MAX_DROPPED_PX missing columns between them, so
    depth dropout does not split the face."""
    out = []
    for r in range(0, P.shape[0], ROW_STEP):
        x, y, z = P[r, :, 0], P[r, :, 1], P[r, :, 2]
        g = ok[r] & (np.abs(x) < FACE_XTOL_M) & (z > zlo) & (z < zhi) & (y > ylo) & (y < yhi)
        idx = np.flatnonzero(g)
        if idx.size < MIN_RUN:
            continue
        runs = np.split(idx, np.flatnonzero(np.diff(idx) > MAX_DROPPED_PX + 1) + 1)
        best = max(runs, key=len)
        if len(best) < MIN_RUN:
            continue
        out.append((y[best].max(), y[best].min()))
    return np.array(out)


def _band(P, ok, zr, design_w, label):
    rows = band_rows(P, ok, zr[0], zr[1])
    if len(rows) < MIN_ROWS:
        return dict(status='refused', kind='rows', reason='rows %d < %d (%s)' % (len(rows), MIN_ROWS, label), rows=len(rows))
    yhi = float(np.median(rows[:, 0]))
    ylo = float(np.median(rows[:, 1]))
    width = yhi - ylo
    if abs(width - design_w) > WIDTH_TOL_M:
        return dict(status='refused', kind='width', reason='width %.1f mm not %.0f mm (%s)' % (1e3 * width, 1e3 * design_w, label),
                    rows=len(rows))
    return dict(status='ok', yhi=yhi, rows=len(rows), width=width)


def measure_post_edges(m, depth, range_fit, lat_fit, yaw_fit, q_joints, imu_wxyz):
    """Second feature. Returns dict(status 'ok'|'refused', reason, lat, rows, bands) with lat from E1 in the rack frame.

    The fit pose (range_fit, lat_fit, yaw_fit, q_joints, imu_wxyz) places the camera; the picture supplies E1 and E2.
    """
    P, ok = face_points(m, depth, range_fit, lat_fit, yaw_fit, q_joints, imu_wxyz)
    up = _band(P, ok, UPPER_Z, WIDTH_UPPER_M, 'upper')
    lo = _band(P, ok, LOWER_Z, WIDTH_LOWER_M, 'lower')
    bands = {'upper': up, 'lower': lo}
    rows_all = sum(b.get('rows', 0) for b in bands.values())
    wrong = [b for b in bands.values() if b.get('kind') == 'width']
    if wrong:
        # a visible band with the wrong width means E1 or E2 is not where the design says (deleted strip, arm, false match)
        return dict(status='refused', reason=wrong[0]['reason'], lat=None, rows=rows_all, bands=bands)
    missing = [b for b in bands.values() if b['status'] != 'ok']
    if missing:
        # both bands are required: the source post shares the upper-band width, so the lower band is the only check against it
        return dict(status='refused', reason='band not visible: ' + missing[0]['reason'], lat=None, rows=rows_all, bands=bands)
    good = list(bands.values())
    lats = [lat_fit + (Y_E1_RACK - b['yhi']) for b in good]
    if len(lats) == 2 and abs(lats[0] - lats[1]) > BAND_AGREE_M:
        return dict(status='refused', reason='bands disagree %.1f mm' % (1e3 * abs(lats[0] - lats[1])), lat=None, rows=rows_all, bands=bands)
    lat = float(np.mean(lats))
    if abs(lat - lat_fit) > FIT_LAT_LIMIT_M:
        return dict(status='refused', reason='lateral moved %.1f mm from fit' % (1e3 * (lat - lat_fit)), lat=None, rows=rows_all, bands=bands)
    return dict(status='ok', reason=None, lat=lat, rows=rows_all, bands=bands)
