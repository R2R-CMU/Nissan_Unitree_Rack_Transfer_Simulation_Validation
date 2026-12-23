"""Run B entry function: corrected rest of the insertion path from a measured stop.

Built on trimstack/insert_route.py (Workcell: the approved workcell model under TRIM_ROOT, read only). No job-folder or
recording data is read here; the nominal path is an argument (prepare()).

Conventions
- joints: 8 values, 7 right-arm joints in ARM_JOINTS order then the waist yaw (rad).
- base6: planner pelvis label (x, y, z [m], roll, pitch, yaw [rad]) of the physical pose; base6_from_pose() converts a
  simulation pelvis pose (position m, quaternion w, x, y, z; attitude Rz(yaw) Ry(pitch) Rx(roll)).
- W: 4x4 in-hand pose, wrist frame -> part frame, metres.
- F: finger joints (planner order).

Rules (mm, from the wrist/part/body/arm clearances): arm_rack 5, body_rack 30, part_rack 3, arm_body 5, part_body 10;
joint margin 0.05 rad. Speed 0.85 rad/s and acceleration 0.8 rad/s^2 on the output.
"""
import math
import time

import mujoco
import numpy as np
from scipy.spatial.transform import Rotation as Rot

from trimstack.insert_route import (ARM_JOINTS, POS_TOL_MM, ROT_TOL_RAD, Workcell, _mat_to_quat, smooth_timelaw)

RULES = (('arm_rack', 5.0), ('body_rack', 30.0), ('part_rack', 3.0), ('arm_body', 5.0), ('part_body', 10.0))
MARGIN = 0.05
VL, AL = 0.85, 0.8
STEP_MAX = 0.15
WAIST_STEP_MAX = 0.08     # limit on the change of the waist correction between knots (the planned waist motion itself is not limited)
WAIST_BOUND = 0.9
EVERY = 50              # IK at every 50th row of the path (0.5 s), the rest is interpolated
KNOT_STRIDE = 5

_cell = None
_pv = None


def cell():
    """The workcell, built once from TRIM_ROOT (design model)."""
    global _cell
    if _cell is None:
        _cell = Workcell(waist_bound=WAIST_BOUND)
    return _cell


def _part_mesh():
    """Part vertices in the part frame, from the design model."""
    global _pv
    if _pv is None:
        c = cell(); m = c.m
        bid = m.joint('part_S15_free').bodyid[0]
        pts = []
        for g in range(m.ngeom):
            if m.geom_bodyid[g] == bid and m.geom_type[g] == 7 and m.geom_contype[g]:
                mid = m.geom_dataid[g]; a = m.mesh_vertadr[mid]; n = m.mesh_vertnum[mid]
                Rl = np.empty((3, 3))
                mujoco.mju_quat2Mat(Rl.reshape(-1), m.geom_quat[g])
                pts.append(m.mesh_vert[a:a + n] @ Rl.T + m.geom_pos[g])
        _pv = np.vstack(pts)
    return _pv


def _lims():
    m = cell().m
    ids = [m.joint(n).id for n in ARM_JOINTS]
    return m.jnt_range[ids, 0], m.jnt_range[ids, 1]


def base6_from_pose(pos, quat_wxyz):
    """Simulation pelvis pose -> planner base6 label (same attitude, Rx Ry Rz label read back by set_state)."""
    q = np.asarray(quat_wxyz, float)
    R = Rot.from_quat([q[1], q[2], q[3], q[0]])
    yaw, pitch, roll = R.as_euler('zyx')
    return np.r_[np.asarray(pos, float), roll, pitch, yaw]


def wrist_T(base, joints):
    c = cell()
    c.set_state(np.asarray(base, float), np.asarray(joints[:7], float), float(joints[7]), np.zeros(7))
    p, R = c.wrist(); T = np.eye(4); T[:3, :3] = R; T[:3, 3] = p
    return T


def leading_front_x(pos, quat_wxyz):
    """Largest x of the part vertices (the leading front), metres."""
    q = np.asarray(quat_wxyz, float)
    Rm = Rot.from_quat([q[1], q[2], q[3], q[0]]).as_matrix()
    return float((_part_mesh() @ Rm.T + pos)[:, 0].max())


def clear(base, q8, W, F):
    """Rule clearances (mm) and the rule that fails, if any."""
    c = cell().clearances(np.asarray(base, float), q8[:7], q8[7], W, F)
    cl = {k: 1e3 * float(c[k][0]) for k, _ in RULES}
    lo, hi = _lims()
    mg = float(np.minimum(q8[:7] - lo, hi - q8[:7]).min())
    bad = [k for k, lim in RULES if cl[k] < lim]
    return bad, cl, mg


# Joints the route does not plan: they come from the encoders of the measured stop, all of them, never from a file.
POSTURE_NAMES = (
    'left_ankle_pitch_joint', 'left_ankle_roll_joint', 'left_elbow_joint', 'left_hand_index_0_joint', 'left_hand_index_1_joint',
    'left_hand_middle_0_joint', 'left_hand_middle_1_joint', 'left_hand_thumb_0_joint', 'left_hand_thumb_1_joint',
    'left_hand_thumb_2_joint', 'left_hip_pitch_joint', 'left_hip_roll_joint', 'left_hip_yaw_joint', 'left_knee_joint',
    'left_shoulder_pitch_joint', 'left_shoulder_roll_joint', 'left_shoulder_yaw_joint', 'left_wrist_pitch_joint',
    'left_wrist_roll_joint', 'left_wrist_yaw_joint', 'right_ankle_pitch_joint', 'right_ankle_roll_joint',
    'right_hip_pitch_joint', 'right_hip_roll_joint', 'right_hip_yaw_joint', 'right_knee_joint', 'waist_pitch_joint',
    'waist_roll_joint')


class PostureError(ValueError):
    pass


def set_posture(posture):
    """Apply the measured posture (dict name -> rad, all POSTURE_NAMES). Missing or non-finite values are refused."""
    if posture is None:
        raise PostureError('posture missing')
    missing = [n for n in POSTURE_NAMES if n not in posture]
    if missing:
        raise PostureError('posture incomplete, missing %d joints: %s' % (len(missing), ', '.join(missing[:5])))
    vals = {n: float(posture[n]) for n in POSTURE_NAMES}
    if not all(np.isfinite(v) for v in vals.values()):
        raise PostureError('posture has non-finite values')
    cell().set_posture(vals)


def prepare(q_rows, base_rows, W_old, F, path_posture):
    """Once per nominal path, with the path's own posture (path_posture, all POSTURE_NAMES): planned rows (N x 8), planner
    base6 rows (N x 6), planned in-hand pose W_old (4x4), fingers (7). Stores the planned part pose of every row (the targets
    of the entry), its leading front and its length along the path."""
    set_posture(path_posture)
    Tpart = []; front = []; pts = []
    for k in range(len(q_rows)):
        Tp = wrist_T(base_rows[k], q_rows[k]) @ np.asarray(W_old, float)
        Tpart.append(Tp); front.append(leading_front_x(Tp[:3, 3], _mat_to_quat(Tp[:3, :3]))); pts.append(Tp[:3, 3])
    pts = np.array(pts)
    seg = np.r_[0, np.cumsum(np.linalg.norm(np.diff(pts, axis=0), axis=1))]
    return dict(q=np.asarray(q_rows, float), base=np.asarray(base_rows, float), W=np.asarray(W_old, float),
                F=np.asarray(F, float), Tpart=np.array(Tpart), front=np.array(front), seg=seg)


def shape(prepared, mouth_dy_mm, end_dz_mm, rest_ramp_m):
    """Part shift per row: +mouth_dy (y) at the mouth tapering to 0 at the end; +end_dz (z) over the last rest_ramp_m."""
    N = len(prepared['q'])
    if not (prepared['front'] >= 0.0).any():
        raise ValueError('the planned part front never reaches the rack plane (x = 0): no mouth in this path')
    km = int(np.argmax(prepared['front'] >= 0.0))
    w_m = np.clip(1 - (np.arange(N) - km) / max(N - 1 - km, 1), 0, 1); w_m[:km + 1] = 1.0
    to_end = prepared['seg'][-1] - prepared['seg']
    w_z = np.clip(1 - to_end / rest_ramp_m, 0, 1)
    return w_m[:, None] * np.array([0, mouth_dy_mm * 1e-3, 0])[None] + w_z[:, None] * np.array([0, 0, end_dz_mm * 1e-3])[None]


def correct_entry(prep, joints_now, W_new, body_now, part_shift, every=EVERY, knot_stride=KNOT_STRIDE):
    """Corrected rest from the measured stop. Returns dict(ok, reason, t, q, ...)."""
    t0 = time.perf_counter()
    c = cell()
    Q = prep['q']; base_plan = prep['base']; N = len(Q); W_old = prep['W']; F = prep['F']
    joints_now = np.asarray(joints_now, float)[:8]; W_oi = np.linalg.inv(W_new)
    lo, hi = _lims()
    idx = sorted(set(list(range(0, N, every)) + [N - 1]))
    dq_at = {}; prev = joints_now.copy(); n_ik = 0; prev_dq = joints_now - Q[0]
    for k in idx:
        Tgoal = prep['Tpart'][k] @ W_oi          # planned part pose of row k (path posture, planned body)
        Tgoal = Tgoal.copy(); Tgoal[:3, 3] += part_shift[k]
        best = None
        for seed in (prev, Q[k]):
            q, pe, re = c._ik_ok(Tgoal, seed, np.asarray(body_now, float)); n_ik += 1
            q = np.asarray(q, float)
            if pe > POS_TOL_MM or re > ROT_TOL_RAD:
                continue
            if np.abs((q - Q[k]) - prev_dq)[:7].max() > STEP_MAX or abs((q[7] - Q[k][7]) - prev_dq[7]) > WAIST_STEP_MAX:
                continue
            if np.minimum(q[:7] - lo, hi - q[:7]).min() < MARGIN:
                continue
            best = q; break
        if best is None:
            return dict(ok=False, reason='no IK within step %.2f rad and margin at nominal row %d' % (STEP_MAX, k),
                        compute_s=time.perf_counter() - t0)
        dq_at[k] = best - Q[k]; prev = best; prev_dq = dq_at[k]
    ks = np.array(sorted(dq_at)); DQ = np.array([dq_at[k] for k in ks])
    rows = np.arange(0, N, knot_stride)
    if rows[-1] != N - 1:
        rows = np.r_[rows, N - 1]
    dq_rows = np.stack([np.interp(rows, ks, DQ[:, j]) for j in range(8)], axis=1)
    knots = np.vstack([joints_now[None], Q[rows] + dq_rows])
    TL = smooth_timelaw(knots, vmax=VL, amax=AL, acc_check=AL, hz=100.0, pad_s=0.05, sigma_s=0.03)
    if not TL['stats']['converged']:
        return dict(ok=False, reason='speed or acceleration limit not met by the time law', compute_s=time.perf_counter() - t0)
    q_out = np.asarray(TL['q'], float); t_out = np.asarray(TL['t'], float) - float(TL['t'][0])
    if (np.abs(q_out[:, 7]) > WAIST_BOUND).any():
        return dict(ok=False, reason='waist bound exceeded on the output', compute_s=time.perf_counter() - t0)
    jm = np.minimum(q_out[:, :7] - lo, hi - q_out[:, :7]).min(axis=1)
    if (jm < MARGIN).any():
        i_bad = int(np.argmax(jm < MARGIN))
        return dict(ok=False, reason='joint margin at output row %d' % i_bad, compute_s=time.perf_counter() - t0)
    for i in range(len(q_out)):
        bad, cl, mg = clear(body_now, q_out[i], W_new, F)
        if bad:
            return dict(ok=False, reason='rule %s on output row %d (t %.2f s)' % (bad, i, t_out[i]),
                        compute_s=time.perf_counter() - t0)
    return dict(ok=True, reason='', t=t_out, q=q_out, n_ik=n_ik, compute_s=time.perf_counter() - t0)


def plan_entry(joints_now, body_now_b6, W_meas, prepared, posture, mouth_dy_mm=12.0, end_dz_mm=4.0, rest_ramp_m=0.10):
    """Run B entry from the stop. posture: the measured non-moving joints at the stop (dict). Returns dict(ok, reason, t, q,
    compute_s, used_s); used_s = compute time rounded up to 0.5 s. A missing posture is refused, not filled."""
    try:
        set_posture(posture)
    except PostureError as e:
        return dict(ok=False, reason=str(e), compute_s=0.0, used_s=0.0)
    try:
        sh = shape(prepared, mouth_dy_mm, end_dz_mm, rest_ramp_m)
    except ValueError as e:
        return dict(ok=False, reason=str(e), compute_s=0.0, used_s=0.0)
    r = correct_entry(prepared, joints_now, np.asarray(W_meas, float), np.asarray(body_now_b6, float), sh)
    used = math.ceil(r['compute_s'] / 0.5) * 0.5
    out = dict(ok=r['ok'], reason=r['reason'], compute_s=r['compute_s'], used_s=used)
    if r['ok']:
        out.update(t=r['t'], q=r['q'])
    return out
