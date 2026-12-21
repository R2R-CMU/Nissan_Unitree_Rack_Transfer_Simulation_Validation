"""Hold reconfiguration before the destination raise (development, planner only, default off). Simulation only.

The recorded part1 hold leaves the right arm at its joint limits (shoulder pitch at the upper limit, wrist roll at the
lower limit). The 7-joint arm has a one-dimensional self-motion set for a fixed hand pose; with the waist (3 joints) the
set is four-dimensional. This module

  * margin_configs: finds configurations on that set (hand pose relative to the pelvis kept, or moved by at most a
    small, explicit offset) whose arm and waist joints all keep a joint-limit margin of at least MARGIN_RAD;
  * reconfig_track: plans the in-air move from the measured hold to such a configuration with the hand pose held
    (null-space tracking), and checks it: pose error, continuity, part/hand clearance to racks and body, rack or self
    collision (left arm included) and the motor feedforward with the part load, and its duration at OMEGA_RAD_S.

The move would run after the dock settle and before the raise, so the carry posture itself is not changed. A
configuration with a non-zero hand offset moves the held part relative to the body (reported as hand_offset_*), which
the caller must flag. Inputs are the planner's own (design model, encoders, the estimated in-hand transform). No
simulator truth. Development; gate pending.
"""
import numpy as np
import mujoco as mj
from scipy.spatial.transform import Rotation

from .motion import Unreachable

ARM_Q = slice(36, 43)            # right arm qpos (InsertPlanner convention)
WAIST_Q = slice(19, 22)          # waist yaw, roll, pitch qpos
ARM_V = slice(35, 42)            # matching dof (qvel) indices
WAIST_V = slice(18, 21)
MARGIN_RAD = .15                 # joint-limit margin required on every searched joint
POS_TOL_M, ROT_TOL_RAD = 2e-4, 2e-3   # pose convergence (as _Arm.solve)
N_SEEDS = 160                    # fixed-seed random starts of the margin search
SEED = 20261221
DEDUP_RAD = .05                  # solutions closer than this (max joint difference) are the same configuration
OMEGA_RAD_S = 1.5                # peak joint speed of the reconfiguration (smoothstep: peak = 1.5 x mean)
N_TRACK = 60                     # knots of the reconfiguration
TRACK_STEP_RAD = .12             # largest joint step between knots
MAX_RECONFIG_S = 1.5
ASCENT_STEPS, ASCENT_STEP_RAD = 400, .01   # margin ascent: steps and step length (rad, joint space)


def _limits(m, qslice, margin):
    lo, hi = np.full(qslice.stop - qslice.start, np.nan), np.full(qslice.stop - qslice.start, np.nan)
    for j in range(m.njnt):
        adr = int(m.jnt_qposadr[j])
        if qslice.start <= adr < qslice.stop and m.jnt_limited[j]:
            lo[adr - qslice.start], hi[adr - qslice.start] = m.jnt_range[j]
    if not (np.all(np.isfinite(lo)) and np.all(np.isfinite(hi))):
        raise ValueError('joints %s need finite limits' % qslice)
    return lo + margin, hi - margin


def margins(m, q, waist=True):
    """Per-joint limit margin (rad) of the arm (7) and, with waist, the waist (3) at posture q."""
    lo, hi = _limits(m, ARM_Q, 0.)
    out = np.minimum(q[ARM_Q] - lo, hi - q[ARM_Q])
    if waist:
        lo, hi = _limits(m, WAIST_Q, 0.)
        out = np.r_[out, np.minimum(q[WAIST_Q] - lo, hi - q[WAIST_Q])]
    return out


def _rvec(R):
    return Rotation.from_matrix(R).as_rotvec()


def solve_pose(planner, q_seed, p, R, margin=0., waist=False, iters=200):
    """Damped least squares to the world wrist pose (p, R) over the arm (and with waist, the waist) joints, every
    joint clamped to its model limits shrunk by margin. Returns the posture, or raises Unreachable."""
    m, d, hand = planner.m, planner.arm.d, planner.arm.hand
    lo_a, hi_a = _limits(m, ARM_Q, margin)
    lo_w, hi_w = _limits(m, WAIST_Q, margin)
    d.qpos[:] = q_seed
    d.qpos[ARM_Q] = np.clip(d.qpos[ARM_Q], lo_a, hi_a)
    if waist:
        d.qpos[WAIST_Q] = np.clip(d.qpos[WAIST_Q], lo_w, hi_w)
    J = np.empty((6, m.nv))
    cols = list(range(ARM_V.start, ARM_V.stop)) + (list(range(WAIST_V.start, WAIST_V.stop)) if waist else [])
    qs = list(range(ARM_Q.start, ARM_Q.stop)) + (list(range(WAIST_Q.start, WAIST_Q.stop)) if waist else [])
    lo = np.r_[lo_a, lo_w] if waist else lo_a
    hi = np.r_[hi_a, hi_w] if waist else hi_a
    for _ in range(iters):
        mj.mj_kinematics(m, d)
        mj.mj_comPos(m, d)
        err = p - d.xpos[hand]
        om = _rvec(R @ d.xmat[hand].reshape(3, 3).T)
        if np.linalg.norm(err) < POS_TOL_M and np.linalg.norm(om) < ROT_TOL_RAD:
            return d.qpos.copy()
        mj.mj_jacBody(m, d, J[:3], J[3:], hand)
        A = J[:, cols].copy()
        A[3:] *= .14
        e = np.r_[err, .14 * om]
        q = d.qpos[qs]
        for _ in range(len(cols)):
            dq = A.T @ np.linalg.solve(A @ A.T + 1.8e-4 * np.eye(6), e)
            stuck = ((q <= lo + 1e-9) & (dq < 0)) | ((q >= hi - 1e-9) & (dq > 0))
            if not np.any(stuck & np.any(A != 0, axis=0)):
                break
            A[:, stuck] = 0
        if np.linalg.norm(dq) < 1e-7:
            break
        d.qpos[qs] = np.clip(q + dq * (.18 / max(.18, np.max(np.abs(dq)))), lo, hi)
    raise Unreachable('pose not reached within the margin')


def hold_pose(planner, q):
    """World wrist pose (p, R) at posture q."""
    return planner._fk(np.asarray(q, float))


def _offset_pose(p, R, dp, drot_deg):
    """Wrist pose shifted by dp (pelvis-independent world offset, m) and rotated by the rotvec drot_deg (world, deg)."""
    return np.asarray(p, float) + np.asarray(dp, float), Rotation.from_rotvec(np.radians(drot_deg)).as_matrix() @ R


def margin_configs(planner, q_hold, margin=MARGIN_RAD, waist=False, offsets=((0., 0., 0., 0., 0., 0.),),
                   n_seeds=N_SEEDS, seed=SEED):
    """Configurations with the wrist at the hold pose (plus each offset (dx, dy, dz m, rx, ry, rz deg), world frame of the
    frame) and every searched joint at least margin inside its limits. Fixed-seed random starts over the joint
    box; solutions are deduplicated. Each entry: q (50-vector, hold base and fingers kept), offset, min margin (rad),
    per-joint margins, distance from the hold (max joint difference). Sorted by min margin, largest first."""
    q_hold = np.asarray(q_hold, float)
    p0, R0 = hold_pose(planner, q_hold)
    rng = np.random.default_rng(seed)
    lo_a, hi_a = _limits(planner.m, ARM_Q, margin)
    lo_w, hi_w = _limits(planner.m, WAIST_Q, margin)
    U = rng.uniform(0., 1., size=(n_seeds, 10))
    found = []
    for off in offsets:
        p, R = _offset_pose(p0, R0, off[:3], off[3:])
        for k in range(n_seeds + 1):
            s = q_hold.copy()
            if k:
                s[ARM_Q] = lo_a + (hi_a - lo_a) * U[k - 1, :7]
                if waist:
                    s[WAIST_Q] = lo_w + (hi_w - lo_w) * U[k - 1, 7:]
            try:
                q = solve_pose(planner, s, p, R, margin=margin, waist=waist)
            except Unreachable:
                continue
            idx = np.r_[np.arange(36, 43), np.arange(19, 22)]
            mg = margins(planner.m, q, waist=True)
            entry = dict(q=q, offset=tuple(float(v) for v in off),
                         min_margin_rad=float(mg.min() if waist else mg[:7].min()),   # over the searched joints
                         margins_rad=np.round(mg, 4).tolist(),
                         dist_from_hold_rad=float(np.max(np.abs(q[idx] - q_hold[idx]))))
            dup = [i for i, f in enumerate(found)
                   if f['offset'] == entry['offset'] and np.max(np.abs(q[idx] - f['q'][idx])) < DEDUP_RAD]
            if dup:
                if entry['min_margin_rad'] > found[dup[0]]['min_margin_rad']:
                    found[dup[0]] = entry          # keep the better of two near-identical solutions
                continue
            found.append(entry)
    found.sort(key=lambda f: (-f['min_margin_rad'], f['dist_from_hold_rad']))
    return found


def _soft_min_grad(x, lo, hi, temp=.05):
    """Gradient (per joint) of a soft minimum of the limit margins: pushes the joints nearest a limit inward."""
    mg = np.minimum(x - lo, hi - x)
    w = np.exp(-(mg - mg.min()) / temp)
    return np.where(x - lo < hi - x, 1., -1.) * w


def ascend_margin(planner, q_hold, waist=True, max_pos_m=0., max_rot_deg=0., steps=ASCENT_STEPS, h=ASCENT_STEP_RAD,
                  stop_at=None):
    """Local, connected search from the hold: small joint steps up the soft-min limit-margin gradient, projected so
    the wrist stays at the hold pose (null space of the wrist Jacobian), or, with max_pos_m / max_rot_deg, within that
    offset of it (world frame). Deterministic. The visited postures form a continuous path from the hold.
    The pose is held in world with the free base unchanged, i.e. relative to the pelvis. min_margin_rad covers arm and waist.
    Returns dict(q, path, min_margin_rad, margins_rad, dist_from_hold_rad, hand_offset_mm, hand_offset_deg, step)."""
    m, d = planner.m, planner.arm.d
    q0 = np.asarray(q_hold, float).copy()
    p0, R0 = hold_pose(planner, q0)
    lo_a, hi_a = _limits(m, ARM_Q, 0.)
    lo_w, hi_w = _limits(m, WAIST_Q, 0.)
    cols = list(range(ARM_V.start, ARM_V.stop)) + (list(range(WAIST_V.start, WAIST_V.stop)) if waist else [])
    qi = list(range(ARM_Q.start, ARM_Q.stop)) + (list(range(WAIST_Q.start, WAIST_Q.stop)) if waist else [])
    lo = np.r_[lo_a, lo_w] if waist else lo_a
    hi = np.r_[hi_a, hi_w] if waist else hi_a
    J = np.empty((6, m.nv))
    q, path = q0.copy(), [q0.copy()]
    best = (float(margins(m, q0).min()), 0, q0.copy())
    for k in range(1, steps + 1):
        d.qpos[:] = q
        mj.mj_kinematics(m, d)
        mj.mj_comPos(m, d)
        mj.mj_jacBody(m, d, J[:3], J[3:], planner.arm.hand)
        A = J[:, cols]
        g = _soft_min_grad(q[qi], lo, hi)
        if max_pos_m <= 0 and max_rot_deg <= 0:
            g = g - np.linalg.pinv(A) @ (A @ g)          # null-space projection
        n = np.linalg.norm(g)
        if n < 1e-9:
            break
        q2 = q.copy()
        q2[qi] = np.clip(q[qi] + h * g / n, lo + .012, hi - .012)
        p, R = hold_pose(planner, q2)
        dp = p - p0
        dr = _rvec(R @ R0.T)
        # project back into the allowed pose box (exact pose when both bounds are zero)
        dp = dp * min(1., max_pos_m / max(np.linalg.norm(dp), 1e-12)) if max_pos_m > 0 else np.zeros(3)
        dr = dr * min(1., np.radians(max_rot_deg) / max(np.linalg.norm(dr), 1e-12)) if max_rot_deg > 0 else np.zeros(3)
        try:
            q2 = solve_pose(planner, q2, p0 + dp, Rotation.from_rotvec(dr).as_matrix() @ R0, margin=.012, waist=waist)
        except Unreachable:
            break
        if np.max(np.abs(q2[qi] - q[qi])) > TRACK_STEP_RAD:
            break                                          # left the connected set
        q = q2
        path.append(q.copy())
        mg = float(margins(m, q).min())
        if mg > best[0] + 1e-6:
            best = (mg, k, q.copy())
        if stop_at is not None and mg >= stop_at:
            break
    mg, k, qb = best
    pb, Rb = hold_pose(planner, qb)
    idx = np.r_[np.arange(36, 43), np.arange(19, 22)]
    return dict(q=qb, path=np.asarray(path[:k + 1]), min_margin_rad=round(mg, 4),
                margins_rad=np.round(margins(m, qb), 4).tolist(), step=k,
                dist_from_hold_rad=round(float(np.max(np.abs(qb[idx] - q0[idx]))), 4),
                hand_offset_mm=round(1e3 * float(np.linalg.norm(pb - p0)), 2),
                hand_offset_deg=round(float(np.degrees(np.linalg.norm(_rvec(Rb @ R0.T)))), 2))


def reconfig_track(planner, q_from, q_to, part_mass=None, n=N_TRACK, omega=OMEGA_RAD_S, check_clearance=True):
    """In-air move from q_from to q_to. Every knot is re-solved to the wrist pose interpolated between the two end poses
    (the same pose when they agree, i.e. a pure null-space move), seeded by the joint-space blend, with the waist on the
    blend; the arm therefore follows the self-motion set. Returns dict(qs, seconds, travel_rad, max_step_rad, pose errors,
    clearances, torque ratio, ok, failure). Raises nothing for a failed check: ok is False with the reason."""
    q_from, q_to = np.asarray(q_from, float), np.asarray(q_to, float)
    p_a, R_a = hold_pose(planner, q_from)
    p_b, R_b = hold_pose(planner, q_to)
    rots = Rotation.from_matrix([R_a, R_b])
    from scipy.spatial.transform import Slerp
    sl = Slerp([0., 1.], rots)
    qs, q = [q_from.copy()], q_from.copy()
    waist = not np.allclose(q_from[WAIST_Q], q_to[WAIST_Q])
    out = dict(ok=False, failure=None)
    for u in np.linspace(0., 1., n)[1:]:
        seed = q.copy()
        seed[ARM_Q] = (1 - u) * q_from[ARM_Q] + u * q_to[ARM_Q]
        seed[WAIST_Q] = (1 - u) * q_from[WAIST_Q] + u * q_to[WAIST_Q]
        p, R = (1 - u) * p_a + u * p_b, sl(u).as_matrix()
        try:
            q_new = solve_pose(planner, seed, p, R, margin=.012, waist=waist)
        except Unreachable:
            if not waist:
                out['failure'] = 'pose lost at u=%.3f' % u
                return out
            q_new = seed.copy()           # arm-only solve below, seeded from the blend
        if waist:
            # the waist follows the blend exactly; re-solve the arm alone with the waist fixed there
            seed2 = q_new.copy()
            seed2[WAIST_Q] = seed[WAIST_Q]
            try:
                q_new = solve_pose(planner, seed2, p, R, margin=.012, waist=False)
            except Unreachable:
                out['failure'] = 'pose lost at u=%.3f (waist fixed)' % u
                return out
        qs.append(q_new)
        q = q_new
    Q = np.asarray(qs)
    idx = np.r_[np.arange(36, 43), np.arange(19, 22)]
    steps = np.abs(np.diff(Q[:, idx], axis=0))
    out['max_step_rad'] = round(float(steps.max()), 4)
    out['end_error_rad'] = round(float(np.max(np.abs(Q[-1, idx] - q_to[idx]))), 4)
    travel = steps.sum(axis=0)
    out['travel_rad'] = np.round(travel, 3).tolist()
    # smoothstep timing over the knots: the speed on interval k is |dq_k| (n-1) 6 u_k (1 - u_k) / T; T is set so the
    # largest joint speed over all intervals is omega
    um = (np.arange(n - 1) + .5) / (n - 1)
    out['seconds'] = round(max(.5, float(np.max(steps.max(axis=1) * (n - 1) * 6 * um * (1 - um))) / float(omega)), 3)
    pe = [np.linalg.norm(hold_pose(planner, qq)[0] - ((1 - u) * p_a + u * p_b)) for qq, u in zip(Q, np.linspace(0., 1., n))]
    out['pose_err_max_mm'] = round(1e3 * float(max(pe)), 3)      # position only; rotation is held to ROT_TOL_RAD by solve_pose
    out['min_margin_rad'] = round(float(min(margins(planner.m, qq).min() for qq in Q)), 4)
    out['qs'] = Q
    if out['max_step_rad'] > TRACK_STEP_RAD:
        out['failure'] = 'discontinuous reconfiguration (step %.3f rad)' % out['max_step_rad']
        return out
    if out['end_error_rad'] > DEDUP_RAD:
        out['failure'] = 'reconfiguration ends %.3f rad from the target' % out['end_error_rad']
        return out
    if check_clearance:
        rows = []
        for qq in Q:
            dr, dl = planner._clearance(qq)
            rows.append((dr, dl, planner._hand_rack(qq)))
        R_ = np.asarray(rows)
        out['clear_rack_min_mm'] = round(1e3 * float(R_[:, 0].min()), 2)
        out['clear_robot_min_mm'] = round(1e3 * float(R_[:, 1].min()), 2)
        out['hand_rack_min_mm'] = round(1e3 * float(R_[:, 2].min()), 2)
        if min(out['clear_rack_min_mm'], out['clear_robot_min_mm'], out['hand_rack_min_mm']) < 0:
            out['failure'] = 'penetration along the reconfiguration'
            return out
    mass = planner.mass if part_mass is None else float(part_mass)
    try:
        points = [planner._part_pose(qq)[:3, 3] + planner._part_pose(qq)[:3, :3] @ planner.com for qq in Q]
        _, ff = planner.arm.bank(Q, [mass] * len(Q), points)     # raises on rack or self collision (left arm included)
    except Unreachable as exc:
        out['failure'] = str(exc)
        return out
    out['torque_ratio_max'] = round(float(np.max(np.abs(ff) / planner.arm.limit)), 3)
    if out['seconds'] > MAX_RECONFIG_S:
        out['failure'] = 'reconfiguration takes %.2f s (> %.1f s)' % (out['seconds'], MAX_RECONFIG_S)
        return out
    out['ok'] = True
    return out
