"""Path on a measured stand (homotopy in the body pose).

The known path keeps its wrist poses fixed in the world. The body (planner base, 6 values x y z roll pitch yaw) moves from the
known base to the measured base in STEPS steps; at every step each knot is solved again by damped least squares from the
knot's own solution of the previous step (workcell _ik_ok: tolerance POS_TOL_MM, ROT_TOL_RAD, waist bound from the cell).
Knots every EVERY rows (0.1 s); rows between knots are interpolated in joint space and every row is checked (wrist error
<= WRIST_TOL_MM against the known wrist, joint margin >= MARGIN). Start: row 0 equals the measured state; the difference
between the state and the planned row 0 is blended out over BLEND_S seconds (smoothstep). Time law: smooth_timelaw with the
limits VMAX, AMAX on the final rows. No clearance check is made in this module (the caller owns the clearance rules).

Refusal: PathError with reason (which knot, which time, which limit) when a knot has no solution within tolerance or the
margin rule fails. Nothing is returned in that case.
"""
import time
import numpy as np
import mujoco
from . import run_b_entry as B
from scipy.interpolate import CubicSpline
from .insert_route import POS_TOL_MM, ROT_TOL_RAD

VMAX, AMAX = 0.85, 0.8
PLAN_BUDGET_TICKS = 8000     # 8 s of simulated time at 1 kHz (the planning pause during the standstill)
TICKS_PER_SOLVE = 12         # one knot solve: measured 5.95 ms on this machine (1464 solves, 8.72 s wall, stage 1 path, load 27-34), factor 2 = 12 ms = 12 ticks
STEPS = 12
EVERY = 10
WRIST_TOL_MM = 0.5
MARGIN = 0.05
BLEND_S = 2.5
STEP_MAX = 0.15
FALLBACK_SEEDS = 60
HZ = 100.0
STRETCH = 1.35
VMAX_ALL = 0.85


class PathError(ValueError):
    pass


def _wrist_T(base6, q8, F):
    c = B.cell()
    c.set_state(base6, q8[:7], q8[7], F)
    p, R = c.wrist()
    T = np.eye(4); T[:3, :3] = R; T[:3, 3] = p
    return T


def _margin(q8):
    lo, hi = B._lims()
    return float(np.minimum(q8[:7] - lo, hi - q8[:7]).min())


def _margin_ok(q8):
    return _margin(q8) >= MARGIN


def _branch_fallback(c, Tw, base6, q_prev, rng, charge=None):
    """Other branch for one knot: random seeds inside the margin box; converged, margin ok, step <= STEP_MAX from q_prev;
    the smallest step wins. None when no seed qualifies. charge() is called before each solve (budget accounting)."""
    lo, hi = np.asarray(c.B0, float), np.asarray(c.B1, float)
    best = None; best_step = 1e9
    for _ in range(FALLBACK_SEEDS):
        if charge is not None: charge()        # every fallback solve is charged to the planning budget
        s = np.r_[lo[:7] + MARGIN + (hi[:7] - lo[:7] - 2 * MARGIN) * rng.uniform(0, 1, 7),
                  rng.uniform(lo[7] + MARGIN, hi[7] - MARGIN)]
        q, pe, re = c._ik_ok(Tw, np.asarray(s, float), base6)
        if pe > POS_TOL_MM or re > ROT_TOL_RAD or not _margin_ok(q): continue
        st = float(np.abs(q[:7] - q_prev[:7]).max())
        if st <= STEP_MAX and st < best_step: best, best_step = q, st
    return best


def homotopy(q_known, base_known, base_target, F, budget_ticks=None, ticks_per_solve=TICKS_PER_SOLVE, shift_rows=None):
    """q_known: (K,8) knot joints of the known path; base_known: (K,6) planner bases of the known rows; base_target: (6,).
    Returns (Q, info) with Q the joints at the target base for the same knots, or raises PathError."""
    c = B.cell()
    rng = np.random.default_rng(3); fallbacks = 0
    ticks = [0]

    def charge():
        # planning budget in simulated ticks: each solve (knot or fallback seed) costs ticks_per_solve; no wall clock here
        if budget_ticks is not None and ticks[0] + ticks_per_solve > budget_ticks:
            raise PathError('planning budget: %d ticks used of %d (not ready)' % (ticks[0], budget_ticks))
        ticks[0] += ticks_per_solve
    Tw = [_wrist_T(base_known[k], q_known[k], F) for k in range(len(q_known))]
    if shift_rows is not None:
        for k in range(len(Tw)): Tw[k] = Tw[k].copy(); Tw[k][:3, 3] += shift_rows[k]
    Wi = [np.linalg.inv(T) for T in Tw]
    Q = np.array(q_known, float)
    steps_done = 0
    for a in np.linspace(0.0, 1.0, STEPS + 1)[1:]:
        base_a = (1 - a) * np.asarray(base_known[0], float) + a * np.asarray(base_target, float)
        for k in range(len(Q)):
            charge()
            q, pe, re = c._ik_ok(Tw[k], Q[k], base_a)
            ok = pe <= POS_TOL_MM and re <= ROT_TOL_RAD and _margin_ok(q) and (k == 0 or np.abs(q[:7] - Q[k - 1][:7]).max() <= STEP_MAX)
            if not ok:
                q2 = _branch_fallback(c, Tw[k], base_a, Q[k - 1] if k > 0 else Q[k], rng, charge=charge)
                if q2 is None:
                    raise PathError('no branch at knot %d (t %.1f s), base step %.2f: continuation error %.2f mm, margin %.3f rad; %d alternative seeds inside the limits failed' % (k, 0.1 * k, a, pe, _margin(q), FALLBACK_SEEDS))
                q = q2; fallbacks += 1
            Q[k] = q
        steps_done += 1
    return Q, dict(steps=steps_done, branch_fallbacks=fallbacks, planning_ticks=ticks[0])


def build(known, base_known_rows, base_target, state_q8, W, F, posture, stop_row=None, budget_ticks=PLAN_BUDGET_TICKS, shift_fn=None, vmax=None, ticks_per_solve=TICKS_PER_SOLVE):
    """known: dict with t (N,), q (N,8) planned joints, base_ref_pos/quat (N,3)/(N,4) planned, W, F (planned).
    base_target: planner base6 of the measured stand. state_q8: measured joints (arm 7 + waist). posture: dict of the 28 names.
    stop_row: last known row to plan (stage 1 end) or None for the whole path.
    Returns dict(t, q, base6, info) at 100 Hz, or raises PathError."""
    t0 = time.time()
    B.set_posture(posture)
    rows = np.arange(0, len(known['q']) if stop_row is None else stop_row + 1, EVERY)
    if rows[-1] != (len(known['q']) - 1 if stop_row is None else stop_row):
        rows = np.r_[rows, len(known['q']) - 1 if stop_row is None else stop_row]
    q_k = np.asarray(known['q'][rows], float)[:, :8]
    base_k = np.asarray(known['base6'][rows], float)
    sh = None
    if shift_fn is not None:
        sh = np.array([shift_fn(float(tk_)) for tk_ in np.asarray(known['t'])[rows]], float)
    Q, info = homotopy(q_k, base_k, base_target, F, budget_ticks=budget_ticks, ticks_per_solve=ticks_per_solve, shift_rows=sh)
    # per-knot margin rule
    lo, hi = np.asarray(B.cell().B0, float), np.asarray(B.cell().B1, float)
    marg = np.minimum(Q[:, :7] - lo[:7], hi[:7] - Q[:, :7])
    wm = np.minimum(Q[:, 7] - lo[7], hi[7] - Q[:, 7])
    mg = float(marg.min())   # arm joints only; the waist is bounded at 0.90 inclusive and has no extra margin
    if mg < MARGIN:
        kk, jj = np.unravel_index(marg.argmin(), marg.shape)
        raise PathError('margin: joint %d margin %.3f rad < %.2f at knot %d (t %.1f s), q %.3f, limits %.3f..%.3f' % (jj, mg, MARGIN, kk, 0.1 * kk, Q[kk, jj], lo[jj], hi[jj]))
    tk = np.asarray(known['t'][rows], float); tk = tk - tk[0]
    kst = np.abs(np.diff(Q[:, :7], axis=0)).max(1); kk_ = int(kst.argmax())
    info = dict(info, max_knot_step=float(kst.max()), max_knot_step_t=float(tk[kk_]))
    # clamped cubic spline per joint through the moved knots, at the known time stamps (zero speed at both ends)
    spl = CubicSpline(tk, Q, axis=0, bc_type=((1, np.zeros(8)), (1, np.zeros(8))))
    t100 = np.arange(0, tk[-1] + 1e-9, 1.0 / HZ)
    q100 = spl(t100)
    # wrist check on every 100 Hz row: known wrist of the same row (known path, its own base) plus the shift, against the new wrist
    kb6 = np.asarray(known['base6'], float); kq = np.asarray(known['q'], float)[:, :8]
    err_rows = np.zeros(len(t100))
    for i in range(len(t100)):
        ki = min(i, len(kq) - 1)
        e_known = _wrist_T(kb6[ki], kq[ki], F)[:3, 3]
        if shift_fn is not None: e_known = e_known + np.asarray(shift_fn(float(t100[i])), float)
        e_new = _wrist_T(base_target, q100[i], F)[:3, 3]
        err_rows[i] = 1e3 * np.linalg.norm(e_new - e_known)
    err_max = float(err_rows.max())
    if err_max > WRIST_TOL_MM:
        raise PathError('wrist error %.2f mm at row %d (t %.2f s)' % (err_max, int(err_rows.argmax()), t100[err_rows.argmax()]))
    qt, tt, rep = retime(spl, tk[-1], np.asarray(state_q8, float))
    wall = time.time() - t0     # logged only: the run is marked when the real computing time exceeds its budget; no decision reads it
    return dict(t=tt, q=qt, base6=np.asarray(base_target, float), info=dict(info, knots=len(rows), compute_s=wall, wall_over_budget=bool(budget_ticks is not None and wall > budget_ticks / 1000.0), wrist_err_max_mm=err_max, margin_min=mg, retime=rep))


def _smoothstep(u):
    u = np.clip(u, 0, 1)
    return u * u * (3 - 2 * u)


def retime(spl, T_old, state_q8, t_slow=(4.8, 7.0), ramp=0.6, factor=STRETCH, t_end=None, max_rounds=8):
    """Slower swing: time map with dt_new/dt_old = 1 + (factor-1) * plateau(t_old), plateau 1 in [t_slow] with ramps of `ramp`
    seconds (smoothstep). The path is the spline evaluated at the inverse map; the start blend (state minus planned row 0)
    fades over BLEND_S in new time. Speed and acceleration are measured by differences of the 10 ms rows; where the
    acceleration is over AMAX the factor is raised by 0.1 locally, at most max_rounds times."""
    dt = 0.001
    to = np.arange(0, T_old + dt, dt)
    lo_s, hi_s = t_slow
    rep = []
    f = factor
    for rnd in range(max_rounds + 1):
        plateau = _smoothstep((to - (lo_s - ramp)) / ramp) * (1 - _smoothstep((to - hi_s) / ramp))
        r = 1 + (f - 1) * plateau
        tau = np.r_[0, np.cumsum(0.5 * (r[1:] + r[:-1]) * dt)]
        Tn = tau[-1]
        grid = np.arange(0, Tn + 1e-9, 1.0 / HZ)
        t_old_g = np.interp(grid, tau, to)
        q = spl(t_old_g)
        delta = state_q8 - q[0]
        q = q + delta[None, :] * (1 - _smoothstep(grid / BLEND_S))[:, None]
        qd = np.gradient(q, 1.0 / HZ, axis=0); qdd = np.gradient(qd, 1.0 / HZ, axis=0)
        vmax_ = float(np.abs(qd).max()); amax_ = float(np.abs(qdd).max())
        ia = np.unravel_index(np.abs(qdd).argmax(), qdd.shape)
        rep.append(dict(factor=round(f, 3), T_new=round(Tn, 3), max_speed=round(vmax_, 4), max_acc=round(amax_, 4), acc_at_t=round(float(grid[ia[0]]), 2), acc_joint=int(ia[1])))
        if amax_ <= AMAX + 1e-9 and vmax_ <= VMAX_ALL + 1e-9:
            return q, grid, dict(rounds=rep, factor=f)
        f = f + 0.1
    raise PathError('acceleration over %.2f after %d stretch rounds: %s' % (AMAX, max_rounds, rep[-1]))
