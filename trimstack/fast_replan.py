"""Fixed-path insertion replan (validation/insert_tail_study/FASTPLAN_NOTES.md, addenda 1 to 3).

The rack does not move, so the planned part path is fixed in the rack frame. A full planner call is made once, before the
raise, and Capture records its final stage rows (qpos, profile, released poses, feed-forward). At settle, replan() re-solves
the right arm along that path for the measured base and in-hand pose, using the planner's own IK (arm.solve, warm-started),
runs a bridge from the held posture (smoothstep, duration from the waist speed limit 0.10 rad/s and the bench arm rate
0.5 rad/s), then the planner's own stage rows and gates, the reversed-retract end checks, and bank_stages.

Labels: this module makes no claim by itself. Callers must keep the study label on every number. Nothing here changes the
default planner path: Capture wraps one planner method only while it is active, and replan restores all planner state.
"""
import os
import time
import numpy as np
import mujoco as mj

from trimstack import insert_plan as IP
from trimstack.motion import Unreachable

ARMW = np.r_[36:43, 19:22]  # arm and waist qpos (stage-boundary step check)
WAIST_MARGIN_RAD = IP.WAIST_MARGIN_RAD   # planner candidates stay this far inside the waist joint limits
TRACK_STEP_MAX = .28       # planner _ik_track: consecutive samples within a track (max joint step, rad)
BRANCH_STEP_MAX = .12      # planner _solve_near trigger for its seed search (counted, not refused; FASTPLAN addendum 2)
ARM = slice(36, 43)        # right arm, solved by IK (qpos)
WAIST = slice(19, 22)      # waist: the stored (planner) torso schedule plus the rescue offset
FINGERS = slice(43, 50)
BASE = slice(0, 7)
WAIST_SPEED_RAD_S = .10    # waist speed limit for the bridge (addendum 3; the bench's bridge waist speed)
ARM_SPEED_RAD_S = .5       # bench BRIDGE_RATE_RAD_S: rad/s per motor joint, declared (not measured)
SMOOTH_PEAK = 1.5          # smoothstep peak factor on the mean speed (bench bridge law)
WAIST_BRIDGE_REFUSE = .35  # refuse only above this held-to-start waist change (addendum 3)
BRIDGE_DT_S = .02
RETRY_OFFSETS = ((.05, 0., 0.), (-.05, 0., 0.), (0., .05, 0.), (0., 0., .05))   # fixed rescue grid, fixed count
TIME_BUDGET_S = 3.0        # total budget per replan call (rescue retries stop when exceeded)
REFUSED_STAGES = ('lower', 'limp', 'hold', 'nudge', 'push', 'push posture', 'retract after push', 'clear rack', 'open out')
RETRACT_STAGES = ('retract',)
RETRACT_HANDPART_TOL_MM = .5   # fast-path guard (labelled, not a planner rule): retract hand-part not worse than the plan by more


class FastReject(Exception):
    """A fixed-path refusal: reason names the gate, stage names the stage where it applied (or None)."""

    def __init__(self, reason, stage=None):
        super().__init__('%s%s' % (reason, '' if stage is None else ' [%s]' % stage))
        self.reason = reason
        self.stage = stage


class Capture:
    """Context manager: records every planner _stage_row call (class level) while active. The planner's final tail rows
    are the last calls for that planner instance; prepare() checks them against the output by name and feed-forward."""

    def __init__(self):
        self.rows = []     # (planner, name, qs (copy), profile, released, ff (copy))

    def __enter__(self):
        cls = IP.InsertPlanner
        self._orig_row = cls._stage_row
        cap, orig_row = self, self._orig_row

        def stage_row(planner, name, qs, ff, profile, released=None):
            row = orig_row(planner, name, qs, ff, profile, released=released)
            cap.rows.append((planner, name, np.array(qs, float), profile, released, np.array(ff, float)))
            return row

        cls._stage_row = stage_row
        return self

    def __exit__(self, *exc):
        IP.InsertPlanner._stage_row = self._orig_row
        return False


def prepare(planner, segs, cap):
    """Prepared plan from one full planner call. segs: its output (name, seconds, angles, ff). The identity of the captured
    rows is checked by stage name and feed-forward against segs. Raises ValueError on mismatch or a refused stage."""
    names = [s[0] for s in segs]
    if any(n in REFUSED_STAGES for n in names):
        raise ValueError('plan uses a stage the fixed path does not replay: %s' % names)
    mine = [r for r in cap.rows if r[0] is planner]
    cand = mine[-len(names):] if len(mine) >= len(names) else []
    if [r[1] for r in cand] != names or not all(np.allclose(r[5], s[3], atol=1e-9) for r, s in zip(cand, segs)):
        raise ValueError('captured stage rows do not match this plan (names or feed-forward)')
    stages = [(s[0], float(s[1]), r[2], r[3]) for r, s in zip(cand, segs)]
    released = [r[4] for r in cand]
    base_plan = np.array(planner.base, float)
    inh_plan = np.array(planner.T_wp, float)
    part_plan, hand_plan, in_hand = [], [], []
    after = False                             # True once an earlier stage has released the part
    for (name, sec, qs, prof), rel in zip(stages, released):
        after_prior = after
        if rel is not None and any(x is not None for x in rel):
            after = True                      # released poses start in this stage (per sample below)
        P, H, F = [], [], []
        for k, q in enumerate(qs):
            q = np.array(q, float)
            q[BASE] = base_plan
            hp, hR = planner._fk(q)
            Hm = np.eye(4); Hm[:3, :3], Hm[:3, 3] = hR, hp
            H.append(Hm); P.append(Hm @ inh_plan)
            F.append((not after_prior) and (rel is None or rel[k] is None))
        part_plan.append(P); hand_plan.append(H); in_hand.append(F)
    return dict(names=names, stages=stages, released=released, in_hand=in_hand, part_plan=part_plan,
                hand_plan=hand_plan, base_plan=base_plan, inh_plan=inh_plan)


def _hand_rack_pruned(planner, q):
    """planner._hand_rack with the bounding-box prune (boxes enclose the geoms; no pair within the cap is skipped)."""
    d, m = planner.arm.d, planner.m
    d.qpos[:] = q
    mj.mj_kinematics(m, d)
    cap = IP.PART_QUERY_M
    hg, rg = np.asarray(planner.hand_geoms, int), np.asarray(planner.rack_geoms, int)
    ch, hh = planner._aabb(d, hg)
    cr, hr = planner._aabb(d, rg)
    gap = np.abs(ch[:, None, :] - cr[None, :, :]) - (hh[:, None, :] + hr[None, :, :])
    best = cap
    z = np.zeros(6)
    for i, j in np.argwhere(np.all(gap <= cap, axis=2)):
        best = min(best, mj.mj_geomDistance(m, d, int(hg[i]), int(rg[j]), cap, z))
    return float(best)


def gates(rows, names, *, retract_reversed, press_mm, hand_part_exempt=()):
    """The planner's final gates (insert_plan._plan_tail, L5 to L7) on stage rows, in order. Returns None or (reason, stage)."""
    press_on = bool(retract_reversed) and any(n == 'set-down' for n in names)
    for r in rows:
        name = r['stage']
        hp = r.get('hand_part_min_mm')
        if hp is not None and hp < 0 and name not in hand_part_exempt and not (retract_reversed and name == 'retract'):
            return ('hand-part penetration %.2f mm' % hp, name)
        lim = -press_mm if (press_on and name in ('set-down', 'release')) else 0.
        if r['clear_rack_min_mm'] < lim:
            return ('part-rack penetration %.2f mm' % r['clear_rack_min_mm'], name)
    for r in rows:
        if r['hand_rack_min_mm'] < 0:
            return ('hand-rack penetration %.2f mm' % r['hand_rack_min_mm'], r['stage'])
    return None


def track_check(qs, name):
    """Planner _ik_track discontinuity rule (L3) on one track: max joint step between consecutive samples."""
    if len(qs) > 1:
        step = float(np.max(np.abs(np.diff(np.asarray(qs), axis=0))))
        if step > TRACK_STEP_MAX:
            raise FastReject('discontinuous track (%.3f rad)' % step, name)


def _waist_limits(planner):
    m = planner.m
    ids = [j for j in range(m.njnt) if 19 <= int(m.jnt_qposadr[j]) <= 21]
    return np.array([m.jnt_range[j] for j in ids]).T     # rows: lo, hi (waist order by qpos index)


def _replan_once(prep, planner, base_m, inh_m, q_now, waist_off=(0., 0., 0.), budget_t0=None):
    t_wall, t_cpu = time.time(), time.process_time()
    inh_m = np.asarray(inh_m, float)
    if inh_m.shape != (4, 4) or not np.isfinite(inh_m).all() or abs(np.linalg.det(inh_m[:3, :3]) - 1) > 1e-3:
        raise FastReject('invalid in-hand transform')
    base_m = np.asarray(base_m, float)
    q_now = np.asarray(q_now, float)
    m, pb = planner.m, planner.part_body
    saved = dict(T_wp=np.array(planner.T_wp, float), pos=m.body_pos[pb].copy(), quat=m.body_quat[pb].copy(),
                 report=planner.report, hand_rack=planner.__dict__.get('_hand_rack'),
                 lever=planner.__dict__.get('_lever_part'))
    try:
        planner.report = {}
        planner._hand_rack = lambda q: _hand_rack_pruned(planner, q)
        planner.set_in_hand(inh_m)
        keep = np.ones(50, bool)
        keep[BASE] = False; keep[WAIST] = False; keep[ARM] = False; keep[FINGERS] = False
        held = q_now.copy(); held[BASE] = base_m
        planner._lever_part = float(planner._part_lever(held))
        p_held, _ = planner._fk(held)
        dp0 = np.asarray(p_held, float) - prep['hand_plan'][0][0][:3, 3]     # start offset (translation), ramped
        # release hold: the hand keeps the set-down end pose it had at the last in-hand sample; after release the planned
        # hand path follows relative to that pose (no jump for any in-hand error)
        last = [(si, k) for si, F in enumerate(prep['in_hand']) for k, f in enumerate(F) if f][-1]
        si_l, k_l = last
        T_end_meas = prep['part_plan'][si_l][k_l] @ np.linalg.inv(inh_m)
        Delta = np.linalg.inv(prep['hand_plan'][si_l][k_l]) @ T_end_meas     # hand-frame offset: rotation about the hand
        wl = _waist_limits(planner)
        qs_new, n_solve, max_step = [], 0, 0.
        n_over_012, max_over_012 = 0, 0.
        first_sol, held_waist_delta = None, None
        ramp_n = sum(len(prep['stages'][i][2]) for i in range(min(2, len(prep['stages']))))
        ramp_i = 0
        last_sol, boundary = None, []
        for si, (name, sec, qs, prof) in enumerate(prep['stages']):
            track = []
            for k, q0 in enumerate(qs):
                q = np.array(q0, float)
                q[BASE] = base_m
                q[keep] = q_now[keep]
                q[WAIST] = q[WAIST] + np.asarray(waist_off, float)
                if np.any(q[WAIST] < wl[0] + WAIST_MARGIN_RAD - 1e-9) or np.any(q[WAIST] > wl[1] - WAIST_MARGIN_RAD + 1e-9):
                    raise FastReject('waist joint limit', name)
                lam = 0.
                if si < 2:
                    lam = 1. - ramp_i / max(ramp_n - 1, 1)
                    ramp_i += 1
                if prep['in_hand'][si][k]:
                    Tp = np.array(prep['part_plan'][si][k], float)
                    Tp[:3, 3] += lam * dp0
                    T_hand = Tp @ np.linalg.inv(inh_m)
                else:
                    T_hand = np.array(prep['hand_plan'][si][k], float) @ Delta
                    T_hand[:3, 3] += lam * dp0
                if track:
                    cands = [(track[-1], track[-1], None)]
                elif first_sol is None:
                    cands = [(held, held, None)]
                else:
                    # stage boundary: continue from the previous stage's last solution (the planner's continuity); the
                    # stored posture of this sample is the second attempt
                    cands = [(last_sol, last_sol, 'previous'), (q, last_sol, 'stored')]   # the boundary step is always against last_sol
                sol, exc_last = None, None
                for seed_src, ref_, tag in cands:
                    seed = np.array(seed_src, float).copy()
                    seed[WAIST] = q[WAIST]
                    try:
                        cand = np.array(planner.arm.solve(seed, T_hand[:3, 3], T_hand[:3, :3]), float)
                    except Unreachable as exc:
                        exc_last = exc
                        continue
                    cand[FINGERS] = q[FINGERS]         # the stored commanded finger posture (the solve does not move fingers)
                    cand[WAIST] = q[WAIST]             # the stored torso value for this sample (the solve does not move the waist)
                    cand[BASE] = base_m
                    if tag is not None:
                        bstep = float(np.max(np.abs(cand[ARMW] - ref_[ARMW])))
                        if bstep > TRACK_STEP_MAX:
                            exc_last = 'boundary step %.3f rad (%s seed)' % (bstep, tag)
                            continue
                        boundary.append(dict(stage=name, seed=tag, arm_waist_step_rad=round(bstep, 4)))
                    sol, ref = cand, ref_
                    break
                if sol is None:
                    raise FastReject('IK: %s' % exc_last, name)
                n_solve += 1
                sol[FINGERS] = q[FINGERS]
                sol[WAIST] = q[WAIST]
                sol[BASE] = base_m
                step = float(np.max(np.abs(sol[ARM] - ref[ARM])))
                if step > BRANCH_STEP_MAX:
                    n_over_012 += 1
                    max_over_012 = max(max_over_012, step)
                if first_sol is None:
                    first_sol = sol
                    held_waist_delta = float(np.max(np.abs(sol[WAIST] - held[WAIST])))
                    if held_waist_delta > WAIST_BRIDGE_REFUSE:
                        raise FastReject('held waist change %.3f rad above the bridge limit' % held_waist_delta, 'bridge')
                track.append(sol)
            if len(track) > 1:
                track_check(track, name)
                max_step = max(max_step, float(np.max(np.abs(np.diff(np.asarray(track), axis=0)))))
            qs_new.append(np.asarray(track))
            last_sol = track[-1]
        # bridge (addendum 3, as amended by the coordinator): smoothstep from the held posture to the path start; duration
        # from the per-joint speed limits (waist 0.10 rad/s, other joints the bench rate 0.5 rad/s), peak factor 1.5
        dq = qs_new[0][0] - held
        speed = np.full(50, ARM_SPEED_RAD_S); speed[WAIST] = WAIST_SPEED_RAD_S
        speed[BASE] = np.inf
        D = SMOOTH_PEAK * float(np.max(np.abs(dq) / speed))
        D = max(D, BRIDGE_DT_S)
        n_b = max(2, int(round(D / BRIDGE_DT_S)) + 1)
        tau = np.linspace(0., 1., n_b)[:, None]
        s_ = 3 * tau ** 2 - 2 * tau ** 3
        bridge_qs = held[None, :] + s_ * dq[None, :]
        bridge_qs[:, BASE] = base_m
        track_check(bridge_qs, 'bridge')
        bridge_step = float(np.max(np.abs(np.diff(bridge_qs, axis=0))))
        stages_in = [('bridge', D, bridge_qs, 'full')] + [(n, s, qn, p) for (n, s, _q, p), qn in zip(prep['stages'], qs_new)]
        try:
            segs = planner.bank_stages(stages_in)
        except Unreachable as exc:
            raise FastReject('banking: %s' % exc)
        rels = [None] + list(prep['released'])
        rows = []
        for (name, sec, qn, prof), (_n, _s, ang, ff), rel in zip(stages_in, segs, rels):
            rows.append(planner._stage_row(name, qn, ff, prof, released=rel))
        # retract: the planner's reversed-retract checks (end margins per body, self-collision), and a guard on hand-part
        if IP.RETRACT_REVERSED:
            # the planner's reversed-retract checks on the replayed retract rows: per-sample start depth per body, rack,
            # self-collision (InsertPlanner.reversed_path_worst, the same function _reversed_retract calls), and the end
            # margins of _reversed_retract (end_slack)
            thr = getattr(planner, '_release_thr', None)
            for (name, sec, qn, prof), rel in zip(stages_in, rels):
                if name not in RETRACT_STAGES or rel is None:
                    continue
                poses = [r for r in rel if r is not None]
                if not poses:
                    continue
                p0 = poses[0]
                if any(not (np.allclose(r[0], p0[0]) and np.allclose(r[1], p0[1])) for r in poses):
                    raise FastReject('retract part pose is not constant', name)
                if thr is None:
                    raise FastReject('reversed retract: no start depths (release not planned)', name)
                w = planner.reversed_path_worst(list(qn), p0, thr)
                if w is not None and w[0] < 0.:
                    raise FastReject('reversed retract: %s at %s, distance %s mm against %s mm (path fraction %.2f)'
                                     % (w[1], w[2], None if w[4] is None else round(w[4], 2),
                                        None if w[5] is None else round(w[5], 2), w[3]), name)
                pd = planner._body_dists(qn[-1], 'part', pose=p0)
                rd = planner._body_dists(qn[-1], 'rack')
                end_slack = min(min(1e3 * pd[b] - planner._mg(b, 'part'), 1e3 * rd[b] - planner._mg(b, 'rack')) for b in pd)
                if end_slack < 0.:
                    raise FastReject('retract end margin slack %.2f mm' % end_slack, name)
        press_mm = 1e3 * (IP.SETDOWN_PRELOAD_M if IP.SETDOWN_PRELOAD_ON else IP.SETDOWN_OVER_M) + .1
        bad = gates(rows, [r['stage'] for r in rows], retract_reversed=IP.RETRACT_REVERSED, press_mm=press_mm,
                    hand_part_exempt=('push',))
        if bad is not None:
            raise FastReject(bad[0], bad[1])
        waist, stage_rec = [], []
        for (name, sec, qn, prof), r in zip(stages_in, rows):
            w = qn[:, WAIST]
            dt = sec / max(len(qn) - 1, 1)
            spd = float(np.max(np.abs(np.diff(w, axis=0)))) / dt if len(w) > 1 else 0.
            stage_rec.append(dict({k: r[k] for k in ('stage', 'clear_rack_min_mm', 'hand_rack_min_mm', 'hand_part_min_mm',
                                                     'margin_min_rad')},
                                  waist_excursion_rad=round(float(np.ptp(w, axis=0).max()), 4),
                                  waist_peak_speed_rad_s=round(spd, 4)))
        rec = dict(ok=True, n_solve=n_solve, max_track_step=round(max_step, 4), bridge_s=round(D, 3),
                   bridge_max_step_rad=round(bridge_step, 4), held_waist_delta_rad=round(held_waist_delta, 4),
                   start_offset_mm=round(1e3 * float(np.linalg.norm(dp0)), 2), n_branch_over_012=n_over_012,
                   max_branch_step_rad=round(max_over_012, 4), waist_offset_rad=[float(x) for x in waist_off],
                   boundary_steps=boundary, stages=stage_rec, wall_s=round(time.time() - t_wall, 3), cpu_s=round(time.process_time() - t_cpu, 3),
                   qpos=[(n, s, qn) for n, s, qn, _p in stages_in])
        out = [(n, s, ang, ff) for (n, s, _q, _p), (_n, _s, ang, ff) in zip(stages_in, segs)]
        return out, rec
    finally:
        planner.report = saved['report']
        if saved['hand_rack'] is None:
            planner.__dict__.pop('_hand_rack', None)
        else:
            planner._hand_rack = saved['hand_rack']
        if saved['lever'] is None:
            planner.__dict__.pop('_lever_part', None)
        else:
            planner._lever_part = saved['lever']
        planner.T_wp = saved['T_wp']
        m.body_pos[pb] = saved['pos']
        m.body_quat[pb] = saved['quat']


def replan(prep, planner, base_m, inh_m, q_now):
    """Fixed-path replan. The first attempt uses the stored waist. Only an IK or joint-limit refusal triggers the rescue grid
    (fixed, 4 offsets, in order), and only while the time budget (TIME_BUDGET_S) has not been spent. rec['rescued'] and
    rec['waist_offset_rad'] say what happened. Raises the first attempt's FastReject when nothing plans."""
    t0 = time.time()
    try:
        out, rec = _replan_once(prep, planner, base_m, inh_m, q_now)
        rec['rescued'] = False
        rec['attempts'] = 1
        return out, rec
    except FastReject as first:
        if not (first.reason.startswith('IK') or 'joint' in first.reason):
            raise
        attempts = 1
        for off in RETRY_OFFSETS:
            if time.time() - t0 > TIME_BUDGET_S:
                break
            attempts += 1
            try:
                out, rec = _replan_once(prep, planner, base_m, inh_m, q_now, waist_off=off)
                rec['rescued'] = True
                rec['attempts'] = attempts
                return out, rec
            except FastReject:
                continue
        raise first
