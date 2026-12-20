"""Off-support hold test for library end grasps (development; gate pending). Simulation only.

Floating-hand bench (trimstack.grasp_bench.Bench, imported unedited) with the released hand MJCF, the real part
collision meshes, mass and inertia, and the stick solver profile (impratio 50). Rack geoms other than the support
directly under the part have contacts disabled before the trial, so the part can be lifted clear of the support.
Nothing is welded, no friction is changed, the part follows no prescribed trajectory. Truth is used for scoring
and for the noisy observation stand-in only. Protocol: CANTILEVER_PRE_REGISTRATION.md.

Usage: python -B cantilever_bench.py LIBRARY_DIR OUT.jsonl [--smoke]
"""
import argparse
import json
import sys
import time
from pathlib import Path

import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation as Rot

sys.path.insert(0, str(Path(__file__).resolve().parents[3]))
from trimstack.grasp_bench import NAMES, Bench, Tq, pose  # noqa: E402
from trimstack.job import ROOT  # noqa: E402

IMPRATIO = 50.0
NOISE_MM, NOISE_DEG = 3.0, 1.0
LIFT = 0.100
STEPS = dict(approach=1150, close=520, squeeze=500, confirm=220, lift=2000, hold=7000)
SAMPLE = 5
LOST_MM, LOST_RAD = 20.0, 0.2
HOLD_MM, HOLD_DEG = 5.0, 3.0
LIFT_CLEAR_MM = 50.0
CASES = [('part1', 'S13', ('L',)), ('part2', 'S01', ('L', 'S')), ('part3', 'S25', ('L', 'S'))]
SEEDS = (403, 404)  # Amendment A2; run 1 used 401, 402 and is reported as invalid
WEIGHT_NZ = 0.7
KP_FINGER = 10.0  # Bench.step finger P gain


def part_vertices(b):
    q = b.d.qpos[-7:]
    return b.verts @ Tq(q)[:3, :3].T + q[:3]


def build(pid, slot):
    """Kept geoms = the rack geoms touching the part after Bench settles it on the full rack (A1); all other rack
    geoms lose their contacts and the part is settled again. A2: of the kept geoms, only weight-bearing ones
    (contact normal within ~45 deg of vertical) count as support for P3; side geoms (e.g. the divider a hung part
    leans on) stay active and their hold contact is reported separately."""
    b = Bench(ROOT, pid, spec={'source_slot': slot})
    m, d = b.m, b.d
    m.opt.impratio = IMPRATIO
    b.settle()
    kept, support = set(), set()
    for i in range(d.ncon):
        g1, g2 = int(d.contact.geom1[i]), int(d.contact.geom2[i])
        if {b.groups[g1], b.groups[g2]} == {0, 5}:
            g = g1 if b.groups[g1] == 0 else g2
            kept.add(g)
            if abs(d.contact.frame[i, 2]) > WEIGHT_NZ:
                support.add(g)
    if not support:
        raise RuntimeError('no weight-bearing rack geom under the part')
    for g in np.flatnonzero(b.groups == 0):
        if int(g) not in kept:
            m.geom_contype[g] = m.geom_conaffinity[g] = 0
    b.settle()
    touching = {int(g) for pair in d.contact.geom[:d.ncon] for g in pair if b.groups[g] == 0 and 5 in b.groups[pair]}
    if not touching & support:
        raise RuntimeError('part not supported after removing the other rack geoms')
    rest_low = float(part_vertices(b)[:, 2].min())
    return b, sorted(support), sorted(kept - support), rest_low


def observe(true_T, rng):
    est = true_T.copy()
    est[:3, 3] += rng.uniform(-NOISE_MM, NOISE_MM, 3) / 1000
    est[:3, :3] = Rot.from_rotvec(np.radians(rng.uniform(-NOISE_DEG, NOISE_DEG, 3))).as_matrix() @ true_T[:3, :3]
    return est


def targets(b, c, arm):
    """Arm L: library close. Arm S (A2): library close, then squeeze to close + sign*fmax/kp, so a digit
    blocked at its library contact posture is driven at its actuator force limit."""
    q_open = np.array([c['open'][j] for j in NAMES])
    q_close = np.array([c['close'][j] for j in NAMES])
    if arm == 'L':
        return q_open, q_close, q_close
    sq = q_close + np.sign(np.round(q_close - q_open, 9)) * b.fmax / KP_FINGER
    return q_open, q_close, np.clip(sq, b.limits[:, 0], b.limits[:, 1])


def rel(b):
    d = b.d
    Rw = d.xmat[b.hand].reshape(3, 3)
    return Rw.T @ (d.xpos[b.body] - d.xpos[b.hand]), Rw.T @ d.xmat[b.body].reshape(3, 3)


def drift(a, ref, point=None):
    """Translation (mm) of a part-fixed point in the wrist frame and rotation (rad). point=None: part origin."""
    off = np.zeros(3) if point is None else point
    dp = float(np.linalg.norm((a[0] + a[1] @ off) - (ref[0] + ref[1] @ off))) * 1000
    ang = float(np.linalg.norm(Rot.from_matrix(a[1] @ ref[1].T).as_rotvec()))
    return dp, ang


def grasp_point(b):
    """Digit-contact centroid in the part frame (A2); the wrist origin if no digit touches the part."""
    d = b.d
    pts = [d.contact.pos[i] for i in range(d.ncon)
           if {min(b.groups[d.contact.geom1[i]], b.groups[d.contact.geom2[i]]), max(b.groups[d.contact.geom1[i]], b.groups[d.contact.geom2[i]])} <= {2, 3, 4, 5}
           and 5 in (b.groups[d.contact.geom1[i]], b.groups[d.contact.geom2[i]])]
    c = np.mean(pts, axis=0) if pts else d.xpos[b.hand]
    R = d.xmat[b.body].reshape(3, 3)
    return R.T @ (c - d.xpos[b.body])


def trial(b, support, side, rest_low, c, idx, arm, seed):
    m, d = b.m, b.d
    rng = np.random.default_rng([seed, idx, 0 if arm == 'L' else 1])
    est = observe(b.T, rng)
    h = pose(est @ np.asarray(c['T_part_hand'], float))
    approach = est[:3, :3] @ np.asarray(c.get('approach_part', [1., 0., 0.]), float)
    pre = h.copy()
    pre[:3] -= c['approach_m'] * approach / np.linalg.norm(approach)
    up = h.copy()
    up[2] += LIFT
    q_open, q_close, q_sq = targets(b, c, arm)
    mj.mj_resetData(m, d)
    d.qpos[:] = b.rest
    d.qpos[:7] = pre
    d.qpos[b.qi] = q_open
    mj.mj_forward(m, d)
    sched = [('approach', pre, h, q_open, q_open), ('close', h, h, q_open, q_close), ('squeeze', h, h, q_close, q_sq),
             ('confirm', h, h, q_sq, q_sq), ('lift', h, up, q_sq, q_sq), ('hold', up, up, q_sq, q_sq)]
    is_support = np.zeros(m.ngeom, bool)
    is_support[support] = True
    is_side = np.zeros(m.ngeom, bool)
    is_side[side] = True
    hold_side = 0
    force = np.zeros(6)
    ref = hold_ref = end_lift = lost_t = gp = None
    max_cl_o, max_hold_o, end_lift_o = [0., 0.], [0., 0.], None
    formed = hand_rack = palm_hold = False
    max_cl, max_hold = [0., 0.], [0., 0.]
    hold_n = hold_opp = hold_support = 0
    fsum = []
    load_max = np.zeros(7)
    sat_n = grip_steps = 0
    for phase, p0, p1, q0, q1 in sched:
        n = STEPS[phase]
        v = np.linspace(0, 1, n)
        v = v * v * (3 - 2 * v)
        for k in range(n):
            p = p0 + v[k] * (p1 - p0)
            p[3:] /= np.linalg.norm(p[3:])
            b.step(p, q0 + v[k] * (q1 - q0))
            if phase != 'approach':
                load = np.abs(d.qfrc_actuator[b.vi]) / b.fmax
                load_max = np.maximum(load_max, load)
                sat_n += int((load >= .999).any())
                grip_steps += 1
            if k % SAMPLE and k != n - 1:
                continue
            geoms = d.contact.geom[:d.ncon]
            ga, gz = b.groups[geoms[:, 0]], b.groups[geoms[:, 1]]
            lo, hi = np.minimum(ga, gz), np.maximum(ga, gz)
            digits = set(lo[(hi == 5) & (lo >= 2)].tolist())
            opposed = 2 in digits and (3 in digits or 4 in digits)
            on_support = bool(np.any((is_support[geoms[:, 0]] & (gz == 5)) | (is_support[geoms[:, 1]] & (ga == 5))))
            on_side = bool(np.any((is_side[geoms[:, 0]] & (gz == 5)) | (is_side[geoms[:, 1]] & (ga == 5))))
            if phase != 'approach' and np.any((lo == 0) & (hi >= 1) & (hi <= 4)):
                hand_rack = True
            if phase == 'confirm' and k == n - 1:
                formed = opposed
                ref = rel(b)
                gp = grasp_point(b)
            if ref is not None:
                cur = rel(b)
                dp, ang = drift(cur, ref, gp)
                max_cl = [max(max_cl[0], dp), max(max_cl[1], ang)]
                max_cl_o[0] = max(max_cl_o[0], drift(cur, ref)[0])
                if lost_t is None and (dp > LOST_MM or ang > LOST_RAD):
                    lost_t = round(float(d.time), 3)
            if phase == 'lift' and k == n - 1:
                end_lift = drift(rel(b), ref, gp)
                end_lift_o = drift(rel(b), ref)
            if phase == 'hold':
                if hold_ref is None:
                    hold_ref = rel(b)
                dp, ang = drift(rel(b), hold_ref, gp)
                max_hold = [max(max_hold[0], dp), max(max_hold[1], ang)]
                max_hold_o[0] = max(max_hold_o[0], drift(rel(b), hold_ref)[0])
                hold_n += 1
                hold_opp += int(opposed)
                hold_support += int(on_support)
                hold_side += int(on_side)
                palm_hold |= bool(np.any((lo == 1) & (hi == 5)))
                f = 0.
                for i in np.flatnonzero((hi == 5) & (lo >= 2)):
                    mj.mj_contactForce(m, d, int(i), force)
                    f += float(force[0])
                fsum.append(f)
    lifted_mm = (part_vertices(b)[:, 2].min() - rest_low) * 1000
    finite = bool(np.isfinite(d.qpos).all())
    warn = int(sum(w.number for w in d.warning))
    P = dict(P1_formed=bool(formed), P2_no_loss=bool(lost_t is None),
             P3_off_support=bool(hold_support == 0 and lifted_mm >= LIFT_CLEAR_MM),
             P4_hold_screen=bool(max_hold[0] <= HOLD_MM and float(np.degrees(max_hold[1])) <= HOLD_DEG),
             P5_opposition=bool(hold_n > 0 and hold_opp / hold_n >= .9),
             P6_clean=bool(not hand_rack and not palm_hold and finite and warn == 0))
    return dict(part=b.pid, slot=b.slot['id'], candidate=c['id'], index=idx, arm=arm, seed=seed, **P,
                passed=bool(all(P.values())),
                end_lift_slip_mm=round(end_lift[0], 2) if end_lift else None,
                end_lift_rot_deg=round(float(np.degrees(end_lift[1])), 2) if end_lift else None,
                origin_end_lift_slip_mm=round(end_lift_o[0], 2) if end_lift_o else None,
                origin_closure_max_slip_mm=round(max_cl_o[0], 2), origin_hold_max_slip_mm=round(max_hold_o[0], 2),
                grasp_point_part_mm=np.round(gp * 1000, 1).tolist() if gp is not None else None,
                closure_max_slip_mm=round(max_cl[0], 2), closure_max_rot_deg=round(float(np.degrees(max_cl[1])), 2),
                hold_max_slip_mm=round(max_hold[0], 2), hold_max_rot_deg=round(float(np.degrees(max_hold[1])), 2),
                lost_t_s=lost_t, hold_support_fraction=round(hold_support / max(hold_n, 1), 4),
                hold_side_contact_fraction=round(hold_side / max(hold_n, 1), 4),
                hold_opposition=round(hold_opp / max(hold_n, 1), 4), lifted_mm=round(float(lifted_mm), 2),
                digit_force_peak_N=round(max(fsum), 2) if fsum else None,
                digit_force_median_N=round(float(np.median(fsum)), 2) if fsum else None,
                load_fraction_max=load_max.round(3).tolist(), saturated_fraction=round(sat_n / max(grip_steps, 1), 4),
                hand_rack=bool(hand_rack), palm_hold=bool(palm_hold), finite=finite, solver_warnings=warn)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('library_dir')
    ap.add_argument('out')
    ap.add_argument('--smoke', action='store_true')
    a = ap.parse_args()
    with open(a.out, 'a') as fh:
        for pid, slot, arms in CASES:
            cands = json.loads((Path(a.library_dir) / f'{pid}.json').read_text())['candidates']
            b, support, side, rest_low = build(pid, slot)
            jobs = [(0, 'L', 0)] if a.smoke else [(i, arm, s) for arm in arms for s in SEEDS for i in range(len(cands))]
            for i, arm, s in jobs:
                t0 = time.time()
                r = trial(b, support, side, rest_low, cands[i], i, arm, s)
                r.update(support_geoms=[b.m.geom(g).name for g in support], side_geoms=[b.m.geom(g).name for g in side], wall_s=round(time.time() - t0, 1), smoke=a.smoke)
                fh.write(json.dumps(r) + '\n')
                fh.flush()
                print(pid, i, arm, s, r['passed'], r['closure_max_slip_mm'], r['closure_max_rot_deg'], r['lifted_mm'],
                      r['digit_force_peak_N'], r['wall_s'], flush=True)


if __name__ == '__main__':
    main()
