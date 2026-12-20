"""Generated near-CoM and palm-support (cradle) grasps for a partly pulled part: generation, reachability filter
and floating-hand screen (development; gate pending). Simulation only. Protocol: WINDOW_PRE_REGISTRATION.md.

  generate OUTDIR          candidate banks at the registered pulls (trimstack.grasp_window, CAD + mass + hand model)
  select OUTDIR            right-arm IK and static collision along the approach at the source dock, cap per cell
  bench OUTDIR OUT.jsonl   part1 control (A2 rules, seated) + stage 1 (A2 off-support hold at the pulled pose)
                           + stage 2 (in-slot withdraw, full rack, lift within the slot's lift room)

Truth is used for scoring and for the noisy observation stand-in only. Nothing is welded, friction is unchanged,
the part follows no prescribed trajectory, right hand only.
"""
import argparse
import json
import sys
import time
from pathlib import Path

import mujoco as mj
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[3]))
sys.path.insert(0, str(Path(__file__).resolve().parent))
import cantilever_bench as CB  # noqa: E402  (as-run A2 bench; imported, not edited)
from trimstack import grasp_window as W  # noqa: E402
from trimstack.grasp_bench import Bench, pose  # noqa: E402
from trimstack.job import ROOT  # noqa: E402

PART, SLOT = 'part3', 'S25'
D1_GRID = (0.085, 0.21, 0.25, 0.30, 0.35)       # 0.085 = what the planner delivers at the dock today
PINCH_PROGRAM = [(37, 1500, 'aligned'), (83, 1500, 'wide')]
PINCH_APPROACHES = ('front', 'top', 'bottom')
CRADLE_PROGRAM = [(37, 4000, 'cradle')]
COM_BAND_M, MOUTH_MARGIN_M = 0.08, 0.01
CAP = 6                                          # per (d1, class), by generator quality, ties by id
SEEDS = (405, 406)
NO_IK_GATE = False   # set by --no-ik-gate (Amendment W1)
CONTROL = ('part1', 'S13')
WITHDRAW_M, WITHDRAW_STEPS, WITHDRAW_HOLD = 0.30, 3000, 500
WITHDRAW_MIN_FRACTION = 0.9


def bank_path(outdir, d1):
    return Path(outdir) / f'bank_d{int(round(d1 * 1000)):03d}.json'


def cmd_generate(outdir):
    Path(outdir).mkdir(parents=True, exist_ok=True)
    for d1 in D1_GRID:
        out = bank_path(outdir, d1)
        if out.exists():
            raise SystemExit(f'refusing to overwrite {out.name}')
        t0 = time.time()
        pinch = W.generate(ROOT, PART, SLOT, d1, PINCH_PROGRAM, PINCH_APPROACHES, COM_BAND_M, MOUTH_MARGIN_M)
        cradle = W.generate(ROOT, PART, SLOT, d1, CRADLE_PROGRAM, ['cradle'], COM_BAND_M, MOUTH_MARGIN_M)
        res = dict(pinch, candidates=pinch['candidates'] + cradle['candidates'],
                   reasons={**pinch['reasons'], **cradle['reasons']}, wall_s=round(time.time() - t0, 1))
        out.write_text(json.dumps(res))
        print(d1, len(pinch['candidates']), len(cradle['candidates']), res['region_bench_x'], flush=True)


def ik_check(arm, start, other, H_pre, H, open_q, shut_q):
    """Right-arm IK from the planner's two seeds at the dock torso posture, with the planner's static
    collision/torque check (motion._Arm.ff) at the pregrasp, along the straight approach in the candidate's own
    approach direction and at the closed grasp. Not a plan: no align segment, no lift/withdraw tail, and the
    planner model has no part body, so robot-part collision is unchecked. Returns None if feasible, else the last
    reason."""
    from trimstack.motion import Unreachable
    why = 'no seed'
    for init in (start, other):
        q = init.copy()
        q[-7:] = open_q
        try:
            track = []
            for u in np.linspace(0, 1, 9):
                p = (1 - u) * H_pre[:3, 3] + u * H[:3, 3]
                q = arm.solve(q, p, H[:3, :3])
                track.append(q.copy())
            if np.max(np.abs(np.diff(track, axis=0))) > .28:
                raise Unreachable('discontinuous approach')
            for t in track:
                arm.ff(t)
            shut = track[-1].copy()
            shut[-7:] = shut_q
            arm.ff(shut)
            return None
        except Unreachable as e:
            why = str(e)
    return why


def cmd_select(outdir):
    from trimstack.motion import _Arm, _layout, dock_qpos
    arm = _Arm(ROOT)
    start = dock_qpos(ROOT, SLOT)
    other = start.copy()
    other[36:43] = _layout(Path(ROOT))[0][SLOT]['qpos_at_target'][36:43]
    C = np.asarray(_layout(Path(ROOT))[1][SLOT]['pos'], float)    # bench frame = world translated to the slot mouth
    stages, chosen = {}, []
    for d1 in D1_GRID:
        bank = json.loads(bank_path(outdir, d1).read_text())
        Tbp = np.asarray(bank['T_bench_part'], float)
        Tbp_world = Tbp.copy()
        Tbp_world[:3, 3] += C
        for cls in ('pinch', 'cradle'):
            cands = [c for c in bank['candidates'] if c['grasp_class'] == cls]
            ok, reasons = [], {}
            for c in cands:
                H = Tbp_world @ np.asarray(c['T_part_hand'], float)
                Hp = Tbp_world @ np.asarray(c['T_part_pregrasp'], float)
                why = ik_check(arm, start, other, Hp, H, arm.fingers_q(c['open']), arm.fingers_q(c['close']))
                if why is None:
                    ok.append(c)
                else:
                    reasons[why[:60]] = reasons.get(why[:60], 0) + 1
            ok.sort(key=lambda c: (-c['quality'], c['id']))
            pick = ok[:CAP]
            if NO_IK_GATE:   # Amendment W1: cap and ranking over all generated candidates; IK status as a label
                ik_ok = {c['id'] for c in ok}
                pick = [dict(c, ik_feasible=c['id'] in ik_ok)
                        for c in sorted(cands, key=lambda c: (-c['quality'], c['id']))[:CAP]]
            stages[f'{d1:.3f}/{cls}'] = dict(generated=len(cands), ik_feasible=len(ok), selected=len(pick),
                                              ik_reasons=reasons, empty_window=bank['region_bench_x'] is None)
            for c in pick:
                chosen.append(dict(c, d1_m=d1, T_bench_part=bank['T_bench_part']))
            print(d1, cls, stages[f'{d1:.3f}/{cls}'], flush=True)
    (Path(outdir) / ('selected_w1.json' if NO_IK_GATE else 'selected.json')).write_text(json.dumps(dict(stages=stages, candidates=chosen)))


def build_pulled(pid, slot, d1, full_rack):
    """Bench at pull d1 with the part settled on the full rack (hand parked away). full_rack=False (stage 1, A2,
    amended for pulled poses): rack geoms touching the part are classed by the contact normal on the part: support
    (pushes up, n_z > 0.7), hold-down (pushes down, n_z < -0.7; e.g. the shelf above a part tipped on the lip),
    side (|n_z| <= 0.7). All three stay active; every other rack geom is disabled and the part settled again.
    trial() disables the hold-down geoms at the start of the lift, so the lift tests the hold off support.
    Returns (bench, support, side, hold_down, rest_low, settle stats)."""
    b = Bench(ROOT, pid, spec={'source_slot': slot, 'setback_m': 0.006 - d1})
    stats = [W.settle_pulled(b, CB.IMPRATIO)]
    m, d = b.m, b.d
    rest_low = float(CB.part_vertices(b)[:, 2].min())
    if full_rack:
        return b, [], [], [], rest_low, stats
    support, side, down = set(), set(), set()
    for i in range(d.ncon):
        g1, g2 = int(d.contact.geom1[i]), int(d.contact.geom2[i])
        if {b.groups[g1], b.groups[g2]} != {0, 5}:
            continue
        rack = g1 if b.groups[g1] == 0 else g2
        up = d.contact.frame[i, 2] * (1 if rack == g1 else -1)     # normal component pushing the part upward
        if up > CB.WEIGHT_NZ:
            support.add(rack)
        elif up < -CB.WEIGHT_NZ:
            down.add(rack)
        else:
            side.add(rack)
    side -= support | down
    down -= support
    if not support:
        raise RuntimeError('no upward-supporting rack geom under the part')
    for g in np.flatnonzero(b.groups == 0):
        if int(g) not in support | side | down:
            m.geom_contype[g] = m.geom_conaffinity[g] = 0
    stats.append(W.settle_pulled(b, CB.IMPRATIO))
    touching = {int(g) for pair in d.contact.geom[:d.ncon] for g in pair if b.groups[g] == 0 and 5 in b.groups[pair]}
    if not touching & support:
        raise RuntimeError('part not supported after removing the other rack geoms')
    b.contype0 = (m.geom_contype.copy(), m.geom_conaffinity.copy())
    rest_low = float(CB.part_vertices(b)[:, 2].min())
    return b, sorted(support), sorted(side), sorted(down), rest_low, stats


def lift_room(pid, slot):
    """Insert-slot lift used by the planner: min(4 mm, 0.48 x vertical clearance)."""
    scene = json.loads((Path(ROOT) / 'scene.json').read_text())
    s = next(x for r in scene['racks'] for x in r['slots'] if x['id'] == slot)
    p = next(x for x in scene['parts'] if x['id'] == pid)
    return min(.004, max(.001, .48 * (s['size'][2] - p['size_m'][2])))


def contacts(b):
    geoms = b.d.contact.geom[:b.d.ncon]
    ga, gz = b.groups[geoms[:, 0]], b.groups[geoms[:, 1]]
    return geoms, np.minimum(ga, gz), np.maximum(ga, gz)


def trial(b, support, side, down, rest_low, c, idx, arm, seed, stage, control=False):
    """stage 'hold': A2 schedule and rules (class-specific P1/P5/P6 for cradles). stage 'withdraw': same grasp, then
    lift within the lift room and withdraw WITHDRAW_M along -x with the full rack active."""
    m, d = b.m, b.d
    cradle = c.get('grasp_class') == 'cradle'
    # Control: the A2 noise stream. Candidates: a separate stream, the same for both stages (paired).
    rng = np.random.default_rng([seed, idx, 0 if arm == 'L' else 1] + ([] if control else [7]))
    if hasattr(b, 'contype0'):
        m.geom_contype[:], m.geom_conaffinity[:] = b.contype0
    est = CB.observe(b.T, rng)
    h = pose(est @ np.asarray(c['T_part_hand'], float))
    approach = est[:3, :3] @ np.asarray(c.get('approach_part', [1., 0., 0.]), float)
    pre = h.copy()
    pre[:3] -= c['approach_m'] * approach / np.linalg.norm(approach)
    q_open, q_close, q_sq = CB.targets(b, c, arm)
    mj.mj_resetData(m, d)
    d.qpos[:] = b.rest
    d.qpos[:7] = pre
    d.qpos[b.qi] = q_open
    mj.mj_forward(m, d)
    if stage == 'hold':
        up = h.copy()
        up[2] += CB.LIFT
        tail = [('lift', h, up, CB.STEPS['lift']), ('hold', up, up, CB.STEPS['hold'])]
    else:
        lift = lift_room(b.pid, b.slot['id'])
        up = h.copy()
        up[2] += lift
        out = up.copy()
        out[0] -= WITHDRAW_M
        tail = [('lift', h, up, 600), ('withdraw', up, out, WITHDRAW_STEPS), ('hold', out, out, WITHDRAW_HOLD)]
    sched = [('approach', pre, h, q_open, q_open, CB.STEPS['approach']), ('close', h, h, q_open, q_close, CB.STEPS['close']),
             ('squeeze', h, h, q_close, q_sq, CB.STEPS['squeeze']), ('confirm', h, h, q_sq, q_sq, CB.STEPS['confirm'])]
    sched += [(n, a, z, q_sq, q_sq, k) for n, a, z, k in tail]
    is_support = np.zeros(m.ngeom, bool)
    is_support[support] = True
    x0 = float(d.qpos[-7])
    ref = hold_ref = lost_t = gp = None
    formed = hand_rack = palm_hold = False
    max_cl, max_hold = [0., 0.], [0., 0.]
    hold_n = hold_opp = hold_support = 0
    palm_ids = np.zeros(m.ngeom, bool)
    palm_ids[W.palm_geoms(b)] = True
    for phase, p0, p1, q0, q1, n in sched:
        if phase == 'lift' and down:
            m.geom_contype[down] = m.geom_conaffinity[down] = 0
        v = np.linspace(0, 1, n)
        v = v * v * (3 - 2 * v)
        for k in range(n):
            p = p0 + v[k] * (p1 - p0)
            p[3:] /= np.linalg.norm(p[3:])
            b.step(p, q0 + v[k] * (q1 - q0))
            if k % CB.SAMPLE and k != n - 1:
                continue
            geoms, lo, hi = contacts(b)
            ga, gz = b.groups[geoms[:, 0]], b.groups[geoms[:, 1]]
            digits = set(lo[(hi == 5) & (lo >= 2)].tolist())
            # Cradle: palm pad only (P1/P5). Pinch and control: any group-1 contact, as in A2 (P6, strict_A2).
            palm = bool(np.any((palm_ids[geoms[:, 0]] & (gz == 5)) | (palm_ids[geoms[:, 1]] & (ga == 5)))) if cradle \
                else bool(np.any((lo == 1) & (hi == 5)))
            opposed = (palm and bool(digits)) if cradle else (2 in digits and (3 in digits or 4 in digits))
            on_support = bool(np.any((is_support[geoms[:, 0]] & (gz == 5)) | (is_support[geoms[:, 1]] & (ga == 5))))
            if phase != 'approach' and np.any((lo == 0) & (hi >= 1) & (hi <= 4)):
                hand_rack = True
            if phase == 'confirm' and k == n - 1:
                formed = opposed
                ref = CB.rel(b)
                gp = CB.grasp_point(b)
            if ref is not None:
                dp, ang = CB.drift(CB.rel(b), ref, gp)
                max_cl = [max(max_cl[0], dp), max(max_cl[1], ang)]
                if lost_t is None and (dp > CB.LOST_MM or ang > CB.LOST_RAD):
                    lost_t = round(float(d.time), 3)
            if phase == 'hold':
                if hold_ref is None:
                    hold_ref = CB.rel(b)
                dp, ang = CB.drift(CB.rel(b), hold_ref, gp)
                max_hold = [max(max_hold[0], dp), max(max_hold[1], ang)]
                hold_n += 1
                hold_opp += int(opposed)
                hold_support += int(on_support)
                palm_hold |= palm
    finite = bool(np.isfinite(d.qpos).all())
    warn = int(sum(w.number for w in d.warning))
    lifted_mm = (CB.part_vertices(b)[:, 2].min() - rest_low) * 1000
    moved_m = x0 - float(d.qpos[-7])
    clean = not hand_rack and finite and warn == 0 and (cradle or not palm_hold)
    if stage == 'hold':
        P = dict(P1_formed=bool(formed), P2_no_loss=bool(lost_t is None),
                 P3_off_support=bool(hold_support == 0 and lifted_mm >= CB.LIFT_CLEAR_MM),
                 P4_hold_screen=bool(max_hold[0] <= CB.HOLD_MM and float(np.degrees(max_hold[1])) <= CB.HOLD_DEG),
                 P5_opposition=bool(hold_n > 0 and hold_opp / hold_n >= .9), P6_clean=bool(clean))
    else:
        P = dict(W1_formed=bool(formed), W2_no_loss=bool(lost_t is None),
                 W3_withdrawn=bool(lost_t is None and moved_m >= WITHDRAW_MIN_FRACTION * WITHDRAW_M),
                 W4_opposition=bool(hold_n > 0 and hold_opp / hold_n >= .9), W5_clean=bool(clean))
    return dict(part=b.pid, slot=b.slot['id'], candidate=c['id'], grasp_class=c.get('grasp_class', 'library'),
                d1_m=c.get('d1_m', 0.0), index=idx, arm=arm, seed=seed, stage=stage, **P, passed=bool(all(P.values())),
                strict_A2=bool(all(P.values()) and not palm_hold) if stage == 'hold' else None,
                closure_max_slip_mm=round(max_cl[0], 2), closure_max_rot_deg=round(float(np.degrees(max_cl[1])), 2),
                hold_max_slip_mm=round(max_hold[0], 2), hold_max_rot_deg=round(float(np.degrees(max_hold[1])), 2),
                lost_t_s=lost_t, hold_support_fraction=round(hold_support / max(hold_n, 1), 4),
                hold_opposition=round(hold_opp / max(hold_n, 1), 4), lifted_mm=round(float(lifted_mm), 2),
                moved_m=round(moved_m, 4), hand_rack=bool(hand_rack), palm_hold=bool(palm_hold), finite=finite,
                solver_warnings=warn)


def cmd_bench(outdir, out, smoke, skip_control=False):
    sel = json.loads((Path(outdir) / ('selected_w1.json' if NO_IK_GATE else 'selected.json')).read_text())['candidates']
    lib1 = json.loads((Path(outdir) / f'{CONTROL[0]}.json').read_text())['candidates']
    seeds = (0,) if smoke else SEEDS
    with open(out, 'a') as fh:
        def emit(r, t0):
            r.update(wall_s=round(time.time() - t0, 1), smoke=smoke)
            fh.write(json.dumps(r) + '\n')
            fh.flush()
            print(r['stage'], r['part'], r['candidate'], r['arm'], r['seed'], r['passed'], r['closure_max_rot_deg'],
                  r['lifted_mm'], r['moved_m'], r['wall_s'], flush=True)
        b, support, side, down, rest_low, st = build_pulled(*CONTROL, 0.0, False)
        print('control settle', st, 'hold-down', down, flush=True)
        for s in (() if skip_control else seeds):
            for i, c in enumerate(lib1[:1] if smoke else lib1):
                t0 = time.time()
                emit(trial(b, support, side, down, rest_low, c, i, 'L', s, 'hold', control=True), t0)
        for d1 in sorted({c['d1_m'] for c in sel}):
            group = [(i, c) for i, c in enumerate(sel) if c['d1_m'] == d1]
            if smoke:
                group = group[:1]
            for stage in ('hold', 'withdraw'):
                b, support, side, down, rest_low, st = build_pulled(PART, SLOT, d1, stage == 'withdraw')
                geo = dict(support=[b.m.geom(g).name for g in support], side=[b.m.geom(g).name for g in side],
                           hold_down=[b.m.geom(g).name for g in down], settle=st)
                print(d1, stage, geo, flush=True)
                for arm in ('L', 'S'):
                    for s in seeds:
                        for i, c in group:
                            t0 = time.time()
                            r = trial(b, support, side, down, rest_low, c, i, arm, s, stage)
                            r.update(geo, ik_feasible=c.get('ik_feasible'))
                            emit(r, t0)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('cmd', choices=['generate', 'select', 'bench'])
    ap.add_argument('outdir')
    ap.add_argument('out', nargs='?')
    ap.add_argument('--smoke', action='store_true')
    ap.add_argument('--no-ik-gate', action='store_true', help='Amendment W1')
    ap.add_argument('--skip-control', action='store_true', help='control already run (Amendment W1)')
    a = ap.parse_args()
    global NO_IK_GATE
    NO_IK_GATE = a.no_ik_gate
    if a.cmd == 'generate':
        cmd_generate(a.outdir)
    elif a.cmd == 'select':
        cmd_select(a.outdir)
    else:
        cmd_bench(a.outdir, a.out, a.smoke, a.skip_control)


if __name__ == '__main__':
    main()
