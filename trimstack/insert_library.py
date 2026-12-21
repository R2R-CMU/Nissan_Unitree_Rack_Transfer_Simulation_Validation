"""Destination-feasible grasp library stage (DEVELOPMENT; gate pending; no claim).

Draws candidates with grasps._sample (the generator's wide mode), then keeps those that pass, in cheap-to-expensive order:

1. the generator pick screen: grasps._geometry (contact review, self and rack clearance, wrist moment);
2. the arm-level source pick and withdraw: motion.Pick at the source slot with the transfer's defaults;
3. the destination test at sign level: insert_plan set-down and insert prefix (plan_setdown) at the caller's base, with
   the margin slacks recorded (band_check._slacks convention; negative = short of the margin);
4. optional, recorded always when requested: the fixture bench short-draw test (the library's own criterion).

Sign decides feasibility (a planner refusal rejects); margins decide claims and are recorded per candidate, never used
to reject here unless the caller asks (require_margin). Nothing here names a part, a slot or a grasp: every id,
slot, hold run and planner setting is an argument. Every candidate is recorded with the reason it was kept or refused.

Entry point: python -m trimstack.insert_library --help
"""

import argparse
import json
import os
import time
from collections import Counter
from pathlib import Path

SCHEMA = 'insert_library/1'
STATUS = 'development; gate pending; sign-level destination test, margins recorded, no claim'


def run_stage(draws, source_test, dest_test, *, target, draw_budget, bench_test=None, require_bench=False,
              require_margin=False, margin_ok=None):
    """Pure orchestration (no simulator import). Stops at `target` survivors or when `draw_budget` draws are used.

    draws: iterable of (seed, candidates, n_drawn) batches. Each batch is sampled by the caller; `n_drawn` counts the
           generator's draws for the batch, so the budget is in draws, not in valid candidates.
    source_test(c) -> dict with 'passed' (bool) and 'reason'.
    dest_test(c)   -> dict with 'feasible' (bool), 'reason', and margin fields.
    bench_test(c)  -> dict with 'passed' (bool) (optional; recorded, and a gate only if require_bench).
    margin_ok(dest) -> bool (optional; used only if require_margin).
    Returns a dict: survivors (ids), records (one per candidate reaching the stage), counts, draws_used, stopped.
    """
    records, survivors, kept = [], [], []
    refused = Counter()
    drawn = 0
    stopped = 'exhausted'
    for seed, candidates, n_drawn in draws:
        if drawn + int(n_drawn) > draw_budget:
            stopped = 'budget'
            break
        drawn += int(n_drawn)
        for c in candidates:
            rec = {'id': c['id'], 'seed': seed}
            src = source_test(c)
            rec['source'] = src
            if not src.get('passed'):
                rec['kept'] = False
                rec['refused_by'] = 'source'
                refused['source: ' + str(src.get('reason'))[:60]] += 1
                records.append(rec)
                continue
            dst = dest_test(c)
            rec['dest'] = dst
            if not dst.get('feasible'):
                rec['kept'] = False
                rec['refused_by'] = 'destination'
                refused['destination: ' + str(dst.get('reason'))[:60]] += 1
                records.append(rec)
                continue
            if bench_test is not None:
                rec['bench'] = bench_test(c)
                if require_bench and not rec['bench'].get('passed'):
                    rec['kept'] = False
                    rec['refused_by'] = 'bench'
                    refused['bench short draw'] += 1
                    records.append(rec)
                    continue
            if require_margin and not (margin_ok and margin_ok(dst)):
                rec['kept'] = False
                rec['refused_by'] = 'margin'
                refused['margin shortfall'] += 1
                records.append(rec)
                continue
            rec['kept'] = True
            survivors.append(c['id'])
            kept.append(c)
            records.append(rec)
            if len(survivors) >= target:
                stopped = 'target'
                break
        if stopped == 'target':
            break
        if drawn >= draw_budget:
            stopped = 'budget'
            break
    return {'survivors': survivors, 'candidates': kept, 'records': records, 'refused': dict(refused),
            'draws_used': drawn, 'stopped': stopped}


def margin_met(dest):
    """True when every recorded margin is >= 0 (the claim-level condition; not used to keep candidates by default)."""
    vals = [dest.get('partrack_min_mm'), dest.get('hand_rack_min_mm')]
    return all(v is not None and v >= 0 for v in vals)


def draw_batches(bench, seeds, count, mode='wide', reasons_out=None, spec=None):
    """Batches (seed, pool, count): grasps._sample then grasps._geometry (the generator pick screen).
    The sampler's refusal counts are added to reasons_out (a Counter) when given."""
    from collections import Counter as _C
    from . import grasps

    for seed in seeds:
        raw, reasons = grasps._sample(bench, seed, count, mode)
        if reasons_out is not None:
            reasons_out.update(reasons)
        pool, rejects = grasps._geometry(bench, raw, spec or {})
        if reasons_out is not None:
            reasons_out.update('geometry: ' + r['reason'] for r in rejects)
        yield seed, pool, count


def source_pick_test(root, source_slot, T_world_part):
    """Arm-level source pick and withdraw with the transfer defaults (motion.Pick, start = dock posture, no turn profile)."""
    from . import motion

    def test(c):
        try:
            p = motion.Pick(root, source_slot, T_world_part, [c])
        except Exception as exc:          # a planner error is a refusal, recorded with its text
            return {'passed': False, 'reason': 'error: %s' % str(exc)[:120]}
        names = [s[0] for s in p.path]
        ok = p.candidate is not None and p.candidate.get('id') == c['id'] and 'withdraw' in names
        reason = None if ok else (p.rejected[0]['reason'] if p.rejected else (p.reason or 'no withdraw'))
        return {'passed': bool(ok), 'reason': reason, 'withdraw': 'withdraw' in names}

    return test


def destination_test(root, part_id, dest_slot, q_hold, base, torso_align, torso_end, z_c, settings, hold_prior):
    """Sign-level set-down and insert prefix (insert_plan.plan_setdown) with per-stage margin slacks recorded."""
    import numpy as np
    from . import band_check, insert_plan as ip, transfer_place as tp

    def test(c):
        t = time.time()
        pl = ip.InsertPlanner(root, dest_slot, base, torso_align=torso_align, torso_end=torso_end, z_c=z_c,
                              part_id=part_id)
        pl.arm.ik_restart = tp.IK_RESTART
        T0 = np.asarray(hold_prior(c), float)
        out = {'feasible': False}
        prev = ip.SUPPORTED_RELEASE
        ip.SUPPORTED_RELEASE = True
        try:
            _segs, info = pl.plan_setdown(q_hold, T0, c, **settings)
            slack = band_check._slacks(pl, info['stages'], pl._lever_part)
            out.update(slack)
            out.update(feasible=True, reason=None)
        except Exception as exc:
            out.update(reason=str(exc)[:200], failed_stage=(str(pl.report.get('failure')).split(':')[0]
                                                            if pl.report.get('failure') else None))
        finally:
            ip.SUPPORTED_RELEASE = prev
        out['seconds'] = round(time.time() - t, 2)
        return out

    return test


def write_library(path, result, meta):
    """Writes a new library file (JSON). The caller chooses a fresh path; an existing file is never overwritten."""
    path = Path(path)
    body = dict(schema=SCHEMA, status=STATUS, **meta, survivors=result['survivors'],
                candidates=result.get('candidates', []), stopped=result['stopped'],
                draws_used=result['draws_used'], refused=result['refused'], records=result['records'])
    with open(path, 'x') as fh:          # exclusive create: never overwrites
        fh.write(json.dumps(body, indent=1, default=str) + '\n')


def _placement_T(root, slot):
    """World pose of the part at a rack slot, from the scene placement (the source pick's nominal pose)."""
    import json as _json
    import numpy as np
    from scipy.spatial.transform import Rotation as Rr
    scene = _json.loads((Path(root) / 'scene.json').read_text())
    pl = next(p for p in scene['placements'] if p['slot'] == slot)
    w, x, y, z = pl['quat']
    T = np.eye(4)
    T[:3, :3] = Rr.from_quat([x, y, z, w]).as_matrix()
    T[:3, 3] = pl['pos']
    return T


def main(argv=None):
    import numpy as np
    from . import insert_bench as ib
    from . import insert_plan as ip
    from . import transfer_place as tp
    from .grasp_bench import Bench

    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--root', default=os.environ.get('TRIM_ROOT') or str(Path.home() / 'nissan_workcell_2026-12-13'))
    ap.add_argument('--part-id', required=True)
    ap.add_argument('--source-slot', required=True)
    ap.add_argument('--dest-slot', required=True)
    ap.add_argument('--z-c', type=float, required=True, help='insert height of the opening centre (m)')
    ap.add_argument('--hold-run', required=True, help='recorded hold run (stage input for the arm posture only)')
    ap.add_argument('--seeds', required=True, help='comma list of draw seeds')
    ap.add_argument('--count', type=int, default=100000, help='draws per seed')
    ap.add_argument('--mode', default='wide')
    ap.add_argument('--target', type=int, default=3, help='survivors wanted')
    ap.add_argument('--budget', type=int, default=1000000, help='total draws')
    ap.add_argument('--base', type=float, nargs=7, required=True,
                    help='destination dock base (x y z qw qx qy qz) for the destination slot')
    ap.add_argument('--torso-align', type=float, nargs=3, default=(-0.2, 0., 0.))
    ap.add_argument('--torso-end', type=float, nargs=3, default=(0.85, 0.30, 0.40))
    ap.add_argument('--require-bench', action='store_true', help='also gate on the fixture bench short draw')
    ap.add_argument('--require-margin', action='store_true', help='also gate on every recorded margin >= 0')
    ap.add_argument('--out', required=True, help='fresh library path (never overwritten)')
    a = ap.parse_args(argv)

    root = Path(a.root)
    spec = {'source_slot': a.source_slot}
    base = np.asarray(a.base, float)
    ip.SUPPORTED_RELEASE = True
    bench = Bench(root, a.part_id, spec=spec)  # the source-slot bench
    m = ib.model(ib.scene_for(a.source_slot, 'standard', True, root))
    q_hold = ib.hold_frames(m, a.hold_run)[0]
    settings = dict(tp.PLACE_SETTINGS)
    reasons = Counter()
    batches = draw_batches(bench, [int(s) for s in a.seeds.split(',')], a.count, a.mode, reasons, spec)
    source = source_pick_test(root, a.source_slot, _placement_T(root, a.source_slot))
    dest = destination_test(root, a.part_id, a.dest_slot, q_hold, base, np.asarray(a.torso_align, float),
                            np.asarray(a.torso_end, float), a.z_c, settings, ip.candidate_in_hand_prior)
    bench_test = None
    if a.require_bench:
        bench_test = bench_short_test(root, a.part_id, spec)
    result = run_stage(batches, source, dest, target=a.target, draw_budget=a.budget, bench_test=bench_test,
                       require_bench=a.require_bench, require_margin=a.require_margin, margin_ok=margin_met)
    write_library(a.out, result, dict(part_id=a.part_id, source_slot=a.source_slot, dest_slot=a.dest_slot,
                                      z_c=a.z_c, seeds=a.seeds, count_per_seed=a.count, mode=a.mode,
                                      base=[float(v) for v in base], torso_align=list(a.torso_align),
                                      torso_end=list(a.torso_end), sampler_refusals=dict(reasons),
                                      hold_run_role='stage input; not the truth'))
    print(json.dumps({k: result[k] for k in ('survivors', 'draws_used', 'stopped', 'refused')}, default=str))


def bench_short_test(root, part_id, spec):
    """The fixture bench short-draw test (the library's own criterion, grasps._short)."""
    from . import grasps

    def test(c):
        out = {}
        for profile in ('parts', 'fine'):
            runs = grasps._short(root, part_id, spec, [c], profile)
            out[profile] = bool(runs) and all(r.get('passed') for r in runs)
        return {'passed': all(out.values()), 'profiles': out}

    return test


if __name__ == '__main__':
    main()
