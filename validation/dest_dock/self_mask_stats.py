"""Analysis for the --self-mask paired test (plan: validation/dest_dock/self_mask_plan.md). Evaluation only.

Usage: self_mask_stats.py <runs_dir> <out_json> [--with-r2] [--arms B,M] [--seeds 3300-3459]
Run directories: <runs_dir>/<ARM>_s<seed>/result.json, written with NAV_DEBUG_LOG set (dest_debug, debug_truth).

Primary endpoint, false destination acquisition: the FIRST accepted destination fit (dest_debug entry with accepted=True)
differs from the true range by more than 0.15 m. True range = -x of the evaluator truth sample (debug_truth, 0.1 s grid,
stage 'dest_approach', destination-rack frame) nearest to the frame's absolute time (dest_debug t is local to the
'Destination approach started' event). Denominator: runs that reach the destination approach. A run that reaches it with
no accepted frame is counted separately as 'no acquisition', not as a false acquisition.
Full loop (truth-checked): full_loop_s set and every leg's evaluator success true. A run with no result is a failure.
p95 is nearest-rank. Exact McNemar = two-sided binomial test on discordant pairs.
"""
import json, math, statistics, sys, collections
from pathlib import Path
from scipy.stats import binomtest

FALSE_ACQ_M = .15
args = sys.argv[1:]
R = Path(args[0]); OUT = args[1]
USE_R2 = '--with-r2' in args
arms = args[args.index('--arms') + 1].split(',') if '--arms' in args else ['B', 'M']
lo, hi = map(int, (args[args.index('--seeds') + 1] if '--seeds' in args else '3300-3459').split('-'))
seeds = range(lo, hi + 1)


def wilson(k, n, z=1.96):
    if not n: return None
    p = k / n; d = 1 + z * z / n; c = (p + z * z / (2 * n)) / d
    h = z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / d
    return [round(c - h, 3), round(c + h, 3)]


def p95(x):
    x = sorted(x); return x[min(len(x) - 1, math.ceil(.95 * len(x)) - 1)] if x else None


def mcnemar(b, c):
    return binomtest(min(b, c), b + c, .5).pvalue if b + c else 1.0


def acquisition(d):
    ev = {name: t for t, name in d.get('events') or []}
    if 'Destination approach started' not in ev:
        return dict(reached=False)
    t0 = ev['Destination approach started']
    first = next((f for f in d.get('dest_debug') or [] if f.get('accepted')), None)
    if first is None:
        return dict(reached=True, acquired=False)
    ta = t0 + first['t']
    tr = [r for r in d.get('debug_truth') or [] if r[5] == 'dest_approach']
    if not tr:
        return dict(reached=True, acquired=True, truth=None)
    s = min(tr, key=lambda r: abs(r[0] - ta))
    true_range = -s[1]; fit = first['hit']['distance']
    return dict(reached=True, acquired=True, t_local=first['t'], fit=round(fit, 4), true=round(true_range, 4),
                err=round(fit - true_range, 4), truth_dt=round(s[0] - ta, 3), false=abs(fit - true_range) > FALSE_ACQ_M)


def load(a, s):
    p1 = R / f'{a}_s{s}' / 'result.json'; p2 = R / f'{a}_s{s}_r2' / 'result.json'
    rec = dict(attempt1='result' if p1.exists() else 'no result')
    p = p1 if p1.exists() else (p2 if USE_R2 and p2.exists() else None)
    if p is None:
        return dict(rec, ok=False, truth_ok=False, reason='no result' + (' in either attempt' if USE_R2 else ' (first attempt)'),
                    t=None, fall=False, contact=False, acq=dict(reached=None), trace=None)
    d = json.loads(p.read_text())
    legs = d.get('legs') or {}
    return dict(rec, ok=d.get('full_loop_s') is not None,
                truth_ok=d.get('full_loop_s') is not None and bool(legs) and all(v['success'] for v in legs.values()),
                t=d.get('full_loop_s'), reason=d.get('controller_reason') or '',
                fall=bool(d.get('falls_total')) or any('fall' in m for m in (d.get('fail_marks') or [])),
                contact=bool(d.get('rack_contact_bodies')) or any((v.get('rack_contact_ms') or 0) + (v.get('invalid_contact_ms') or 0) > 0 for v in legs.values()),
                acq=acquisition(d), trace=d.get('trace_sha256'), self_mask=d.get('self_mask', False))


res = {a: {s: load(a, s) for s in seeds} for a in arms}
out = dict(plan='validation/dest_dock/self_mask_plan.md', analysis='sensitivity (second attempts substituted)' if USE_R2 else 'primary',
           seeds=f'{lo}-{hi}', arms={}, pairs={})
for a in arms:
    r = list(res[a].values()); n = len(r)
    k = sum(x['truth_ok'] for x in r); t = [x['t'] for x in r if x['truth_ok']]
    reached = [x for x in r if x['acq'].get('reached')]
    out['arms'][a] = dict(
        n=n, truth_checked_full_loops=k, wilson95=wilson(k, n), controller_full_loops=sum(x['ok'] for x in r),
        loop_s_median=statistics.median(t) if t else None, loop_s_p95=p95(t),
        reached_dest_approach=len(reached),
        false_dest_acquisitions=sum(bool(x['acq'].get('false')) for x in reached),
        no_dest_acquisition=sum(x['acq'].get('acquired') is False for x in reached),
        dest_rack_lost=sum(x['reason'] == 'Destination approach: Rack lost' for x in r),
        runs_with_fall=sum(x['fall'] for x in r), runs_with_contact=sum(x['contact'] for x in r),
        failures=dict(collections.Counter(x['reason'] for x in r if not x['truth_ok'])),
        false_acquisition_seeds=[s for s in seeds if res[a][s]['acq'].get('false')])
if len(arms) == 2:
    x, y = arms
    b = sum(res[x][s]['truth_ok'] and not res[y][s]['truth_ok'] for s in seeds)
    c = sum(res[y][s]['truth_ok'] and not res[x][s]['truth_ok'] for s in seeds)
    out['pairs'][f'{x}_vs_{y}'] = dict(discordant={f'{x}_only': b, f'{y}_only': c}, mcnemar_exact_p=mcnemar(b, c),
                                       identical_traces=sum(res[x][s]['trace'] is not None and res[x][s]['trace'] == res[y][s]['trace'] for s in seeds))
    B, M = out['arms'][x], out['arms'][y]
    enough = B['false_dest_acquisitions'] >= 3
    out['pass_rule'] = dict(
        r1_mechanism=bool(M['false_dest_acquisitions'] <= 1 and M['false_dest_acquisitions'] < B['false_dest_acquisitions']),
        r1_enough_events_in_B=enough,
        r2_noninferior=bool(M['truth_checked_full_loops'] >= B['truth_checked_full_loops'] - 3 and not (b > c and mcnemar(b, c) < .05)),
        r3_no_regression=bool(M['runs_with_fall'] <= B['runs_with_fall'] and M['runs_with_contact'] <= B['runs_with_contact']
                              and M['loop_s_median'] is not None and B['loop_s_median'] is not None
                              and M['loop_s_median'] - B['loop_s_median'] <= 2.0))
    pr = out['pass_rule']
    out['verdict'] = ('PASS' if pr['r1_mechanism'] and pr['r2_noninferior'] and pr['r3_no_regression'] and enough else
                      'NOT ENOUGH EVENTS (opt-in at most)' if pr['r2_noninferior'] and pr['r3_no_regression'] and not enough else 'FAIL')
out['per_seed'] = {a: {s: res[a][s] for s in seeds} for a in arms}
json.dump(out, open(OUT, 'w'), indent=1, default=str)
print(json.dumps({k: out[k] for k in out if k != 'per_seed'}, indent=1, default=str))
