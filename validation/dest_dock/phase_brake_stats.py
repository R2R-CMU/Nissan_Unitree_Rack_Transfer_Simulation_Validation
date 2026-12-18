"""Analysis for the phase-brake paired test (plan: validation/dest_dock/phase_brake_plan.md). Evaluation only.

Usage: phase_brake_stats.py <runs_dir> <out_json> [--with-r2] [--seeds 3460-3619]
Runs: <runs_dir>/<ARM>_s<seed>/result.json for ARM in B, P. Second attempts: <ARM>_s<seed>_r2 (sensitivity only).
"""
import json, math, statistics, sys, collections
from pathlib import Path
from scipy.stats import binomtest

args = sys.argv[1:]
R = Path(args[0]); OUT = args[1]
USE_R2 = '--with-r2' in args
lo, hi = map(int, (args[args.index('--seeds') + 1] if '--seeds' in args else '3460-3619').split('-'))
seeds = range(lo, hi + 1)
ARMS = ('B', 'P')
CORR = 'Stopped outside the approach corridor'


def wilson(k, n, z=1.96):
    if not n: return None
    p = k / n; d = 1 + z * z / n; c = (p + z * z / (2 * n)) / d
    h = z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / d
    return [round(c - h, 3), round(c + h, 3)]


def p95(x):
    x = sorted(x); return x[min(len(x) - 1, math.ceil(.95 * len(x)) - 1)] if x else None


def load(a, s):
    p1 = R / f'{a}_s{s}' / 'result.json'; p2 = R / f'{a}_s{s}_r2' / 'result.json'
    p = p1 if p1.exists() else (p2 if USE_R2 and p2.exists() else None)
    if p is None:
        return dict(present=False, ok=False, reason='no result', t=None, fall=False, contact=False, corr=False,
                    s13_x=None, dest_x=None, flag=None, approach_fail=False, reached_dest=None, s13_settled=None,
                    dest_settled=None)
    d = json.loads(p.read_text()); legs = d.get('legs') or {}
    ev = {n for _, n in d.get('events') or []}
    tr = d.get('debug_truth') or []
    def settled(stage, goal):   # truth x of the last sample in the approach stage, minus the goal x (evaluation only)
        rows = [r for r in tr if r[5] == stage]
        return round(rows[-1][1] - goal[0], 4) if rows and goal else None
    reason = d.get('controller_reason') or ''
    return dict(present=True,
                ok=d.get('full_loop_s') is not None and bool(legs) and all(v['success'] for v in legs.values()),
                t=d.get('full_loop_s'), reason=reason, corr=CORR in reason,
                fall=bool(d.get('falls_total')) or any('fall' in m for m in (d.get('fail_marks') or [])),
                contact=bool(d.get('rack_contact_bodies')) or any((v.get('rack_contact_ms') or 0) + (v.get('invalid_contact_ms') or 0) > 0 for v in legs.values()),
                s13_x=((legs.get('s13_dock') or {}).get('dock_error') or {}).get('x'),
                dest_x=((legs.get('dest_dock') or {}).get('dock_error') or {}).get('x'),
                flag='phase_brake' in d, trace=d.get('trace_sha256'),
                approach_fail=reason.startswith('S13 approach') or reason.startswith('Destination approach'),
                reached_dest='Destination approach started' in ev,
                s13_settled=settled('approach_s13', d.get('s13_goal')), dest_settled=settled('dest_approach', d.get('dest_goal')))


res = {a: {s: load(a, s) for s in seeds} for a in ARMS}
for s in seeds:   # arm integrity: every P result carries the flag record, no B result does
    if res['P'][s]['present']:
        assert res['P'][s]['flag'], f'P_s{s} lacks phase_brake record'
    if res['B'][s]['present']:
        assert not res['B'][s]['flag'], f'B_s{s} has phase_brake record'
out = dict(plan='validation/dest_dock/phase_brake_plan.md', analysis='sensitivity (second attempts)' if USE_R2 else 'primary',
           seeds=f'{lo}-{hi}', arms={})
for a in ARMS:
    r = list(res[a].values()); n = len(r); k = sum(x['ok'] for x in r); t = [x['t'] for x in r if x['ok']]
    dx = [x['dest_x'] for x in r if x['dest_x'] is not None]; sx = [x['s13_x'] for x in r if x['s13_x'] is not None]
    out['arms'][a] = dict(n=n, results=sum(x['present'] for x in r), truth_checked_full_loops=k, wilson95=wilson(k, n),
                          loop_s_median=statistics.median(t) if t else None, loop_s_p95=p95(t),
                          corridor_stops=sum(x['corr'] for x in r),
                          corridor_stops_s13=sum(x['corr'] and x['reason'].startswith('S13') for x in r),
                          corridor_stops_dest=sum(x['corr'] and x['reason'].startswith('Destination') for x in r),
                          runs_with_fall=sum(x['fall'] for x in r), runs_with_contact=sum(x['contact'] for x in r),
                          dest_x_max=max(dx) if dx else None, dest_x_over_05=sum(v > .05 for v in dx),
                          s13_x_max=max(sx) if sx else None, s13_x_over_05=sum(v > .05 for v in sx),
                          failures=dict(collections.Counter(x['reason'] or 'controller full loop, truth check failed'
                                                            for x in r if not x['ok'])))
b = sum(res['B'][s]['ok'] and not res['P'][s]['ok'] for s in seeds)
c = sum(res['P'][s]['ok'] and not res['B'][s]['ok'] for s in seeds)
pval = binomtest(min(b, c), b + c, .5).pvalue if b + c else 1.0
B, P = out['arms']['B'], out['arms']['P']
out['pair'] = dict(B_only=b, P_only=c, mcnemar_exact_p=pval,
                   identical_traces=sum(res['B'][s].get('trace') is not None and res['B'][s].get('trace') == res['P'][s].get('trace') for s in seeds))
# Addendum 1 (17 Dec 2026, during the run, before any B vs P result was computed or read): stricter rule 1.
# For P, every S13 or destination approach failure of any reason counts (an overshoot fails as 'Observation stance outside
# approach tolerance', not as a corridor stop), and so does a P run with no result or one that did not reach the
# destination approach on a seed where B did. B keeps the pre-registered corridor-stop count.
P_unknown = [s for s in seeds if not res['P'][s]['present']
             or (res['B'][s]['reached_dest'] and not res['P'][s]['reached_dest'])]
P_r1 = sum(res['P'][s]['approach_fail'] for s in seeds) + len(P_unknown)
B_corr_seeds = [s for s in seeds if res['B'][s]['corr']]
out['addendum1'] = dict(P_approach_failures_any_reason=sum(res['P'][s]['approach_fail'] for s in seeds),
                        P_unknown_counted=P_unknown, P_count_for_rule1=P_r1,
                        P_on_B_corridor_seeds={s: dict(ok=res['P'][s]['ok'], reason=res['P'][s]['reason'],
                                                       s13_settled=res['P'][s]['s13_settled'],
                                                       dest_settled=res['P'][s]['dest_settled']) for s in B_corr_seeds},
                        settled_truth={a: dict(s13=[res[a][s]['s13_settled'] for s in seeds],
                                               dest=[res[a][s]['dest_settled'] for s in seeds]) for a in ARMS})
for a in ARMS:
    d_ = [v for v in out['addendum1']['settled_truth'][a]['dest'] if v is not None]
    s_ = [v for v in out['addendum1']['settled_truth'][a]['s13'] if v is not None]
    out['arms'][a].update(dest_settled_min=min(d_) if d_ else None, dest_settled_max=max(d_) if d_ else None,
                          s13_settled_min=min(s_) if s_ else None, s13_settled_max=max(s_) if s_ else None,
                          approach_failures_any_reason=sum(res[a][s]['approach_fail'] for s in seeds))
enough = B['corridor_stops'] >= 3
r1 = P_r1 <= 2 and P_r1 < B['corridor_stops']
r1_few = P_r1 <= 2 and P_r1 <= B['corridor_stops']
r2 = P['truth_checked_full_loops'] >= B['truth_checked_full_loops'] and not (b > c and pval < .05)
r3 = (P['runs_with_fall'] <= B['runs_with_fall'] and P['runs_with_contact'] <= B['runs_with_contact']
      and P['loop_s_median'] is not None and B['loop_s_median'] is not None and P['loop_s_median'] - B['loop_s_median'] <= 2.)
out['pass_rule'] = dict(r1=r1, r1_not_worse_few_events=r1_few, enough_events_in_B=enough, r2=r2, r3=r3)
out['verdict'] = ('PASS' if r1 and r2 and r3 and enough else
                  'NOT ENOUGH EVENTS (opt-in at most)' if (r1_few and r2 and r3 and not enough) else 'FAIL')
out['per_seed'] = res
json.dump(out, open(OUT, 'w'), indent=1, default=str)
print(json.dumps({k: out[k] for k in out if k != 'per_seed'}, indent=1, default=str))
