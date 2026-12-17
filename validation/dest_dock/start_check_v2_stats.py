"""Start-check v2 held-out analysis, as pre-registered in validation/dest_dock/start_check_v2_plan.md (e237226d).
Usage: v2_stats.py <runs_dir> <out_json> [--with-r2]. Primary: a run with no result.json counts as a failure (reason read from its
log tail). With --with-r2 (sensitivity), a second attempt '<arm>_s<seed>_r2' (longer timeout, identical command) replaces a first
attempt that has no result; a first attempt with a result is never replaced. p95 is nearest-rank."""
import json, math, statistics, sys, collections
from pathlib import Path
from scipy.stats import binomtest

R = Path(sys.argv[1]); USE_R2 = len(sys.argv) > 3 and sys.argv[3] == '--with-r2'; seeds = range(3220, 3300); arms = ['S0', 'SB', 'V2']

def wilson(k, n, z=1.96):
    if not n: return None
    p = k / n; d = 1 + z * z / n; c = (p + z * z / (2 * n)) / d
    h = z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / d
    return [round(c - h, 3), round(c + h, 3)]

def p95(x):
    x = sorted(x); return x[min(len(x) - 1, math.ceil(.95 * len(x)) - 1)] if x else None

def load(a, s):
    first = R / f'{a}_s{s}'; second = R / f'{a}_s{s}_r2'
    rec = dict(attempt1='result' if (first / 'result.json').exists() else 'no result (wall-clock timeout or crash)')
    d = None
    if (first / 'result.json').exists():
        d = json.loads((first / 'result.json').read_text())
    elif USE_R2 and (second / 'result.json').exists():
        d = json.loads((second / 'result.json').read_text()); rec['attempt2'] = 'result'
    if d is None:
        lg = R / f'{a}_s{s}.log'; tail = lg.read_text(errors='replace').strip().splitlines()[-1:] if lg.exists() else []
        rec.update(ok=False, truth_ok=False, reason='no result (' + ('second attempt also none; ' if USE_R2 else '') + 'first-attempt log tail: ' + (tail[0][:120] if tail else 'empty') + '); falls/contacts unobservable', t=None, sc=False, falls=0, contact=0, trace=None, v2=None)
        return rec
    reason = d.get('controller_reason') or ''
    rec.update(ok=d.get('full_loop_s') is not None, t=d.get('full_loop_s'), reason=reason,
               sc=reason.startswith('start check'), falls=int(bool(d.get('falls_total')) or any('fall' in m for m in (d.get('fail_marks') or []))),
               contact=len(d.get('rack_contact_bodies') or []) + sum((l.get('invalid_contact_ms') or 0) + (l.get('rack_contact_ms') or 0) for l in d['legs'].values()), trace=d.get('trace_sha256'), v2=d.get('start_check_v2'),
               truth_ok=d.get('full_loop_s') is not None and all(v['success'] for v in d['legs'].values()))
    return rec

res = {a: {s: load(a, s) for s in seeds} for a in arms}
out = dict(analysis='sensitivity: second attempts substituted for first-attempt timeouts' if USE_R2 else 'primary (pre-registered): a run with no result counts as a failure', plan='validation/dest_dock/start_check_v2_plan.md', code='e237226d', seeds='3220-3299', arms={}, pairs={})
for a in arms:
    r = list(res[a].values()); k = sum(x['ok'] for x in r); n = len(r); t = [x['t'] for x in r if x['ok']]
    reasons = collections.Counter(x['reason'] for x in r if not x['ok'])
    out['arms'][a] = dict(n=n, full_loops=k, wilson95=wilson(k, n), loop_s_median=statistics.median(t) if t else None,
                          loop_s_p95=p95(t), start_check_failures=sum(x['sc'] and not x['ok'] for x in r),
                          runs_with_fall=sum(x['falls'] for x in r), runs_with_rack_contact=sum(x['contact'] > 0 for x in r),
                          failures=dict(reasons), no_result_first_attempt=[s for s in seeds if res[a][s]['attempt1'] != 'result'])
for x, y in (('SB', 'V2'), ('S0', 'SB')):
    b = sum(res[x][s]['ok'] and not res[y][s]['ok'] for s in seeds)
    c = sum(res[y][s]['ok'] and not res[x][s]['ok'] for s in seeds)
    same = sum(res[x][s]['trace'] is not None and res[x][s]['trace'] == res[y][s]['trace'] for s in seeds)
    out['pairs'][f'{x}_vs_{y}'] = dict(discordant=dict(**{f'{x}_only': b, f'{y}_only': c}),
                                       mcnemar_exact_p=binomtest(min(b, c), b + c, .5).pvalue if b + c else 1.0,
                                       identical_traces=same)
v2 = [res['V2'][s] for s in seeds]
out['v2_paths'] = dict(arbitration_verdicts=dict(collections.Counter(c['verdict'] for x in v2 for c in (x['v2'] or []) if 'verdict' in c)),
                       fallback_used_runs=sum(any((c.get('depth_fits', 9) < 3 and c.get('tag_frames', 0) >= 3) for c in (x['v2'] or []) if 'depth_fits' in c) for x in v2),
                       fallback_needed_runs=sum(any((c.get('depth_fits', 9) < 3) for c in (x['v2'] or []) if 'depth_fits' in c) for x in v2),
                       depth_fit_count_hist=dict(collections.Counter(c['depth_fits'] for x in v2 for c in (x['v2'] or []) if 'depth_fits' in c)))
A, B = out['arms']['V2'], out['arms']['SB']; p = out['pairs']['SB_vs_V2']
med_ok = (A['loop_s_median'] is not None and B['loop_s_median'] is not None and A['loop_s_median'] - B['loop_s_median'] <= 2.0)
out['pass_rule'] = dict(
    c1_more_loops_and_p_lt_05=bool(A['full_loops'] > B['full_loops'] and p['mcnemar_exact_p'] < .05),
    c2_start_check_failures_halved=bool(A['start_check_failures'] <= B['start_check_failures'] / 2),
    c3_no_regression=bool(A['runs_with_fall'] <= B['runs_with_fall'] and A['runs_with_rack_contact'] <= B['runs_with_rack_contact'] and med_ok))
out['pass_rule']['PASS'] = all(out['pass_rule'].values())
# Not pre-registered (added after results, on advisor review): the pre-registered outcome full_loop_s is the controller's own
# 'mission done' time. Audit it against the evaluator's truth-checked legs (dock error within TOL_XY/TOL_YAW, no fall/contact).
ta = {a: sum(res[a][s]['truth_ok'] for s in seeds) for a in arms}
fa = {a: [s for s in seeds if res[a][s]['ok'] and not res[a][s]['truth_ok']] for a in arms}
tb = sum(res['SB'][s]['truth_ok'] and not res['V2'][s]['truth_ok'] for s in seeds)
tc = sum(res['V2'][s]['truth_ok'] and not res['SB'][s]['truth_ok'] for s in seeds)
out['truth_audit_not_preregistered'] = dict(truth_checked_full_loops=ta, controller_accepted_but_truth_failed=fa,
    SB_vs_V2_discordant=dict(SB_only=tb, V2_only=tc), mcnemar_exact_p=binomtest(min(tb, tc), tb + tc, .5).pvalue if tb + tc else 1.0,
    wilson95={a: wilson(ta[a], 80) for a in arms})
out['falls_definition_note'] = ('Changed after first look at results: a run counts as a fall if falls_total>0 OR a fail_mark contains "fall"; '
    'falls_total alone missed controller-detected sensor-tilt falls (SB/V2 seed 3232). Stricter; verdict unchanged.')
out['per_seed'] = {a: {s: {k: v for k, v in res[a][s].items() if k not in ('v2',)} for s in seeds} for a in arms}
json.dump(out, open(sys.argv[2], 'w'), indent=1, default=str)
print(json.dumps({k: out[k] for k in ('arms', 'pairs', 'v2_paths', 'pass_rule', 'truth_audit_not_preregistered')}, indent=1, default=str))
