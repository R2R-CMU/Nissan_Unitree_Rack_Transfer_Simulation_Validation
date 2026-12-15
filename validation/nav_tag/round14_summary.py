"""Round 14 summary: pre-registered metrics (validation/nav_tag/PLAN_round14.json).

Usage: /home/r2r/nissan-dec-runtime/bin/python -B validation/nav_tag/round14_summary.py RUNDIR OUT.json
RUNDIR holds r14/base, r14/fix (validation 5500-5559 and dev fix runs) and sweep/ (dev baseline 100-119, 170, 171, 195).
Pass rule and failure classes are imported from drift_analysis.py (same pass rule as navigation.leg()).
"""
import glob
import json
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import drift_analysis as da  # noqa: E402


def wilson(k, n, z=1.959964):
    if n == 0:
        return (float('nan'), float('nan'))
    p = k / n
    d = 1 + z * z / n
    c = (p + z * z / (2 * n)) / d
    h = z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / d
    return (round(c - h, 4), round(c + h, 4))


def mcnemar_exact(b, c):
    """Two-sided exact McNemar on discordant counts b (base pass, fix fail) and c (base fail, fix pass)."""
    n = b + c
    if n == 0:
        return 1.0
    k = min(b, c)
    tail = sum(math.comb(n, i) for i in range(0, k + 1)) / 2 ** n
    return min(1.0, 2 * tail)


def load(path):
    if not os.path.exists(path):
        return None
    res = json.load(open(path))
    passed, cls = da.classify(res)
    loop = res.get('full_loop_s')
    falls = sum(int(res['legs'][k].get('falls') or 0) for k in res['legs']) + int(res.get('falls_total') or 0)
    rack = len(res.get('rack_contact_bodies') or []) > 0 or any(
        int(res['legs'][k].get('rack_contact_ms') or 0) > 0 for k in res['legs'])
    return dict(passed=passed, cls=cls, loop=loop, falls=falls, rack=rack)


def pct(vals, q):
    if not vals:
        return None
    v = sorted(vals)
    i = min(len(v) - 1, max(0, math.ceil(q / 100 * len(v)) - 1))
    return round(v[i], 2)


def arm_summary(rows):
    n = len(rows)
    k = sum(r['passed'] for r in rows)
    loops = [r['loop'] for r in rows if r['loop'] is not None]
    classes = {}
    for r in rows:
        if not r['passed']:
            classes[r['cls']] = classes.get(r['cls'], 0) + 1
    return dict(n=n, passed=k, rate=round(k / n, 4) if n else None, wilson95=wilson(k, n),
                median_loop_s=pct(loops, 50), p95_loop_s=pct(loops, 95),
                falls_runs=sum(1 for r in rows if r['falls'] > 0),
                rack_contact_runs=sum(1 for r in rows if r['rack']), failure_classes=classes)


def main():
    run, out = sys.argv[1], sys.argv[2]
    dev_seeds = [170, 171, 195] + list(range(100, 120))
    dev_base = {s: load(f'{run}/sweep/seed_{s}/result.json') for s in dev_seeds}
    dev_fix = {s: load(f'{run}/r14/fix/seed_{s}/result.json') for s in dev_seeds}
    val_seeds = list(range(5500, 5560))
    val_base = {s: load(f'{run}/r14/base/seed_{s}/result.json') for s in val_seeds}
    val_fix = {s: load(f'{run}/r14/fix/seed_{s}/result.json') for s in val_seeds}

    def paired(seeds, a, b):
        ok = [s for s in seeds if a[s] is not None and b[s] is not None]
        bb = sum(1 for s in ok if a[s]['passed'] and not b[s]['passed'])
        cc = sum(1 for s in ok if not a[s]['passed'] and b[s]['passed'])
        return dict(n_paired=len(ok), base_only_pass=bb, fix_only_pass=cc, mcnemar_exact_p=round(mcnemar_exact(bb, cc), 4))

    dev_detail = {str(s): dict(base=None if dev_base[s] is None else (dev_base[s]['cls'] or 'PASS'),
                               fix=None if dev_fix[s] is None else (dev_fix[s]['cls'] or 'PASS'))
                  for s in dev_seeds}
    result = dict(
        note='Sanitized round-14 summary; no traces. Pass rule as in drift_analysis.classify.',
        dev_check=dict(seeds=dev_seeds, base_source='sweep (same code, fit log ON, verified inert)',
                       base=arm_summary([v for v in dev_base.values() if v]),
                       fix=arm_summary([v for v in dev_fix.values() if v]),
                       paired=paired(dev_seeds, dev_base, dev_fix), by_seed=dev_detail),
        validation=dict(seeds=[5500, 5559], base=arm_summary([v for v in val_base.values() if v]),
                        fix=arm_summary([v for v in val_fix.values() if v]),
                        paired=paired(val_seeds, val_base, val_fix)))
    json.dump(result, open(out, 'w'), indent=1)
    open(out, 'a').write('\n')
    print(json.dumps(result, indent=1))


if __name__ == '__main__':
    main()
