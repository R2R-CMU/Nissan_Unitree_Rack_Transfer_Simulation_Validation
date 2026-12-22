"""Aggregate the evaluator records of one calibration batch (cal_<shift>_eval.json, 39bs review M1).

Development; offline; reads JSON only. Requires every shift of the range (default 0-49): a missing shift is an error,
not a dropped row. Reports ok/N, attempts, failure reasons, and percentiles over the ACCEPTED calibrations only (each
labelled 'accepted only, n='), for all shifts and without the development shifts (default 0 and 7).

Usage: head_cal_aggregate.py STORE [--shifts 0-49] [--exclude 0,7] [--out FILE.json]
"""
import argparse
import json
import sys
from pathlib import Path

import numpy as np

REPO = Path(__file__).resolve().parents[2]
if str(REPO) not in sys.path:
    sys.path.insert(0, str(REPO))
from trimstack import head_calibration as hc  # noqa: E402  (the current estimator hash only; no calibration runs)

METRICS = (
    ('rot_deg', lambda e: e['truth']['rot_deg']),
    ('trans_mm', lambda e: e['truth']['trans_mm']),
    ('point_0.6m_axis_mm', lambda e: e['truth']['point']['axis_0.6m_mm']),
    ('point_1.2m_axis_mm', lambda e: e['truth']['point']['axis_1.2m_mm']),
    ('hand_point_median_mm', lambda e: e['hand_relative']['median_mm']),
    ('hand_point_p95_mm', lambda e: e['hand_relative']['p95_mm']),
    ('qa_median_mm', lambda e: e['qa']['median_mm']),
    ('qa_max_mm', lambda e: e['qa']['max_mm']),
    ('time_s', lambda e: e['time_s']),
)


def failure_reason(ev):
    """The reason of the last attempt (refused attempts log their reason; a fit that did not pass QA has none)."""
    if ev.get('_forced_reason'):
        return ev['_forced_reason']
    last = ev['log'][-1] if ev.get('log') else {}
    if last.get('reason'):
        return last['reason']
    if last.get('converged') is False:
        return 'not_converged'
    return 'qa_failed'


def summarise(evals):
    acc = [e for e in evals if e['ok']]
    fails = {}
    for e in evals:
        if not e['ok']:
            fails[failure_reason(e)] = fails.get(failure_reason(e), 0) + 1
    out = dict(n_shifts=len(evals), ok=len(acc), attempts=dict(
        mean=float(np.mean([e['attempts_used'] for e in evals])) if evals else None,
        counts={str(k): sum(1 for e in evals if e['attempts_used'] == k) for k in sorted({e['attempts_used'] for e in evals})}),
        failure_reasons=fails, percentiles={})
    for name, f in METRICS:
        vals = np.array([f(e) for e in acc], float) if acc else np.array([])
        if vals.size:
            out['percentiles'][name] = dict(label='accepted only, n=%d' % vals.size,
                                            p50=float(np.percentile(vals, 50)), p95=float(np.percentile(vals, 95)),
                                            max=float(np.max(vals)))
        else:
            out['percentiles'][name] = dict(label='accepted only, n=0', p50=None, p95=None, max=None)
    return out


def load_evals(store, shifts):
    model_sha = None
    mp = Path(store) / 'batch_manifest.json'
    if mp.exists():
        model_sha = json.loads(mp.read_text()).get('model_sha256')  # noqa: C901
    """Every shift of the range must have its evaluator record, written by the current estimator (a record of another
    estimator stops the aggregation). An ok record without its policy record is not accepted (crash between the two
    writes; labelled policy_record_missing)."""
    evals = []
    missing = []
    for s in shifts:
        p = Path(store) / ('cal_%d_eval.json' % s)
        if not p.exists():
            missing.append(s)
            continue
        ev = json.loads(p.read_text())
        if ev.get('estimator_sha256') != hc.ESTIMATOR_SHA256 or ev.get('shift') != s:
            raise SystemExit('shift %d: evaluator record is not from this estimator or shift' % s)
        pol = Path(store) / ('cal_%d.json' % s)
        if ev.get('ok'):
            rec = json.loads(pol.read_text()) if pol.exists() else None
            if (rec is None or rec.get('schema') != hc.SCHEMA or rec.get('estimator_sha256') != hc.ESTIMATOR_SHA256
                    or rec.get('model_sha256') != model_sha or (rec.get('qa') or {}).get('passed') is not True):
                ev['ok'] = False
                ev['_forced_reason'] = 'policy_record_missing' if rec is None else 'policy_record_refused'
        elif pol.exists():
            ev['_forced_reason'] = 'failed_with_policy_record'
        evals.append(ev)
    if missing:
        raise SystemExit('missing evaluator records for shifts: %s (the batch is not complete)' % missing)
    return evals


def aggregate(evals, exclude=(0, 7)):
    """All shifts, and the same without the development shifts in exclude."""
    return dict(all=summarise(evals),
                without_excluded=dict(excluded=sorted(exclude), **summarise([e for e in evals if e['shift'] not in exclude])))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('store')
    ap.add_argument('--shifts', default='0-49')
    ap.add_argument('--exclude', default='0,7')
    ap.add_argument('--out', default='')
    args = ap.parse_args()
    a, b = [int(v) for v in args.shifts.split('-')]
    exclude = tuple(int(v) for v in args.exclude.split(',') if v)
    res = aggregate(load_evals(args.store, range(a, b + 1)), exclude)
    txt = json.dumps(res, indent=1, sort_keys=True, default=float)
    if args.out:
        Path(args.out).write_text(txt + '\n')
    print(txt)


if __name__ == '__main__':
    main()
