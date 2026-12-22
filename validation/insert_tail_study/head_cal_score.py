"""Offline scorer for head_cal_study.py output (NOTES 39bp task C). Reads JSON lines only.

The refusal rules are re-applied from the stored statistics in the same order as trimstack/rack_register.py:
no_converge (best), no_match (absolute score floor), pitch_ambiguous (alias scores), seed_ambiguous (other coarse
modes), per-frame R1 to R3 (with convergence), frame count, frame disagreement. Thresholds are the candidate set
of 39bp task C (the 39bn grid, unchanged) and are chosen on dev only by the criterion of 39bp task C, then frozen;
the test split is scored once with the chosen set and once with the a priori set (both labelled).

Usage: head_cal_score.py --dev DEV.jsonl --test TEST.jsonl [--out FILE.json]
"""
import argparse
import itertools
import json
import math
from collections import defaultdict

import numpy as np

A_PRIORI = dict(r_max_m=0.003, f_min=0.5, sig_x_max_m=0.005, sig_y_max_m=0.0025, sig_yaw_max_deg=0.2,
                d_xy_m=0.003, d_yaw_deg=0.3, m_alias=0.05)
GRID = dict(r_max_m=[0.002, 0.003, 0.004, 0.006], f_min=[0.3, 0.4, 0.5], sig_x_max_m=[0.003, 0.005, 0.010],
            sig_y_max_m=[0.0015, 0.0025, 0.005], sig_yaw_max_deg=[0.2, 0.4, 0.8], d_xy_m=[0.003, 0.006],
            d_yaw_deg=[0.3, 0.6], m_alias=[0.02, 0.05, 0.10])
S_FLOOR = 0.10                 # 39bp amendment 2
WRONG_COLUMN_MM = 70.5
NEED = dict(y=4.6, yaw=0.53, epart=4.6, refusal=0.5)
MIN_ACCEPT_SHARE = 0.5            # criterion C (39bp): at least half of the dev estimates must be accepted


def load(path):
    return [json.loads(l) for l in open(path)]


def decide(rec, th):
    """Re-apply the module's refusal rules to one record. Returns (ok, x, y, yaw, reason)."""
    no = (False, None, None, None)
    if str(rec.get('reason', '')).startswith('no_calibration') or rec.get('reason') == 'too_few_points':
        return no + (rec['reason'],)
    best = rec.get('best')
    if best is None or not best.get('converged', False):
        return no + ('no_converge',)
    if best['S'] < S_FLOOR:
        return no + ('no_match',)
    for a in rec.get('alias', []):
        if a.get('S') is not None and a.get('distinct') and a['S'] >= best['S'] - th['m_alias']:
            return no + ('pitch_ambiguous',)
    for S in rec.get('seed_S', []):
        if S >= best['S'] - th['m_alias']:
            return no + ('seed_ambiguous',)
    acc = []
    for f in rec.get('frame_recs', []):
        if not f.get('converged', False) or f.get('rms') is None:
            continue
        if f['rms'] > th['r_max_m'] or f['share'] < th['f_min']:
            continue
        sig = f['sig']
        if sig[0] > th['sig_x_max_m'] or sig[1] > th['sig_y_max_m'] or math.degrees(sig[2]) > th['sig_yaw_max_deg']:
            continue
        acc.append(f)
    need = rec.get('min_frames', 2)
    if len(acc) < need:
        return no + ('too_few_frames',)
    X = np.array([[f['x'], f['y'], f['yaw']] for f in acc])
    med = np.median(X, axis=0)
    if np.max(np.abs(X[:, :2] - med[:2])) > th['d_xy_m'] or np.max(np.abs(X[:, 2] - med[2])) > math.radians(th['d_yaw_deg']):
        return no + ('frames_disagree',)
    return True, float(med[0]), float(med[1]), float(med[2]), 'fused'


def errors(rec, x, y, yaw):
    t = rec['truth']
    ex = (x - t['x']) * 1000.
    ey = (y - t['y']) * 1000.
    eyaw = math.degrees(math.atan2(math.sin(yaw - t['yaw']), math.cos(yaw - t['yaw'])))
    return ex, ey, eyaw, ey + 500. * math.radians(eyaw)


def summarise(recs, th, group=('stand',)):
    """Per-record decisions and summaries (overall, per group key)."""
    rows = []
    for r in recs:
        ok, x, y, yaw, why = decide(r, th)
        if ok:
            ex, ey, eyaw, ep = errors(r, x, y, yaw)
            rows.append(dict(rec=r, ok=True, ex=ex, ey=ey, eyaw=eyaw, ep=ep, why=why))
        else:
            rows.append(dict(rec=r, ok=False, why=why))
    return rows


def is_no_cal(r):
    return str(r['why']).startswith('no_calibration')


def stats_of(rows):
    """Statistics over all rows. Failed or not-run calibrations ('no_calibration', 39bs review B2) are counted in
    n_jobs and in the refusal rate with them; the refusal rate without them is reported beside it, not instead."""
    n_all = len(rows)
    n_no = sum(1 for r in rows if is_no_cal(r))
    evald = [r for r in rows if not is_no_cal(r)]
    acc = [r for r in rows if r['ok']]
    refusals = defaultdict(int)
    for r in rows:
        if not r['ok']:
            refusals[r['why']] += 1
    out = dict(n_jobs=n_all, n_no_calibration=n_no, n_evaluated=len(evald), accepted=len(acc),
               refusal_rate=1. - len(acc) / max(n_all, 1),
               refusal_rate_evaluated_only=1. - len(acc) / max(len(evald), 1), refusals=dict(refusals))
    if acc:
        A = np.abs(np.array([[a['ex'], a['ey'], a['eyaw'], a['ep']] for a in acc]))
        for k, name in enumerate(('x_mm', 'y_mm', 'yaw_deg', 'e_part_mm')):
            col = A[:, k]
            out[name] = dict(p50=float(np.median(col)), p95=float(np.percentile(col, 95)), max=float(np.max(col)),
                             n=len(col))
        sg = np.array([a['ep'] for a in acc])
        out['e_part_signed_mm'] = dict(p5=float(np.percentile(sg, 5)), p50=float(np.median(sg)),
                                       p95=float(np.percentile(sg, 95)), n=len(sg))
        t = np.array([a['rec'].get('time_s') or np.nan for a in acc], float)
        if np.isfinite(t).any():
            out['time_s'] = dict(p50=float(np.nanmedian(t)), p95=float(np.nanpercentile(t, 95)),
                                 n=int(np.isfinite(t).sum()))
        out['false_accept_A'] = int(np.sum((A[:, 0] > 5) | (A[:, 1] > 5) | (A[:, 2] > 0.5)))
        out['false_accept_B'] = int(np.sum((A[:, 0] > 10) | (A[:, 1] > 10) | (A[:, 2] > 1.0)))
        out['wrong_column'] = int(np.sum(A[:, 1] > WRONG_COLUMN_MM))
    return out


def by_key(rows, keyf):
    g = defaultdict(list)
    for r in rows:
        g[keyf(r['rec'])].append(r)
    return {k: stats_of(v) for k, v in sorted(g.items(), key=lambda kv: str(kv[0]))}


def need_per_group(rows, keyf):
    """Need per cell (39bs review B2). The denominator is every job of the cell (failed and not-run calibrations are
    refusals). 'met' is True or False only when no job of the cell lacks a calibration; otherwise it is None, and the
    full-denominator verdict is given as met_full_denominator. A cell is never met on the reduced denominator alone."""
    groups = defaultdict(list)
    for r in rows:
        groups[keyf(r['rec'])].append(r)
    out = {}
    for k in sorted(groups, key=str):
        v = groups[k]
        st = stats_of(v)
        acc = [r for r in v if r['ok']]
        n_shifts = len({r['rec']['shift'] for r in v})
        base = dict(n_jobs=st['n_jobs'], n_no_calibration=st['n_no_calibration'], n_shifts=n_shifts,
                    accepted=st['accepted'], refusal_rate=st['refusal_rate'],
                    refusal_rate_evaluated_only=st['refusal_rate_evaluated_only'])
        if not acc:
            out[str(k)] = dict(base, met_full_denominator=False, met=False if st['n_no_calibration'] == 0 else None)
            continue
        p95 = lambda vals: float(np.percentile(np.abs(vals), 95))
        y95 = p95([r['ey'] for r in acc])
        yaw95 = p95([r['eyaw'] for r in acc])
        ep95 = p95([r['ep'] for r in acc])
        full = bool(st['refusal_rate'] <= NEED['refusal'] and y95 <= NEED['y'] and yaw95 <= NEED['yaw']
                    and ep95 <= NEED['epart'])
        met = full if st['n_no_calibration'] == 0 else None
        out[str(k)] = dict(base, p95_y_mm=y95, p95_yaw_deg=yaw95, p95_epart_mm=ep95, met_full_denominator=full,
                           met=met, p95_n=len(acc))
    return out


def admissible(rows):
    s = stats_of(rows)            # failed and not-run calibrations count in the accepted share (39bs review B2)
    if s['accepted'] == 0:
        return False, s
    ok = (s.get('false_accept_B', 1) == 0 and s.get('false_accept_A', 1) <= 0.02 * s['accepted']
          and s['accepted'] / max(s['n_jobs'], 1) >= MIN_ACCEPT_SHARE)
    return ok, s


def select(dev, arm_filter):
    """Criterion C (39bp task C): among admissible sets, maximise the accepted count; ties to the a priori set, then
    to the smaller r_max. Returns (chosen or None, count of admissible sets)."""
    keys = list(GRID)
    best = None
    n_adm = 0
    for vals in itertools.product(*[GRID[k] for k in keys]):
        th = dict(zip(keys, vals))
        rows = summarise([r for r in dev if arm_filter(r)], th)
        ok, s = admissible(rows)
        if not ok:
            continue
        n_adm += 1
        apri = sum(1 for k in keys if th[k] == A_PRIORI[k])
        cand = (-s['accepted'], -apri, th['r_max_m'])
        if best is None or cand < best[0]:
            best = (cand, th)
    return (None if best is None else best[1]), n_adm


def job_key(r):
    return (r.get('split'), r.get('posture'), round(float(r['stand']), 6), r.get('cell'), round(float(r['dy_shift']), 6),
            r.get('draw'), r.get('shift'), r.get('opening'))


def check_jobs(rows, split):
    """Job count, duplicates, missing and extra against jobs_for(split) (39bs review B2), per arm."""
    import sys
    from pathlib import Path
    root = Path(__file__).resolve().parents[2]
    if str(root) not in sys.path:
        sys.path.insert(0, str(root))
    from validation.insert_tail_study import head_cal_study as hcs
    expect = defaultdict(int)
    for j in hcs.jobs_for(split):
        expect[(split, j['posture'], round(float(j['stand']), 6), j['cell'], round(float(j['dy_shift']), 6),
                j['draw'], j['shift'], j['opening'])] += 1
    out = {}
    for arm in sorted({r.get('arm') for r in rows} | {'control', 'calibrated'}, key=str):
        got = defaultdict(int)
        for r in rows:
            if r.get('arm') == arm:
                got[job_key(r)] += 1
        out[arm] = dict(n_expected=sum(expect.values()), n_rows=sum(got.values()),
                        duplicates=sum(c - 1 for c in got.values() if c > 1),
                        missing=sum(max(0, expect[k] - got.get(k, 0)) for k in expect),
                        extra=sum(max(0, got[k] - expect.get(k, 0)) for k in got))
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--dev', required=True)
    ap.add_argument('--test', required=True)
    ap.add_argument('--open', default='', help='openings run (split open); reported separately, in no threshold')
    ap.add_argument('--out', default='')
    args = ap.parse_args()
    dev = load(args.dev)
    test = load(args.test)
    opens = load(args.open) if args.open else []
    res = {'no_calibration_counts': {}, 'job_check': {}}
    bad = []
    for name, rows, split in (('dev', dev, 'dev'), ('test', test, 'test'), ('open', opens, 'open')):
        if rows or name in ('dev', 'test') or (name == 'open' and args.open):
            res['job_check'][name] = check_jobs(rows, split)
            for arm, c in res['job_check'][name].items():
                if c['missing'] or c['extra'] or c['duplicates']:
                    bad.append((name, arm, c))
            unfinished = sum(1 for r in rows if str(r.get('reason', '')).startswith(
                ('no_calibration:not_run', 'no_calibration:inconsistent')))
            if unfinished:
                bad.append((name, 'unfinished calibrations', unfinished))
    print(json.dumps(res['job_check'], indent=1, sort_keys=True), flush=True)     # job check first (39bs review B2)
    if bad:
        raise SystemExit('job check failed (missing, extra or duplicate rows); no score is written: %s' % bad)
    for name, rows in (('dev', dev), ('test', test), ('open', opens)):
        cnt = defaultdict(int)
        for r in rows:
            if r.get('arm') == 'calibrated' and str(r.get('reason', '')).startswith('no_calibration'):
                cnt[r['reason']] += 1
        res['no_calibration_counts'][name] = dict(cnt)
    arms = sorted(set(r['arm'] for r in dev if 'arm' in r))
    stand = lambda r: r['stand']
    for arm in arms:
        sel = lambda r, a=arm: r.get('arm') == a
        chosen, n_adm = select(dev, sel)
        th_used = chosen if chosen is not None else dict(A_PRIORI)
        res[arm] = dict(criterion_C_admissible_sets=n_adm, chosen=chosen,
                        dev_a_priori=stats_of(summarise([r for r in dev if sel(r)], A_PRIORI)),
                        dev_chosen=stats_of(summarise([r for r in dev if sel(r)], th_used)))
        tst = [r for r in test if sel(r) and r['split'] == 'test']
        # matched jobs: the control rows of every job whose calibrated run exists (not a no_calibration row)
        cal_keys = {job_key(r) for r in test if r.get('arm') == 'calibrated' and r.get('split') == 'test'
                    and not str(r.get('reason', '')).startswith('no_calibration')}
        ctl_matched = [r for r in test if r.get('arm') == 'control' and r.get('split') == 'test'
                       and job_key(r) in cal_keys]
        res[arm]['control_matched_jobs'] = dict(n=len(ctl_matched), thresholds_source=('dev choice for this arm' if chosen is not None else 'a priori (no admissible set)'), chosen=stats_of(summarise(ctl_matched, th_used)),
                                                a_priori=stats_of(summarise(ctl_matched, A_PRIORI)),
                                                need_cells=need_per_group(summarise(ctl_matched, th_used),
                                                                          lambda r: (r['posture'], r['stand'], r['cell'])))
        res[arm]['test_chosen_by_stand'] = by_key(summarise(tst, th_used), stand)
        res[arm]['test_chosen_total'] = stats_of(summarise(tst, th_used))
        res[arm]['test_a_priori_total'] = stats_of(summarise(tst, A_PRIORI))
        res[arm]['test_a_priori_by_stand'] = by_key(summarise(tst, A_PRIORI), stand)
        res[arm]['need_test_chosen_cells'] = need_per_group(summarise(tst, th_used),
                                                            lambda r: (r['posture'], r['stand'], r['cell']))
        ops = [r for r in opens if sel(r)]
        res[arm]['openings_chosen'] = by_key(summarise(ops, th_used), lambda r: r.get('opening'))
        res[arm]['openings_a_priori'] = by_key(summarise(ops, A_PRIORI), lambda r: r.get('opening'))
        res[arm]['thresholds_used'] = th_used
    txt = json.dumps(res, indent=1, sort_keys=True, default=float)
    if args.out:
        open(args.out, 'w').write(txt)
    print(txt[:6000])


if __name__ == '__main__':
    main()
