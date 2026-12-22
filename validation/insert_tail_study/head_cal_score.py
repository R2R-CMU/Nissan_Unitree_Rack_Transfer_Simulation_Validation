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


def stats_of(rows):
    """Statistics over the rows that are not 'no_calibration' (those are counted separately, see main)."""
    rows = [r for r in rows if not r['why'].startswith('no_calibration')]
    n = len(rows)
    acc = [r for r in rows if r['ok']]
    refusals = defaultdict(int)
    for r in rows:
        if not r['ok']:
            refusals[r['why']] += 1
    out = dict(n=n, accepted=len(acc), refusal_rate=1. - len(acc) / max(n, 1), refusals=dict(refusals))
    if acc:
        A = np.abs(np.array([[a['ex'], a['ey'], a['eyaw'], a['ep']] for a in acc]))
        for k, name in enumerate(('x_mm', 'y_mm', 'yaw_deg', 'e_part_mm')):
            col = A[:, k]
            out[name] = dict(p50=float(np.median(col)), p95=float(np.percentile(col, 95)), max=float(np.max(col)))
        sg = np.array([a['ep'] for a in acc])
        out['e_part_signed_mm'] = dict(p5=float(np.percentile(sg, 5)), p50=float(np.median(sg)),
                                       p95=float(np.percentile(sg, 95)))
        t = np.array([a['rec'].get('time_s') or np.nan for a in acc], float)
        if np.isfinite(t).any():
            out['time_s'] = dict(p50=float(np.nanmedian(t)), p95=float(np.nanpercentile(t, 95)))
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
    g = defaultdict(list)
    for r in rows:
        if not r['why'].startswith('no_calibration'):
            g[keyf(r['rec'])].append(r)
    out = {}
    all_rows = defaultdict(list)
    for r in rows:
        all_rows[keyf(r['rec'])].append(r)
    for k in sorted(all_rows, key=str):
        if k not in g:                      # only uncalibrated runs: reported as not evaluated, not dropped
            out[str(k)] = dict(refusal=None, met=None, n_no_calibration=len(all_rows[k]))
    for k, v in sorted(g.items(), key=lambda kv: str(kv[0])):
        acc = [r for r in v if r['ok']]
        refusal = 1. - len(acc) / max(len(v), 1)
        if not acc:
            out[str(k)] = dict(refusal=refusal, met=False)
            continue
        p95 = lambda vals: float(np.percentile(np.abs(vals), 95))
        y95 = p95([r['ey'] for r in acc])
        yaw95 = p95([r['eyaw'] for r in acc])
        ep95 = p95([r['ep'] for r in acc])
        met = bool(y95 <= NEED['y'] and yaw95 <= NEED['yaw'] and ep95 <= NEED['epart'] and refusal <= NEED['refusal'])
        out[str(k)] = dict(refusal=refusal, p95_y=y95, p95_yaw=yaw95, p95_epart=ep95, met=met)
    return out


def admissible(rows):
    s = stats_of(rows)            # 'no_calibration' rows are excluded here as well
    if s['accepted'] == 0:
        return False, s
    ok = (s.get('false_accept_B', 1) == 0 and s.get('false_accept_A', 1) <= 0.02 * s['accepted']
          and s['accepted'] / max(s['n'], 1) >= MIN_ACCEPT_SHARE)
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
    res = {'no_calibration_counts': {}}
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
