"""Scores the paired TRIM_DEST_RAMP_EARLY runs (NOTES 39ap). Reads the run files only; evaluation side (truth) is used for
secondaries only, never by the policy. Writes a sanitized JSON (run ids and numbers; no paths).

Usage: python -B validation/insert_tail_study/dock_ramp_early_pair_score.py --store STORE --out SANITIZED.json
  STORE: the pair store; runs are ctl-s<seed> and trt-s<seed> for seeds 9601-9620, each with its <id>.env sidecar.
"""
import argparse, bisect, json, math
from pathlib import Path

import numpy as np

SEEDS = list(range(9601, 9621))


def load_out(path):
    line = Path(path).read_text().splitlines()
    text = ' '.join(line).strip()
    body = text[text.index('{'):] if '{' in text else '{}'
    return json.loads(body)


def score_run(store, rid, need_sidecar=True):
    d = Path(store) / rid
    if need_sidecar and not (Path(store) / (rid + '.env')).exists():
        return {'run': rid, 'error': 'no sidecar'}
    if not d.is_dir():
        return {'run': rid, 'error': 'no run folder'}
    out = load_out(Path(store) / (rid + '.out')) if (Path(store) / (rid + '.out')).exists() else {}
    # no phase file: the run ended before the carry (a pick stop); recorded as not dock-ready, never as missing data
    phases = json.loads((d / 'phase_truth.json').read_text()) if (d / 'phase_truth.json').exists() else []
    dock = [r for r in phases if r['label'] == 'dock_ready']
    # 39at layout: the dest, retry and tick logs are per run, beside the run folder ('<id>.<name>' in the store root)
    rl = Path(store) / (rid + '.dest_log.json.retry.json')
    tl = Path(store) / (rid + '.tick_log.json')
    retry = json.loads(rl.read_text())['retry'] if rl.exists() else []
    tlog = json.loads(tl.read_text())['rows'] if tl.exists() else []
    tt = np.load(d / 'tick_truth.npz')['rows'] if (d / 'tick_truth.npz').exists() else None
    brake = [float(r[0]) for r in tlog if len(r) > 2 and r[2] == 'SONIC brake and settle']
    t_brake = brake[0] if brake else None
    ev = lambda name: [float(e['t']) for e in retry if e.get('event') == name and 't' in e]
    early_start, early_done = ev('early ramp start'), ev('early ramp done')
    inhold_start = ev('ramp start')
    brake_first = bool(inhold_start and (not early_start or (t_brake is not None and early_start[0] > t_brake)))

    def truth_y(t):
        if tt is None or t is None or len(tt) == 0:
            return None
        i = int(np.argmin(np.abs(tt[:, 0] - t)))
        return float(tt[i, 2])
    t_dock = float(dock[0]['t']) if dock else None
    rec = {'run': rid,
           'dock_ready': bool(dock),
           't_dock_s': round(t_dock, 3) if t_dock is not None else None,
           'carry_reached': (d / 'phase_truth.json').exists(),
           'passed_transfer': bool(out.get('passed_transfer', False)),
           'stop': out.get('stop', ''),
           'retries': sum(1 for e in retry if e.get('event') == 'retry start'),
           'early_ramp_started': bool(early_start), 'early_ramp_done': bool(early_done),
           'early_ramp_overrun': any(e.get('event') == 'early ramp overrun' for e in retry),
           'brake_t_s': round(t_brake, 3) if t_brake is not None else None,
           'brake_first': brake_first,
           'truth_y_brake_m': truth_y(t_brake), 'truth_y_dock_m': truth_y(t_dock),
           'place_begin_record': (d / 'place_begin_policy.json').exists(),
           'window_refusal': 'window lost before placement' in out.get('stop', ''),
           }
    if early_start and early_done and tt is not None:
        a, b = early_start[0], early_done[0]
        mask = (tt[:, 0] >= a) & (tt[:, 0] <= b)
        ys = tt[mask, 2]
        rec['truth_y_ramp_span_m'] = round(float(ys.max() - ys.min()), 4) if len(ys) else None
    return rec


def mcnemar_exact(b, c):
    """Two-sided exact McNemar p-value on discordant counts b and c (binomial, p = 0.5)."""
    n = b + c
    if n == 0:
        return 1.0
    k = min(b, c)
    p = sum(math.comb(n, i) for i in range(0, k + 1)) / 2 ** n * 2
    return min(1.0, p)


def clopper_pearson(k, n, alpha=0.05):
    if n == 0:
        return (None, None)
    from scipy.stats import beta
    lo = 0.0 if k == 0 else beta.ppf(alpha / 2, k, n - k + 1)
    hi = 1.0 if k == n else beta.ppf(1 - alpha / 2, k + 1, n - k)
    return (round(float(lo), 4), round(float(hi), 4))


def summarise(rows):
    by = {r['run']: r for r in rows}
    pairs = []
    for s in SEEDS:
        c, t = by.get('ctl-s%d' % s), by.get('trt-s%d' % s)
        if c and t and 'error' not in c and 'error' not in t:
            pairs.append((s, c, t))
    b = sum(1 for _, c, t in pairs if c['dock_ready'] and not t['dock_ready'])
    cc = sum(1 for _, c, t in pairs if t['dock_ready'] and not c['dock_ready'])
    both = sum(1 for _, c, t in pairs if c['dock_ready'] and t['dock_ready'])
    neither = sum(1 for _, c, t in pairs if not c['dock_ready'] and not t['dock_ready'])
    dt = [t['t_dock_s'] - c['t_dock_s'] for _, c, t in pairs if c['t_dock_s'] is not None and t['t_dock_s'] is not None]
    brake_first_rows = [s for s, c, t in pairs if c['brake_first'] or t['brake_first']]
    return {
        'pairs': len(pairs),
        'primary_dock_ready': {'ctl': sum(c['dock_ready'] for _, c, _ in pairs), 'trt': sum(t['dock_ready'] for _, _, t in pairs),
                               'both': both, 'neither': neither, 'ctl_only': b, 'trt_only': cc,
                               'mcnemar_exact_two_sided_p': round(mcnemar_exact(cc, b), 4),
                               'discordant_split_trt_only_share_ci95': clopper_pearson(cc, b + cc)},
        'secondary': {'t_dock_diff_trt_minus_ctl_s_median': round(float(np.median(dt)), 3) if dt else None,
                      'n_t_dock_pairs': len(dt),
                      'early_ramp_started_trt': sum(t['early_ramp_started'] for _, _, t in pairs),
                      'early_ramp_overrun_trt': sum(t['early_ramp_overrun'] for _, _, t in pairs),
                      'place_begin_records_trt': sum(t['place_begin_record'] for _, _, t in pairs),
                      'place_begin_refusals_trt': sum(t['window_refusal'] for _, _, t in pairs),
                      'retries_ctl_total': sum(c['retries'] for _, c, _ in pairs),
                      'retries_trt_total': sum(t['retries'] for _, _, t in pairs),
                      'passed_transfer_ctl': sum(c['passed_transfer'] for _, c, _ in pairs),
                      'passed_transfer_trt': sum(t['passed_transfer'] for _, _, t in pairs)},
        'brake_first_seeds': brake_first_rows,
    }


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--store', required=True)
    ap.add_argument('--out', required=True)
    ap.add_argument('--ids', nargs='*', help='optional explicit run ids (testing on a store without sidecars)')
    a = ap.parse_args()
    ids = a.ids or ['%s-s%d' % (arm, s) for s in SEEDS for arm in ('ctl', 'trt')]
    rows = [score_run(a.store, rid, need_sidecar=a.ids is None) for rid in ids]
    summary = summarise(rows)
    Path(a.out).write_text(json.dumps({'summary': summary, 'runs': rows}, indent=1, sort_keys=True))
    print(json.dumps(summary, indent=1, sort_keys=True))


if __name__ == '__main__':
    main()
