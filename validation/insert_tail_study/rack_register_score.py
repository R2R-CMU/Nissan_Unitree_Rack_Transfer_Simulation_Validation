"""Scoring for rack_register_study.py output (NOTES 39bn, amendments A and B). Offline; reads JSON lines only.

Re-applies the refusal rules R1 to R5 from the stored per-frame statistics (rms, share, sigma), the stored
alias scores and the stored pooled best, so that thresholds can be selected on dev and frozen before test.
Seed ambiguity (R5, second clause) needs the scores of the other coarse modes, which are not stored; it is kept
as stored (a priori m_alias 0.05) and this is disclosed in the report.

Usage: rack_register_score.py --dev GLOB --test GLOB [--select] [--out FILE.json]
"""
import argparse
import glob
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
REFUSE_FIRST = ('too_few_points', 'no_converge')


def load(globs):
    recs = []
    for g in globs:
        for f in sorted(glob.glob(g)):
            for line in open(f):
                recs.append(json.loads(line))
    return recs


def decide(rec, th):
    """Accept or refuse one record under thresholds th. Returns (ok, x_m, y_m, yaw_rad, reason)."""
    if rec['reason'] in REFUSE_FIRST:
        return False, None, None, None, rec['reason']
    if rec['reason'] == 'seed_ambiguous':      # frame data not computed; refusal kept as stored (a priori m_alias)
        return False, None, None, None, 'seed_ambiguous'
    best = rec.get('best')
    if best is None:
        return False, None, None, None, 'no_best'
    for a in rec.get('alias', []):
        if a.get('S') is not None and a.get('distinct') and a['S'] >= best['S'] - th['m_alias']:
            return False, None, None, None, 'pitch_ambiguous'
    acc = []
    for f in rec.get('frame_recs', []):
        if f.get('rms') is None:
            continue
        ok = True
        if f['rms'] > th['r_max_m']:
            ok = False
        elif f['share'] < th['f_min']:
            ok = False
        elif f['sig'][0] > th['sig_x_max_m'] or f['sig'][1] > th['sig_y_max_m'] or math.degrees(f['sig'][2]) > th['sig_yaw_max_deg']:
            ok = False
        if ok:
            acc.append(f)
    if len(acc) < 2:
        return False, None, None, None, 'too_few_frames'
    X = np.array([[f['x'], f['y'], f['yaw']] for f in acc])
    med = np.median(X, axis=0)
    if np.max(np.abs(X[:, :2] - med[:2])) > th['d_xy_m'] or np.max(np.abs(X[:, 2] - med[2])) > math.radians(th['d_yaw_deg']):
        return False, None, None, None, 'frames_disagree'
    return True, float(med[0]), float(med[1]), float(med[2]), 'fused'


def errors(rec, est):
    tx, ty, tyaw = rec['truth']['x'], rec['truth']['y'], rec['truth']['yaw']
    ex = (est[0] - tx) * 1000.
    ey = (est[1] - ty) * 1000.
    d = math.atan2(math.sin(est[2] - tyaw), math.cos(est[2] - tyaw))
    eyaw = math.degrees(d)
    return ex, ey, eyaw, ey + 500. * math.radians(eyaw)


def summarise(recs, th):
    n = len(recs)
    acc, refusals = [], defaultdict(int)
    per_cell = defaultdict(list)
    for r in recs:
        ok, x, y, yaw, why = decide(r, th)
        if not ok:
            refusals[why] += 1
            per_cell[(r['posture'], r['stand'], r['cell'], r.get('opening'))].append(None)
            continue
        ex, ey, eyaw, ep = errors(r, (x, y, yaw))
        acc.append((ex, ey, eyaw, ep, r))
        per_cell[(r['posture'], r['stand'], r['cell'], r.get('opening'))].append((ex, ey, eyaw, ep))
    out = dict(n=n, accepted=len(acc), refusal_rate=1. - len(acc) / max(n, 1), refusals=dict(refusals))
    if acc:
        E = np.array([[a[0], a[1], a[2], a[3]] for a in acc])
        A = np.abs(E)
        for k, name in enumerate(('x_mm', 'y_mm', 'yaw_deg', 'e_part_mm')):
            col = A[:, k] if k < 3 else np.abs(E[:, 3])
            out[name] = dict(median=float(np.median(col)), p95=float(np.percentile(col, 95)), max=float(np.max(col)))
        out['false_accept_A'] = int(np.sum((A[:, 0] > 5) | (A[:, 1] > 5) | (A[:, 2] > 0.5)))
        out['false_accept_B'] = int(np.sum((A[:, 0] > 10) | (A[:, 1] > 10) | (A[:, 2] > 1.0)))
        out['wrong_column'] = int(np.sum(A[:, 1] > 70.5))
    cells = {}
    for key, vals in per_cell.items():
        draws = len(vals)
        got = [v for v in vals if v is not None]
        if not got:
            cells[str(key)] = dict(refusal=1.0, need_met=False)
            continue
        G = np.abs(np.array(got))
        p95 = lambda c: float(np.percentile(G[:, c], 95))
        refusal = 1. - len(got) / draws
        need = (p95(1) <= 4.6) and (p95(2) <= 0.53) and (p95(3) <= 4.6) and refusal <= 0.5
        cells[str(key)] = dict(refusal=refusal, p95_y=p95(1), p95_yaw=p95(2), p95_epart=p95(3), need_met=bool(need))
    out['cells'] = cells
    return out


def dev_score(dev, th):
    """Admissibility (amendment B): no false accept over 10 mm or 1 deg; at most 2 percent over 5 mm or 0.5 deg."""
    s = summarise(dev, th)
    if s['accepted'] == 0:
        return False, s
    ok = s['false_accept_B'] == 0 and s['false_accept_A'] <= 0.02 * s['accepted']
    return ok, s


def select(dev):
    keys = list(GRID)
    best = None
    for vals in itertools.product(*[GRID[k] for k in keys]):
        th = dict(zip(keys, vals))
        ok, s = dev_score(dev, th)
        if not ok:
            continue
        apri = sum(1 for k in keys if th[k] == A_PRIORI[k])
        cand = (s['refusal_rate'], -apri, th['r_max_m'], th)
        if best is None or cand[:3] < best[:3]:
            best = cand
    return None if best is None else best[3]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--dev', action='append', default=[])
    ap.add_argument('--test', action='append', default=[])
    ap.add_argument('--select', action='store_true')
    ap.add_argument('--out', default='')
    args = ap.parse_args()
    res = {}
    dev = load(args.dev) if args.dev else []
    test = load(args.test) if args.test else []
    th = dict(A_PRIORI)
    if args.select and dev:
        chosen = select(dev)
        res['chosen_on_dev'] = chosen
        if chosen is not None:
            th = chosen
    res['thresholds_used'] = th
    if dev:
        res['dev_a_priori'] = summarise(dev, A_PRIORI)
        res['dev_used'] = summarise(dev, th)
    if test:
        res['test_used'] = summarise(test, th)
        res['test_a_priori'] = summarise(test, A_PRIORI)
    txt = json.dumps(res, indent=1, sort_keys=True, default=float)
    if args.out:
        open(args.out, 'w').write(txt)
    print(txt[:4000])


if __name__ == '__main__':
    main()
