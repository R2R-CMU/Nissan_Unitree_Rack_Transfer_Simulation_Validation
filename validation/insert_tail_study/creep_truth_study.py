"""Brake-settle creep: visual estimate vs truth, and stopping travel vs speed estimators (analysis only, logs only).

Inputs under VIS_RUNS_ROOT (env): per run '<id>.tick_log.json' (TRIM_TICK_LOG) and '<id>.dest_log.json' (TRIM_DEST_LOG) in the
store root, and the run folder '<id>/' with
tick_truth.npz (base pose and velocity every 20 ms, evaluation only), bus.npz (policy sensors, 1 ms; gyro cols 86:89,
pelvis accelerometer cols 89:92). Truth is used only to compare with the policy-side estimates.
The brake window is the first contiguous run of 'SONIC brake and settle' tick rows (later retry episodes are excluded).
Usage: VIS_RUNS_ROOT=<store> python3 creep_truth_study.py > out.json
"""
import json, os, glob
import numpy as np

ROOT = os.environ.get('VIS_RUNS_ROOT', '')   # read lazily by main(); import alone needs no env
GOAL_X = -0.510          # ex = range + GOAL_X (checked on a smoke run)
WIN_EX, WIN_Y, WIN_YAW = 0.05, 0.03, 0.0524
GOAL_Y = 0.065
BRAKE = 'SONIC brake and settle'


def run_logs(run):
    """39at layout: the tick and dest logs are per run, beside the run folder: '<id>.tick_log.json', '<id>.dest_log.json'.
    The truth file stays in the run folder."""
    run = os.path.normpath(run)
    store, rid = os.path.dirname(run), os.path.basename(run)
    return (os.path.join(store, rid + '.tick_log.json'), os.path.join(store, rid + '.dest_log.json'),
            os.path.join(run, 'tick_truth.npz'))


def load(run):
    tl, dl, tt = run_logs(run)
    if not (os.path.exists(tl) and os.path.exists(dl) and os.path.exists(tt)):
        return None
    L = json.load(open(tl))['rows']; D = json.load(open(dl))['rows']
    if not any(r[2] == BRAKE for r in L) or len(D) < 5:
        return None
    T = np.load(tt)['rows']
    return L, D, T


def first_brake_episode(L):
    """Tick rows of the first contiguous brake block (t0 = first, t1 = last)."""
    i0 = next(i for i, r in enumerate(L) if r[2] == BRAKE)
    i1 = i0
    while i1 + 1 < len(L) and L[i1 + 1][2] == BRAKE:
        i1 += 1
    return i0, i1


def run_record(run):
    x = load(run)
    if x is None:
        return None
    L, D, T = x
    i0, i1 = first_brake_episode(L)
    t0, t1 = L[i0][0], L[i1][0]
    pre = [r for r in D if t0 - 0.6 - .01 <= r[0] <= t0 + .01]
    post = [r for r in D if t0 - .11 <= r[0] <= t1 + .6]
    if len(pre) < 4 or len(post) < 6:
        return None
    tt, xx, vv = T[:, 0], T[:, 1], T[:, 4]
    ex_pre = np.array([r[2] + GOAL_X for r in pre]); tpre = np.array([r[0] for r in pre])
    xpre = np.interp(tpre, tt, xx)
    corr = np.corrcoef(xpre, ex_pre)[0, 1] if np.std(xpre) > 0 and np.std(ex_pre) > 0 else 0.
    if abs(corr) < 0.9:
        return None
    sig = -1. if corr < 0 else 1.                 # base-x change -> ex change (observed: -1, i.e. ex = -x - 0.51)
    tp = np.array([r[0] for r in post]); ex = np.array([r[2] + GOAL_X for r in post])
    yv = np.array([r[3] for r in post]); gy = [r[11] for r in post]
    ex0 = float(np.interp(t0, tp, ex))
    dest_est = ex - ex0
    x0 = float(np.interp(t0, tt, xx))
    dtrue = sig * (np.interp(tp, tt, xx) - x0)     # truth change in ex units
    vx_true = -sig * float(np.interp(t0, tt, vv))  # truth speed toward the rack at the brake tick (m/s)
    cmd = [r[5][0] for r in L[:i0] if r[5] is not None and t0 - .6 <= r[0] <= t0]
    vx_cmd = float(np.mean(cmd)) if cmd else float('nan')
    vx_vis = float(-np.polyfit(tpre, ex_pre, 1)[0])
    est_ex_in = np.abs(ex) <= WIN_EX                               # ex-only verdict (matches the truth verdict)
    est_full_in = est_ex_in & (np.abs(yv - GOAL_Y) <= WIN_Y) & np.array([g is None or abs(g) <= WIN_YAW for g in gy])
    tr_ex = ex0 + dtrue
    return dict(run=os.path.basename(run), t0=t0, t1=t1, sig=sig, corr=corr, tp=tp, est=dest_est, tru=dtrue,
                est_ex_in=est_ex_in, est_full_in=est_full_in, tr_ex=tr_ex, ex=ex,
                travel=float(-dtrue[-1]), vx_true=vx_true, vx_cmd=vx_cmd, vx_vis=vx_vis, ex0=ex0)


def at(rec, dt):
    k = int(np.argmin(np.abs(rec['tp'] - (rec['t0'] + dt))))
    return rec['est'][k] - rec['tru'][k]


def stats(v):
    v = np.asarray(v)
    return dict(n=int(len(v)), bias=float(np.median(v)), iqr=float(np.percentile(v, 75) - np.percentile(v, 25)),
                p95abs=float(np.percentile(np.abs(v), 95)))


def lag_best(rec):
    best = (-1, 0.)
    for lag in np.arange(-0.5, 0.51, 0.1):
        tq = rec['tp']
        a = np.interp(tq, tq + lag, rec['est'], left=np.nan, right=np.nan)
        m = np.isfinite(a)
        if m.sum() < 5:
            continue
        c = np.corrcoef(a[m], rec['tru'][m])[0, 1]
        if np.isfinite(c) and c > best[0]:
            best = (float(c), float(lag))
    return dict(corr=best[0], lag_s=best[1])


def main():
    assert ROOT, 'set VIS_RUNS_ROOT to the store'
    recs = [r for r in (run_record(d) for d in sorted(glob.glob(os.path.join(ROOT, '*')))
                        if os.path.isdir(d)) if r is not None]
    out = dict(n_runs=len(recs), truth_runs=len(recs))
    out['sign'] = dict(values=sorted(set(r['sig'] for r in recs)))
    for dt in [0.0, 0.5, 2.0]:
        out['err_at_%.1f' % dt] = stats([at(r, dt) for r in recs])
    lags = [lag_best(r) for r in recs]
    out['lag'] = dict(median_lag_s=float(np.median([l['lag_s'] for l in lags])),
                      median_corr=float(np.median([l['corr'] for l in lags])))
    # window flips of the ex-only estimate verdict; flicker = truth ex-only verdict unchanged across the flip
    flips = flick = 0
    for r in recs:
        e = r['est_ex_in']; tp = r['tp']; tru = np.abs(r['tr_ex']) <= WIN_EX
        for k in range(2, len(e) - 1):
            if e[k] != e[k - 1]:
                flips += 1
                if tru[k] == tru[k - 1]:
                    flick += 1
    out['window_flips_ex_only'] = dict(n=flips, truth_unchanged=flick, frac_flicker=(flick / flips if flips else None))
    fl2 = sum(1 for r in recs for k in range(1, len(r['est_full_in'])) if r['est_full_in'][k] != r['est_full_in'][k - 1])
    out['window_flips_full_verdict_n'] = fl2
    # stopping travel vs speed estimators, held-out (2/3 train, 1/3 test, 200 shared splits)
    ok = [r for r in recs if np.isfinite(r['vx_cmd'])]
    out['travel_n'] = len(ok)
    y = np.array([r['travel'] for r in ok]); vt = np.array([r['vx_true'] for r in ok])
    vc = np.array([r['vx_cmd'] for r in ok]); vv = np.array([r['vx_vis'] for r in ok]); e0 = np.array([r['ex0'] for r in ok])
    out['travel'] = dict(corr_true=float(np.corrcoef(vt, y)[0, 1]), corr_cmd=float(np.corrcoef(vc, y)[0, 1]),
                         corr_vis=float(np.corrcoef(vv, y)[0, 1]))
    rng = np.random.default_rng(0)
    n = len(y); k = n * 2 // 3
    splits = [(p[:k], p[k:]) for p in (rng.permutation(n) for _ in range(200))]

    def heldout(X):
        errs, base = [], []
        X = X.reshape(n, -1)
        for tr, te in splits:
            A = np.c_[np.ones(len(tr)), X[tr]]
            beta = np.linalg.lstsq(A, y[tr], rcond=None)[0]
            P = np.c_[np.ones(len(te)), X[te]]
            errs.append(np.median(np.abs(P @ beta - y[te])))
            base.append(np.median(np.abs(np.median(y[tr]) - y[te])))
        return float(np.median(errs)), float(np.median(base))
    out['heldout'] = dict(truth_speed=heldout(vt), cmd_speed=heldout(vc), vis_speed=heldout(vv),
                          cmd_plus_ex0=heldout(np.c_[vc, e0]))
    print(json.dumps(out, indent=1))


if __name__ == '__main__':
    main()
