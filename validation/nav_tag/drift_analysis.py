"""Q1: does cross-aisle (world x) pelvis drift explain the unloaded rack-to-rack failures?

Offline analysis of existing paired simulator traces. Ground truth (pelvis pose from the
simulator trace) is used ONLY here, as evaluator-only analysis; it is not a policy input.

Usage:
  /home/r2r/nissan-dec-runtime/bin/python -B validation/nav_tag/drift_analysis.py \
      --out validation/nav_tag/drift_analysis.json [--print-runs]

Pass rule (navigation.py leg()/run()): full_loop_s present, no falls, empty rack_contact_bodies,
and the return leg dock error within TOL_XY = 0.075 m (x and y) and TOL_YAW = 0.16 rad.
"""
import argparse
import glob
import json
import math
import os
from collections import Counter, defaultdict

import numpy as np

ROOT_Q7 = '/home/r2r/nissan-dev-Q7Uc7tsA'
ROOT_XB = '/home/r2r/nissan-dev-XblzPo92/nav-study/validation_5020_5059'
TOL_XY, TOL_YAW = 0.075, 0.16          # navigation.py:53 (TOL_XY, TOL_YAW)
START_X, START_Y = -1.45, 1.2725       # navigation.py:37 (START)

SETS = [
    # (label, directory, build)
    ('holdout_base', f'{ROOT_Q7}/holdout/base', 'baseline'),
    ('holdout_cand', f'{ROOT_Q7}/holdout/cand', 'candidate'),
    ('seen_cand', f'{ROOT_Q7}/holdout/seen_cand', 'candidate'),
    ('dev_base', f'{ROOT_Q7}/dev_panel/base', 'baseline'),
    ('dev_base60', f'{ROOT_Q7}/dev_panel/base60', 'baseline'),
    ('dev_cand60', f'{ROOT_Q7}/dev_panel/cand60', 'candidate'),
    ('dev_r13b', f'{ROOT_Q7}/dev_panel/r13b', 'unknown'),
    ('val5020_base', ROOT_XB, 'baseline'),
]

# Controller failure string -> failure class (from navigation.py / approach.py reason strings).
CLASS_MAP = [   # order matters: the destination string also contains the corridor phrase
    ('Destination approach: Stopped outside', 'destination corridor'),
    ('S13 approach: Stopped outside the approach corridor', 'S13 corridor'),
    ('Observation stance outside', 'S13 observation stance (other)'),
    ('start check rejected', 'start check rejected'),
    ('start check: correction limit', 'start check correction limit (other)'),
    ('vis_back: rack front lost', 'vis_back rack front lost'),
    ('vis_back: move timeout', 'vis_back move timeout'),
    ('Stopped outside the approach corridor', 'S13 corridor'),
    ('settle timeout', 'settle timeout (other)'),
    ('move timeout', 'move timeout (other)'),
]
CLASSES = ['S13 corridor', 'start check rejected', 'vis_back rack front lost', 'vis_back move timeout',
           'destination corridor', 'return-pose miss', 'rack touch', 'S13 observation stance (other)',
           'start check correction limit (other)', 'settle timeout (other)', 'move timeout (other)', 'other']


def classify(res):
    """Return (passed, class or None, detail)."""
    legs = res.get('legs', {})
    reason = res.get('controller_reason') or ''
    full = res.get('full_loop_s') is not None
    falls = sum(int(legs[k].get('falls') or 0) for k in legs) + int(res.get('falls_total') or 0)
    rack = [b for k in legs for b in (legs[k].get('rack_contact_bodies') or [])] + list(res.get('rack_contact_bodies') or [])
    rack_ms = sum(int(legs[k].get('rack_contact_ms') or 0) for k in legs)
    ret = legs.get('return_to_start', {})
    ret_err = ret.get('dock_error') or None
    ret_ok = True
    if ret_err is not None:
        ret_ok = abs(ret_err['x']) <= TOL_XY and abs(ret_err['y']) <= TOL_XY and abs(ret_err['yaw']) <= TOL_YAW
    leg_ok = all(bool(legs[k].get('success')) for k in legs) if legs else False
    passed = bool(full and falls == 0 and not rack and rack_ms == 0 and ret_ok and leg_ok)
    if passed:
        return True, None
    if rack or rack_ms:
        return False, 'rack touch'
    if full and not ret_ok:
        return False, 'return-pose miss'
    if full and falls:
        return False, 'other'
    for pat, cls in CLASS_MAP:
        if pat in reason:
            return False, cls
    if not reason:
        return False, 'other'
    return False, 'other'


def load_trace(path):
    return np.array(json.load(open(path)), dtype=object)


def stage_frames(tr, name):
    return [f for f in tr if f[3] == name]


def x_at(tr, t):
    """Pelvis x and y (ground truth) at the frame nearest to time t, or None if t is past the trace."""
    if not len(tr):
        return None
    ts = np.array([f[0] for f in tr], float)
    if t < ts[0] - 1e-6 or t > ts[-1] + 1e-6:
        return None
    i = int(np.argmin(np.abs(ts - t)))
    return float(tr[i][1][0]), float(tr[i][1][1])


def _yaw_at(tr, t):
    i = int(np.argmin(np.abs(np.array([f[0] for f in tr], float) - t)))
    w, x, y, z = (float(v) for v in tr[i][2])
    return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


def walk_segments(res):
    """controller_results entries as (kind, t0, t1, forward_m, ok)."""
    out = []
    for c in res.get('controller_results', []):
        t1 = c.get('t_end')
        d = c.get('duration_s')
        if t1 is None or d is None:
            continue
        out.append((c['kind'], float(t1) - float(d), float(t1), float(c.get('forward_m') or 0.), bool(c.get('ok'))))
    return out


def metrics(res, tr):
    """Ground-truth x errors (m) at stage boundaries. NaN when the boundary was not reached."""
    nan = float('nan')
    m = dict(x_start=nan, x_leg1_end=nan, walk_drift=nan, walk_max_dev=nan, x_leg2_end=nan,
             x_dest_dock=nan, walk3_drift=nan, walk3_max_dev=nan, x_return_end=nan, x_at_fail=nan,
             fail_dx=nan, fail_dy=nan, fail_dyaw=nan)
    if not len(tr):
        return m
    s13_x = res['s13_goal'][0]
    dest_x = res['dest_goal'][0]
    p0 = x_at(tr, 0.0)
    if p0 is not None:
        m['x_start'] = p0[0] - START_X
    marks = res.get('stage_marks', {})
    t_s13 = marks.get('S13 dock ready')
    t_dest0 = marks.get('Destination approach started')
    t_dest = marks.get('Destination dock ready')
    t_done = marks.get('mission done')
    if t_s13 is not None and x_at(tr, t_s13) is not None:
        m['x_leg1_end'] = x_at(tr, t_s13)[0] - s13_x
    # sideways (y-direction) walks: the walk_hold with the largest forward distance inside leg 2 and inside
    # leg 3. Drift = x change over the walk; the nominal walk line is x = x at the walk start (heading +-pi/2).
    def sideways(t_lo, t_hi):
        cand = [w for w in walk_segments(res) if w[0] == 'walk_hold' and w[1] >= t_lo - 1e-6 and w[2] <= t_hi + 1e-6]
        cand = [w for w in cand if abs(math.sin(_yaw_at(tr, w[1]))) > 0.7]
        return max(cand, key=lambda w: w[3]) if cand else None

    if t_s13 is not None and t_dest0 is not None:
        w = sideways(t_s13, t_dest0)
        if w is not None:
            a, b = x_at(tr, w[1]), x_at(tr, w[2])
            m['walk_drift'] = b[0] - a[0]
            seg = [f for f in tr if w[1] - 1e-6 <= f[0] <= w[2] + 1e-6]
            m['walk_max_dev'] = float(max(abs(f[1][0] - a[0]) for f in seg))
    if t_dest is not None and t_done is not None:
        w = sideways(t_dest, t_done)
        if w is not None:
            a, b = x_at(tr, w[1]), x_at(tr, w[2])
            m['walk3_drift'] = b[0] - a[0]
            seg = [f for f in tr if w[1] - 1e-6 <= f[0] <= w[2] + 1e-6]
            m['walk3_max_dev'] = float(max(abs(f[1][0] - a[0]) for f in seg))
    if t_dest0 is not None and x_at(tr, t_dest0) is not None:
        m['x_leg2_end'] = x_at(tr, t_dest0)[0] - dest_x
    if t_dest is not None and x_at(tr, t_dest) is not None:
        m['x_dest_dock'] = x_at(tr, t_dest)[0] - dest_x
    if t_done is not None and x_at(tr, t_done) is not None:
        m['x_return_end'] = x_at(tr, t_done)[0] - START_X
    return m


def fail_axes(res, tr):
    """(dx, dy, dyaw) of the last trace frame relative to the stage target: the corridor test (approach.py:108,
    navigation.py:236) uses |dx|, |dy| <= 0.075 m and |yaw| <= 0.16 rad. NaN when no frame."""
    nan = float('nan')
    if not len(tr):
        return nan, nan, nan
    last = tr[-1]
    stage = last[3]
    if stage == 'approach_s13':
        gx, gy = res['s13_goal'][0], res['s13_goal'][1]
    elif stage == 'dest_approach':
        gx, gy = res['dest_goal'][0], res['dest_goal'][1]
    else:
        return nan, nan, nan     # mid-walk stages have no dock target: not measured
    w, qx, qy, qz = (float(v) for v in last[2])
    yaw = math.atan2(2 * (w * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))
    return float(last[1][0]) - gx, float(last[1][1]) - gy, yaw


def fail_x(res, tr, cls):
    """Pelvis x error vs the target of the stage in which the run stopped (last trace frame)."""
    if not len(tr):
        return float('nan')
    last = tr[-1]
    x = float(last[1][0])
    stage = last[3]
    if stage == 'approach_s13':
        return x - res['s13_goal'][0]
    if stage == 'dest_approach':
        return x - res['dest_goal'][0]
    return float('nan')      # mid-walk stages: no dock target


def auc(pos, neg):
    """AUC of 'larger value -> failure' (Mann-Whitney), ties count half."""
    pos, neg = np.asarray(pos, float), np.asarray(neg, float)
    if len(pos) == 0 or len(neg) == 0:
        return float('nan')
    gt = sum(float(np.sum(p > neg)) + 0.5 * float(np.sum(p == neg)) for p in pos)
    return gt / (len(pos) * len(neg))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--out', default=None)
    ap.add_argument('--print-runs', action='store_true')
    a = ap.parse_args()
    rows = []
    for label, d, build in SETS:
        for rp in sorted(glob.glob(os.path.join(d, 'seed_*', 'result.json'))):
            run_dir = os.path.dirname(rp)
            res = json.load(open(rp))
            tp = os.path.join(run_dir, 'trace.json')
            tr = load_trace(tp) if os.path.exists(tp) else np.array([], dtype=object)
            passed, cls = classify(res)
            mt = metrics(res, tr)
            xf = fail_x(res, tr, cls) if not passed else float('nan')
            mt['x_at_fail'] = xf
            dx, dy, dyaw = fail_axes(res, tr) if not passed else (float('nan'),) * 3
            mt['fail_dx'], mt['fail_dy'], mt['fail_dyaw'] = dx, dy, dyaw
            rows.append(dict(set=label, build=build, seed=int(res['seed']), passed=passed, cls=cls, **mt,
                             stage_last=(str(tr[-1][3]) if len(tr) else None), sha=res.get('trace_sha256')))
    # Identical traces (same hash) across the dev panels are one run, not several.
    seen, uniq = set(), []
    for r in rows:
        key = (r['build'], r['sha']) if r['sha'] else (r['build'], r['set'], r['seed'])
        if key in seen:
            r['dup'] = True
            continue
        seen.add(key)
        uniq.append(r)
    dup_count = len(rows) - len(uniq)
    rows_all = rows
    rows = uniq
    # --- aggregate ---
    cnt = Counter((r['set'], r['passed']) for r in rows)
    summary = dict(n_runs_listed=len(rows_all), n_duplicate_traces_dropped=dup_count, n_runs=len(rows),
                   sets={}, per_class={}, auc={}, thresholds={})
    for label, _, build in SETS:
        sub = [r for r in rows if r['set'] == label]
        if not sub:
            continue
        summary['sets'][label] = dict(build=build, n=len(sub), passed=sum(r['passed'] for r in sub))
    # per class: counts and distribution of leg-end drifts for runs that reached them
    metric_names = ['x_start', 'x_leg1_end', 'walk_drift', 'walk_max_dev', 'x_leg2_end', 'x_dest_dock',
                    'walk3_drift', 'walk3_max_dev', 'x_return_end', 'x_at_fail', 'fail_dx', 'fail_dy', 'fail_dyaw']
    for c in CLASSES:
        sub = [r for r in rows if (not r['passed']) and r['cls'] == c]
        if not sub:
            continue
        summary['per_class'][c] = dict(n=len(sub), by_set=dict(Counter(r['set'] for r in sub)))
        dist = {}
        for mn in metric_names:
            vals = np.array([abs(r[mn]) for r in sub if not math.isnan(r[mn])])
            if len(vals):
                dist[mn] = dict(n=len(vals), median_abs=round(float(np.median(vals)), 4),
                                p90_abs=round(float(np.percentile(vals, 90)), 4), max_abs=round(float(vals.max()), 4))
        summary['per_class'][c]['abs_error_m'] = dist
    passes = [r for r in rows if r['passed']]
    fails = [r for r in rows if not r['passed']]
    for mn in ['x_start', 'x_leg1_end', 'walk_drift', 'walk_max_dev', 'walk3_drift', 'x_dest_dock']:
        pv = [abs(r[mn]) for r in passes if not math.isnan(r[mn])]
        fv = [abs(r[mn]) for r in fails if not math.isnan(r[mn])]
        if pv and fv:
            summary['auc'][mn] = dict(n_pass=len(pv), n_fail=len(fv), auc=round(auc(fv, pv), 3),
                                      pass_median_abs=round(float(np.median(pv)), 4),
                                      pass_max_abs=round(float(np.max(pv)), 4),
                                      fail_median_abs=round(float(np.median(fv)), 4),
                                      fail_min_abs=round(float(np.min(fv)), 4))
    # Threshold search on the walk drift, the strongest candidate: best balanced accuracy.
    vals = [(abs(r['walk_drift']), 0 if r['passed'] else 1) for r in rows if not math.isnan(r['walk_drift'])]
    if vals:
        best = None
        for thr in sorted(set(v for v, _ in vals)):
            tp = sum(1 for v, y in vals if y == 1 and v >= thr)
            tn = sum(1 for v, y in vals if y == 0 and v < thr)
            P = sum(1 for _, y in vals if y == 1)
            N = sum(1 for _, y in vals if y == 0)
            bal = 0.5 * (tp / P + tn / N) if P and N else 0
            if best is None or bal > best[1]:
                best = (thr, bal, tp, P, tn, N)
        summary['thresholds']['walk_drift_abs'] = dict(threshold_m=round(best[0], 4), balanced_acc=round(best[1], 3),
                                                       fail_flagged=best[2], n_fail=best[3],
                                                       pass_kept=best[4], n_pass=best[5])
    per_run = []
    for r in rows:
        per_run.append(dict(set=r['set'], build=r['build'], seed=r['seed'], passed=r['passed'], cls=r['cls'],
                            stage_last=r['stage_last'],
                            **{k: (None if math.isnan(r[k]) else round(float(r[k]), 4))
                               for k in metric_names + ['fail_dx', 'fail_dy', 'fail_dyaw'] if k in r}))
    out = dict(description='Q1 sanitized aggregate: ground-truth pelvis errors in metres relative to stage targets '
                           '(no coordinates, no raw traces). Duplicate traces within a build are counted once.',
               tolerances=dict(TOL_XY=TOL_XY, TOL_YAW=TOL_YAW, corridor_xy=0.075, corridor_yaw=0.16),
               summary=summary, per_run=per_run)
    if a.print_runs:
        for r in rows:
            print(r['set'], r['seed'], 'PASS' if r['passed'] else r['cls'], *[round(r[m], 3) if not math.isnan(r[m]) else None for m in metric_names])
    print(json.dumps(summary, indent=1))
    if a.out:
        with open(a.out, 'w') as f:
            json.dump(out, f, indent=1)
            f.write('\n')


if __name__ == '__main__':
    main()
