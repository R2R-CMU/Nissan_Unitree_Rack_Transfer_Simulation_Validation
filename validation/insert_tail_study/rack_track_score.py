"""Scoring of the camera-to-rack tracking runs (NOTES 39bq). Development; offline; truth used for scoring only.

Reads the run files written by rack_track_study.py (one per camera, scenario and seed) and the cached hold rows
(for the truth hand rotation). Prints one JSON summary to stdout.

Measures:
- coverage and refusal rate of the estimator; per-frame hand error (estimate minus truth, rack frame)
- change error over 4.3 s windows that lie inside 0 to 5 s and inside 10 to 20 s hold time: e(t0 + 4.3) - e(t0)
  per axis and norm (median, p95, max); rotation change error (deg)
- compute time per frame and the total delay (one frame of latency plus the median compute time)
- following residual for sinusoidal sway (6 mm amplitude at 0.6 Hz, 12 mm at 1.6 Hz) along x and along y,
  without prediction, with constant-velocity prediction, and with an ideal prediction (measurement error only)
- visibility: rack pixels, occlusion by robot and by part, distances, pixels below the minimum range, the
  depth-only information per axis at the truth pose, and face-class counts
Usage: rack_track_score.py --npz <cached hold rows> --runs <dir> [--cams head,wrist] [--scenarios ...]
"""
import argparse
import glob
import json
import os

import numpy as np
from scipy.spatial.transform import Rotation as Rot

WIN_SETS = {'0_5s': np.arange(0.0, 0.7 + 1e-9, 0.1), '10_20s': np.arange(10.0, 15.7 + 1e-9, 0.1)}
WIN_LEN = 4.3
SWAY = [(0.6, 6.0), (1.6, 12.0)]         # (Hz, amplitude mm)
LATENCY_S = 0.1                          # one frame (navigation --sensor-latency model)


def load_truth(npz):
    H = np.load(npz)
    return H['t'], H['hand_quat'], H['hand_pos']


def truth_R(tt, qq, t_rel, hold_t0=8.6):
    k = int(np.argmin(np.abs(tt - (hold_t0 + t_rel))))
    q = qq[k]
    return Rot.from_quat([q[1], q[2], q[3], q[0]]).as_matrix()


def grid_series(run, tt, qq):
    rows = run['rows']
    n = len(rows)
    t = np.array([r['t'] for r in rows])
    e = np.full((n, 3), np.nan)
    Rh = [None] * n
    ok = np.array([r['ok'] for r in rows])
    for k, r in enumerate(rows):
        if r['ok']:
            e[k] = r['err_mm']
            Rh[k] = np.array(r['R_hand_est'])
    return t, e, ok, Rh


def window_changes(t, e, ok, Rh, tt, qq):
    out = dict(d=[], rot=[])
    idx = {round(float(v), 3): k for k, v in enumerate(t)}
    for name, starts in WIN_SETS.items():
        for t0 in starts:
            t1 = round(t0 + WIN_LEN, 3)
            k0, k1 = idx.get(round(float(t0), 3)), idx.get(t1)
            if k0 is None or k1 is None or not (ok[k0] and ok[k1]):
                continue
            out['d'].append((name, e[k1] - e[k0]))
            Rt0, Rt1 = truth_R(tt, qq, t0), truth_R(tt, qq, t1)
            D_true = Rt0.T @ Rt1
            D_est = Rh[k0].T @ Rh[k1]
            ang = np.degrees(np.linalg.norm(Rot.from_matrix(D_true.T @ D_est).as_rotvec()))
            out['rot'].append((name, float(ang)))
    return out


def stats(a):
    a = np.asarray(a, float)
    if a.size == 0:
        return None
    return dict(n=int(len(a)), median=float(np.median(a)), p95=float(np.percentile(a, 95)), max=float(np.max(a)))


def sway_residual(t, e_ax, ok, f_hz, amp_mm, tau, mode):
    """Residual (mm) of following x(t) = amp sin(2 pi f t) with a measurement m(t) = x(t) + e(t) taken at the
    sample time and available tau later. The arm at time t acts on the measurement from time t - tau (continuous,
    error interpolated linearly). mode: 'none' (command = m(t - tau)), 'cv' (constant-velocity extrapolation of
    the last two measurements over tau), 'ideal' (prediction exact; residual is the measurement error at t - tau)."""
    dt = 0.1
    grid = np.arange(0, len(t)) * dt
    e = np.where(ok, e_ax, np.nan)
    good = ~np.isnan(e)
    if good.sum() < 3:
        return None, None
    e_i = np.interp(grid, grid[good], e[good])     # error at any time (nearest valid samples)
    valid = np.ones(len(grid), bool)
    def s_at(tt):
        return amp_mm * np.sin(2 * np.pi * f_hz * tt)
    def e_at(tt):
        return np.interp(tt, grid, e_i)
    res = []
    for k, tk in enumerate(grid):
        tl = tk - tau
        if tl < grid[1] or tl > grid[-1]:
            continue
        if mode == 'none':
            m = s_at(tl) + e_at(tl)
            res.append(s_at(tk) - m)
        elif mode == 'cv':
            m0 = s_at(tl) + e_at(tl)
            m1 = s_at(tl - dt) + e_at(tl - dt)
            v = (m0 - m1) / dt
            res.append(s_at(tk) - (m0 + tau * v))
        elif mode == 'ideal':
            res.append(e_at(tl))
    res = np.asarray(res, float)
    if res.size == 0:
        return None, None
    return float(np.percentile(np.abs(res), 95)), float(np.max(np.abs(res)))


def summarise(group, tt, qq, npz_dt=None):
    t_all, E, OK, RH = [], [], [], []
    rows_out = []
    comp = []
    vis = []
    info = []
    refusals = 0
    n_tot = 0
    for run in group:
        t, e, ok, Rh = grid_series(run, tt, qq)
        t_all.append(t)
        E.append(e)
        OK.append(ok)
        RH.append(Rh)
        n_tot += len(ok)
        refusals += int(np.sum(~ok))
        comp.append(run.get('t_compute_median_ms', np.nan))
        for r in run['rows']:
            if 'vis' in r:
                vis.append((r['t'], r['vis']))
            if 'info_truth' in r:
                info.append((r['t'], r['info_truth']))
    out = dict(n_runs=len(group), frames=n_tot, refusal_rate=refusals / max(n_tot, 1))
    comp_ms = float(np.nanmedian(comp))
    out['compute_ms_median_of_runs'] = comp_ms
    out['delay_s_total'] = LATENCY_S + comp_ms / 1000.
    # per-frame hand error (all runs pooled, accepted frames)
    allE = np.vstack([np.asarray(x)[np.asarray(o)] for x, o in zip(E, OK)])
    out['frame_error_mm'] = dict(x=stats(np.abs(allE[:, 0])), y=stats(np.abs(allE[:, 1])), z=stats(np.abs(allE[:, 2])),
                                 norm=stats(np.linalg.norm(allE, axis=1)))
    # change errors per window set
    dpos = {k: [] for k in WIN_SETS}
    drot = {k: [] for k in WIN_SETS}
    for run_t, run_e, run_ok, run_rh, group_run in zip(t_all, E, OK, RH, group):
        wc = window_changes(run_t, np.asarray(run_e), np.asarray(run_ok), run_rh, tt, qq)
        for name, d in wc['d']:
            dpos[name].append(d)
        for name, a in wc['rot']:
            drot[name].append(a)
    out['change'] = {}
    for k in WIN_SETS:
        if not dpos[k]:
            out['change'][k] = None
            continue
        D = np.vstack(dpos[k])
        out['change'][k] = dict(n=int(len(D)),
                                x_mm=stats(np.abs(D[:, 0])), y_mm=stats(np.abs(D[:, 1])), z_mm=stats(np.abs(D[:, 2])),
                                norm_mm=stats(np.linalg.norm(D, axis=1)), rot_deg=stats(drot[k]))
    # following residuals (use runs pooled: residual per run, then pooled)
    tau = LATENCY_S + comp_ms / 1000.
    out['following'] = {}
    for f_hz, amp in SWAY:
        for mode in ('none', 'cv', 'ideal'):
            per_axis = {}
            for ax, name in ((0, 'x'), (1, 'y')):
                p95s, maxs = [], []
                for run_t, run_e, run_ok in zip(t_all, E, OK):
                    p95, mx = sway_residual(run_t, np.asarray(run_e)[:, ax], np.asarray(run_ok), f_hz, amp, tau, mode)
                    if p95 is not None:
                        p95s.append(p95)
                        maxs.append(mx)
                per_axis[name] = dict(p95_mm_median_over_runs=float(np.median(p95s)) if p95s else None,
                                      max_mm=float(np.max(maxs)) if maxs else None)
            out['following'][f'{f_hz}Hz_{mode}'] = per_axis
    out['analytic_lag_mm'] = {f'{f}Hz': 2 * a * np.sin(np.pi * f * tau) for f, a in SWAY}
    # visibility and information (pooled over runs; per window set)
    out['vis'] = {}
    for name, (lo, hi) in (('0_5s', (0, 5.0)), ('10_20s', (10.0, 20.0))):
        sel = [v for t_, v in vis if lo - 1e-6 <= t_ <= hi + 1e-6]
        if not sel:
            continue
        npx = 480 * 270
        out['vis'][name] = dict(
            rack_px_frac_median=float(np.median([v['rack_px'] for v in sel]) / npx),
            occl_robot_frac_median=float(np.median([v['occl_robot_px'] / max(v['rack_px'], 1) for v in sel])),
            occl_part_frac_median=float(np.median([v['occl_part_px'] / max(v['rack_px'], 1) for v in sel])),
            rack_min_m_median=float(np.median([v['rack_min_m'] for v in sel if v['rack_min_m'] is not None])),
            rack_med_m_median=float(np.median([v['rack_med_m'] for v in sel if v['rack_med_m'] is not None])),
            below_min_px_max=int(max(v['below_min_px'] for v in sel)))
        si = [x for t_, x in info if lo - 1e-6 <= t_ <= hi + 1e-6]
        if si:
            st = np.array([x['sig_t_mm'] for x in si], float)
            sr = np.array([x['sig_r_deg'] for x in si], float)
            out['vis'][name]['info_sig_t_mm_median'] = np.nanmedian(st, axis=0).round(3).tolist()
            out['vis'][name]['info_sig_r_deg_median'] = np.nanmedian(sr, axis=0).round(4).tolist()
            fc = {k: int(np.median([x['face_classes'][k] for x in si])) for k in ('x_faces', 'y_faces', 'z_faces')}
            out['vis'][name]['face_classes_median'] = fc
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--npz', required=True)
    ap.add_argument('--runs', required=True)
    ap.add_argument('--cams', default='head,wrist')
    ap.add_argument('--scenarios', default='ideal,noise,mount05,mount01')
    a = ap.parse_args()
    tt, qq, _ = load_truth(a.npz)
    result = {}
    for cam in a.cams.split(','):
        for sc in a.scenarios.split(','):
            files = sorted(glob.glob(os.path.join(a.runs, f'{cam}_{sc}_*.json')))
            runs = []
            for f in files:
                d = json.load(open(f))
                if d.get('status') == 'ok':
                    runs.append(d)
                else:
                    result.setdefault(f'{cam}_{sc}_refused', []).append(os.path.basename(f))
            if not runs:
                continue
            result[f'{cam}_{sc}'] = summarise(runs, tt, qq)
            result[f'{cam}_{sc}']['key_seconds_median'] = float(np.median([r['key']['seconds'] for r in runs]))
    print(json.dumps(result, indent=1, default=float))


if __name__ == '__main__':
    main()
