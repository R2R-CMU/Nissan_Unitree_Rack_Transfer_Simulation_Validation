"""DEVELOPMENT (INHAND_RAISED_NOTES.md, "Follow-up 2b"; rule R1 as corrected in "Follow-up 2c"). Rule R1 for the grip-pivot remedy: dense refinement of every
accepted start to convergence, clustering of the refined solutions, and acceptance only when a cluster of at least two
starts wins by the support margin. Offline, simulator only. Starts are read from the stored start solutions (dump).

Modes:
  tune   seed 9312 only (the registered tuning seed).
  score  seeds 7 and 9001, once, after R1 is frozen.

Usage: python -B inhand_raised_refine.py --mode tune|score --dump JSON --out JSON
"""
import argparse
import json
import os
import sys
from pathlib import Path

os.environ.setdefault('MUJOCO_GL', 'egl')
os.environ.setdefault('OMP_NUM_THREADS', '1')
HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE.parents[1]))

import numpy as np                                    # noqa: E402
from scipy.spatial.transform import Rotation          # noqa: E402

import inhand_raised_robust as RB                     # noqa: E402
import inhand_raised_study as S                       # noqa: E402
from trimstack import inhand                          # noqa: E402

MERGE_MM, MERGE_DEG, MARGIN = inhand.REFINE['merge_mm'], inhand.REFINE['merge_deg'], inhand.REFINE['margin_points']
MIN_MEMBERS = 2


def rule_r1(V, N, P, c, starts):
    """Refine each start; cluster refined candidates within MERGE_MM / MERGE_DEG; count members; accept the best cluster of
    at least MIN_MEMBERS starts when no other such cluster is within MARGIN support points. Returns (T or None, why)."""
    cands = []
    for T in starts:
        out = inhand.refine_dense(V, N, P, c, T[:3, :3], T[:3, 3])
        if out is None:
            return None, 'start_failed'
        R, t, _its = out
        Tn = np.eye(4)
        Tn[:3, :3], Tn[:3, 3] = R, t
        cands.append(dict(T=Tn, n1=inhand.tight_support(V, N, P, c, R, t)))
    if not cands:
        return None, 'no_candidate'
    clusters = []
    for x in sorted(cands, key=lambda x: -x['n1']):
        for cl in clusters:
            y = cl['lead']
            if (np.linalg.norm(x['T'][:3, 3] - y['T'][:3, 3]) * 1e3 < MERGE_MM and
                    inhand._rot_angle(x['T'][:3, :3].T @ y['T'][:3, :3]) < MERGE_DEG):
                cl['members'] += 1
                break
        else:
            clusters.append(dict(lead=x, members=1))
    clusters.sort(key=lambda cl: -cl['lead']['n1'])
    best = clusters[0]
    for cl in clusters[1:]:
        if best['lead']['n1'] - cl['lead']['n1'] < MARGIN:
            return None, 'ambiguous'
    if best['members'] < MIN_MEMBERS:
        return None, 'lone_start'
    return best['lead']['T'], 'ok'


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument('--mode', required=True, choices=('tune', 'score'))
    ap.add_argument('--dump', required=True)
    ap.add_argument('--out', required=True)
    a = ap.parse_args(argv)
    seeds = {9312} if a.mode == 'tune' else {7, 9001}
    dump = json.loads(Path(a.dump).read_text())
    out = dict(mode=a.mode, rows=[])
    for seed, hold, prior_json, n in RB.SEEDS:
        if seed not in seeds:
            continue
        cases = [c for c in dump['cases'] if c['seed'] == seed]
        if not cases:
            continue
        hold = Path(hold)
        vroot = hold / 'wrist_root'
        prior_rec = json.loads((RB.SCRATCH / prior_json).read_text())
        prior0 = np.asarray(prior_rec['prior'], float)
        traj = np.load(hold / 'trajectory.npz', allow_pickle=True)
        qall = np.asarray(traj['qpos'], float)
        inst, times = RB.instants_for(traj, prior_rec, n)
        sensor = S.re_.WristSensor(vroot)
        cal0 = S.re_.calibration_for(vroot, hold / 'inhand_calibration.json')
        calib = dict(X=cal0['X'], cov=cal0['cov'])
        cad = S.cad_path(vroot, S.SLOT)
        POINTS = S.part_points(vroot)
        f_px = float(S.inhand.intrinsics(S.re_.FRAME_HW)[0, 0])
        obs = {}
        for c in cases:
            t = c['t']
            i = int(np.argmin(np.abs(times - t)))
            if t not in obs:
                q = qall[i]
                truth, Rw = S.truth_of(sensor.m, sensor.d, q)
                depth, _ = RB.n1_frame(sensor, q, float(times[i]), seed, t, f_px)
                V, N, P, cc = inhand.observed_points(vroot, 'wrist_cam', depth, q[7:50], prior0, cad, calib)
                obs[t] = (q, truth, Rw, V, N, P, cc)
            q, truth, Rw, V, N, P, cc = obs[t]
            starts = [np.asarray(s['T'], float) for s in c['starts'] if s['ok']]
            T, why = rule_r1(V, N, P, cc, starts) if starts else (None, 'no_accepted_start')
            rec = dict(seed=seed, t=t, case=c['case'], reason=why, n_accepted_starts=len(starts))
            if T is not None:
                e = S.pose_error(T, truth, Rw, POINTS)
                rec.update(origin_mm=round(float(e['origin_mm']), 4), mag_deg=round(float(e['rot']['mag_deg']), 4),
                           wrong=bool(e['origin_mm'] > S.WRONG_MM or e['rot']['mag_deg'] > S.WRONG_DEG))
            out['rows'].append(rec)
            print(json.dumps(rec), flush=True)
            Path(a.out).write_text(json.dumps(out))
        sensor.close()
    Path(a.out).write_text(json.dumps(out))


if __name__ == '__main__':
    main()
