"""DEVELOPMENT (INHAND_RAISED_NOTES.md, "Follow-up 2" analysis). Dump every start solution of the grip-pivot remedy for the
cases that the registered rule refused (seed 9312), plus the one accepted-wrong case (seed 9001). Offline, fast path,
truth used only to score the stored solutions. The estimator and the registered rule are not changed.

Usage: python -B inhand_raised_dump.py --out JSON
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

import inhand_raised_robust as R                      # noqa: E402
import inhand_raised_study as S                       # noqa: E402
from scipy.spatial.transform import Rotation          # noqa: E402

LOG = R.SCRATCH / 'remedy_fast.json'


def case_list(all_cases=False):
    d = json.loads(LOG.read_text())
    if all_cases:
        return list(d['rows'])
    keep = [r for r in d['rows'] if (r['seed'] == 9312 and r['reason'] != 'ok') or (r['seed'] == 9001 and r['reason'] == 'ok' and r['wrong'])]
    return keep


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument('--out', required=True)
    ap.add_argument('--all', action='store_true')
    a = ap.parse_args(argv)
    wanted = case_list(a.all)
    out = dict(cases=[])
    for seed, hold, prior_json, n in R.SEEDS:
        sel = [w for w in wanted if w['seed'] == seed]
        if not sel:
            continue
        hold = Path(hold)
        vroot = hold / 'wrist_root'
        prior_rec = json.loads((R.SCRATCH / prior_json).read_text())
        prior0 = np.asarray(prior_rec['prior'], float)
        traj = np.load(hold / 'trajectory.npz', allow_pickle=True)
        qall = np.asarray(traj['qpos'], float)
        inst, times = R.instants_for(traj, prior_rec, n)
        sensor = S.re_.WristSensor(vroot)
        cal0 = S.re_.calibration_for(vroot, hold / 'inhand_calibration.json')
        calib = dict(X=cal0['X'], cov=cal0['cov'])
        cad = S.cad_path(vroot, S.SLOT)
        POINTS = S.part_points(vroot)
        f_px = float(S.inhand.intrinsics(S.re_.FRAME_HW)[0, 0])
        pivot_wrist = (prior0 @ np.append(R.G_PART_MM * 1e-3, 1.))[:3]
        for w in sel:
            t = w['t']
            i = int(np.argmin(np.abs(times - t)))
            q = qall[i]
            truth, Rw = S.truth_of(sensor.m, sensor.d, q)
            depth, _ = R.n1_frame(sensor, q, float(times[i]), seed, t, f_px)
            case = [c for c in R.cases_about_G(pivot_wrist) if c[0] == w['case']][0]
            P = case[1] @ prior0
            starts = [('start 0', P)]
            for ai, ax in enumerate(np.eye(3)):
                for sg in (-1., 1.):
                    Rm = Rotation.from_rotvec(np.radians(R.START_ROT_DEG * sg) * ax).as_matrix()
                    starts.append(('start %s%+d' % ('xyz'[ai], sg * R.START_ROT_DEG), R.about_point(Rm, pivot_wrist) @ P))
            sols = []
            for name, Ps in starts:
                r = R.est(vroot, depth, q, Ps, calib, cad, True)
                rec = dict(name=name, ok=r['ok'], reason=r['reason'], inliers=r['inliers'])
                if r['ok']:
                    rec['T'] = r['T'].round(8).tolist()
                    e = S.pose_error(r['T'], truth, Rw, POINTS)
                    rec.update(origin_mm=round(float(e['origin_mm']), 4), mag_deg=round(float(e['rot']['mag_deg']), 4))
                sols.append(rec)
            out['cases'].append(dict(seed=seed, t=t, case=w['case'], reason=w['reason'], starts=sols))
            print(json.dumps(dict(seed=seed, t=t, case=w['case'], accepted=[s['name'] for s in sols if s['ok']])), flush=True)
            Path(a.out).write_text(json.dumps(out))
        sensor.close()
    Path(a.out).write_text(json.dumps(out))


if __name__ == '__main__':
    main()
