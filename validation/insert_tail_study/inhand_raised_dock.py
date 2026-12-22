"""DEVELOPMENT (validation/insert_tail_study/INHAND_RAISED_NOTES.md, "Follow-up 3"). Wrist images at the dock instant of
finished docked runs. The start value is the policy's own dock estimate (inhand_dock.json), never truth. Truth is used only
to render the frame from the recorded state and to score. Rule R1 (inhand_raised_refine.rule_r1) is unchanged.

Run locations come from the environment (never written here):
  INHAND_DOCK_RUNS      JSON object {"<label>": "<run directory>", ...}
  INHAND_RAISED_SCRATCH scratch directory for the output

Usage: python -B inhand_raised_dock.py --out JSON
"""
import argparse
import json
import os
import sys
import time
from pathlib import Path

os.environ.setdefault('MUJOCO_GL', 'egl')
os.environ.setdefault('OMP_NUM_THREADS', '2')
HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE.parents[1]))

import numpy as np                                    # noqa: E402
from scipy.spatial.transform import Rotation          # noqa: E402

import inhand_raised_robust as RB                     # noqa: E402
import inhand_raised_refine as RF                     # noqa: E402
import inhand_raised_study as S                       # noqa: E402
from trimstack import inhand                          # noqa: E402

RUNS = json.loads(os.environ.get('INHAND_DOCK_RUNS', '{}'))
DRAW_SEEDS = (1001, 1002, 1003)


def run_case(label, run_dir, f_px, draw_seed):
    run = Path(run_dir)
    vroot = run / 'wrist_root'
    dock = json.loads((run / 'inhand_dock.json').read_text())
    if not (dock.get('in_hand') or {}).get('ok') or (dock.get('in_hand') or {}).get('T_wrist_part') is None:
        return dict(label=label, draw=draw_seed, reason='no_policy_start')
    prior = np.asarray(dock['in_hand']['T_wrist_part'], float)
    t_dock = float(dock['t'])
    traj = np.load(run / 'trajectory.npz', allow_pickle=True)
    times = np.asarray(traj['time'], float)
    qall = np.asarray(traj['qpos'], float)
    i = int(np.argmin(np.abs(times - t_dock)))
    q = qall[i]
    sensor = S.re_.WristSensor(vroot)
    cal = S.re_.calibration_for(vroot, run / 'inhand_calibration.json')
    calib = dict(X=cal['X'], cov=cal['cov'])
    cad = S.cad_path(vroot, S.SLOT)
    POINTS = S.part_points(vroot)
    truth, Rw = S.truth_of(sensor.m, sensor.d, q)
    depth, _ = RB.n1_frame(sensor, q, float(times[i]), draw_seed, t_dock, f_px)
    V, N, P, c = inhand.observed_points(vroot, 'wrist_cam', depth, q[7:50], prior, cad, calib)
    pivot_wrist = (prior @ np.append(RB.G_PART_MM * 1e-3, 1.))[:3]
    starts = [('start 0', prior)]
    for ai, ax in enumerate(np.eye(3)):
        for sg in (-1., 1.):
            Rm = Rotation.from_rotvec(np.radians(RB.START_ROT_DEG * sg) * ax).as_matrix()
            starts.append(('start %s%+d' % ('xyz'[ai], sg * RB.START_ROT_DEG), RB.about_point(Rm, pivot_wrist) @ prior))
    results = []
    for name, Ps in starts:
        r = RB.est(vroot, depth, q, Ps, calib, cad, True)
        results.append(dict(name=name, ok=r['ok'], reason=r['reason'], inliers=r['inliers'], T=r['T']))
    acc = [np.asarray(r['T'], float) for r in results if r['ok']]
    T, why = RF.rule_r1(V, N, P, c, acc) if acc else (None, 'no_accepted_start')
    rec = dict(label=label, draw=draw_seed, t=round(t_dock, 4), reason=why, accepted_starts=len(acc), starts=len(starts),
               policy_err_mm=(dock.get('err') or {}).get('err_mm'), policy_err_deg=(dock.get('err') or {}).get('err_deg'),
               prior_offset_mm=round(float(np.linalg.norm(prior[:3, 3] - truth[:3, 3]) * 1e3), 2))
    if T is not None:
        e = S.pose_error(T, truth, Rw, POINTS)
        rec.update(origin_mm=round(float(e['origin_mm']), 4), mag_deg=round(float(e['rot']['mag_deg']), 4),
                   wrong=bool(e['origin_mm'] > S.WRONG_MM or e['rot']['mag_deg'] > S.WRONG_DEG))
    sensor.close()
    return rec


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument('--out', required=True)
    a = ap.parse_args(argv)
    if not RUNS:
        raise SystemExit('INHAND_DOCK_RUNS is empty: nothing to run')
    f_px = float(S.inhand.intrinsics(S.re_.FRAME_HW)[0, 0])
    out = dict(rows=[])
    for label, run_dir in RUNS.items():
        for draw_seed in DRAW_SEEDS:
            t0 = time.perf_counter()
            rec = run_case(label, run_dir, f_px, draw_seed)
            rec['wall_s'] = round(time.perf_counter() - t0, 1)
            out['rows'].append(rec)
            print(json.dumps(rec), flush=True)
            Path(a.out).write_text(json.dumps(out, indent=1))


if __name__ == '__main__':
    main()
