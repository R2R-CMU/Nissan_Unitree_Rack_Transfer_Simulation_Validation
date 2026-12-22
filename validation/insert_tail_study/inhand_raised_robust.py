"""DEVELOPMENT (validation/insert_tail_study/INHAND_RAISED_NOTES.md, "Follow-up 2"). Robustness of the registration to
a wrong prior, with a multi-start remedy about the grip pivot. Offline, simulator only. Truth is used only to render
(N1 noise frame) and to score; the estimator and the remedy receive the frame, the run calibration, the grasp prior, the
grip point G (policy knowledge from the grasp library) and the CAD path.

Modes:
  fastcheck  reference against fast=True on the grasp prior, all settled instants of the three seeds.
  remedy     24 capture cases about G x 7 starts per case, all instants. Outcomes are scored against truth.

Usage: python -B inhand_raised_robust.py --mode fastcheck|remedy --out JSON [--fast]
"""
import argparse
import json
import os
import sys
import time
from pathlib import Path

os.environ.setdefault('MUJOCO_GL', 'egl')
os.environ.setdefault('OMP_NUM_THREADS', '1')
HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE.parents[1]))

import numpy as np                                    # noqa: E402
from scipy.spatial.transform import Rotation          # noqa: E402

import inhand_raised_study as S                       # noqa: E402
from trimstack import inhand                          # noqa: E402
from trimstack.engine import capture_depth            # noqa: E402

G_PART_MM = np.array([-175., -30., -3.])              # grip pivot in the part frame (grasp library, policy knowledge)
ROT_LEVELS = (5., 10., 15., 20., 25.)
TRANS_LEVELS = (15., 30., 45.)
START_ROT_DEG = 15.
# Local run locations are read from the environment, never written here:
#   INHAND_RAISED_RUNS    JSON object {"<seed>": "<hold run directory>", ...} for seeds 9312, 7, 9001
#   INHAND_RAISED_SCRATCH scratch directory holding prior_<seed>.json (grasp-time prior records)
_RUNS = json.loads(os.environ.get('INHAND_RAISED_RUNS', '{}'))
SCRATCH = Path(os.environ.get('INHAND_RAISED_SCRATCH', '.'))
SEEDS = (
    # (seed, hold run directory, prior json, instants rule)
    (9312, _RUNS.get('9312', ''), 'prior_9312.json', 8),
    (7, _RUNS.get('7', ''), 'prior_7.json', 4),
    (9001, _RUNS.get('9001', ''), 'prior_9001.json', 4),
)


def instants_for(traj, prior_rec, n):
    """The same instant rule as the collect run (inhand_raised_study.cmd_collect)."""
    t0, t1, times = S.settled_window(traj, prior_rec['ref_t'])
    if n == 8:
        inst = [t0 + k for k in range(8) if t0 + k <= t1 - 0.2]
    else:
        inst = list(np.linspace(t0, t1 - 0.2, n))
    return inst, times


def n1_frame(sensor, q, t, seed, t_inst, f_px):
    """One stereo-noise (N1) frame, rng as in the collect run (noise N1, frame 0)."""
    import mujoco as mj
    sensor.d.qpos[:] = q
    sensor.d.qvel[:] = 0.
    sensor.d.time = t
    mj.mj_forward(sensor.m, sensor.d)
    depth, frame_s = capture_depth(sensor.r, sensor.d, 'wrist_cam')
    rng = np.random.default_rng([int(seed), int(round(t_inst * 1000)), 1, 0])
    depth = S.stereo_noise(depth, rng, f_px)
    return depth, float(frame_s)


def est(vroot, depth, q, prior, calib, cad, fast):
    t0, c0 = time.perf_counter(), time.process_time()
    r = inhand.estimate_in_hand(vroot, 'wrist_cam', depth, np.asarray(q[7:50], float), prior, cad, 0.0,
                                calibration=calib, selection='4l', fast=fast)
    wall, cpu = time.perf_counter() - t0, time.process_time() - c0
    ok = bool(r.get('ok')) and r.get('T_wrist_part') is not None
    return dict(ok=ok, reason=r.get('reason'), inliers=r.get('inliers'),
                T=None if not ok else np.asarray(r['T_wrist_part'], float), wall=wall, cpu=cpu)


def about_point(R, p):
    """Rotation R about the wrist-frame point p, as a homogeneous transform."""
    E = np.eye(4)
    E[:3, :3] = R
    Tp, Tm = np.eye(4), np.eye(4)
    Tp[:3, 3], Tm[:3, 3] = p, -p
    return Tp @ E @ Tm


def remedy_select(results):
    """Choose the accepted start with the most inliers. Refuse when another accepted start with at least 90 percent of
    the best inliers differs from it by more than 2 mm or 1 deg."""
    acc = [r for r in results if r['ok']]
    if not acc:
        return None, 'no accepted start'
    best = max(acc, key=lambda r: r['inliers'] or 0)
    for r in acc:
        if r is best:
            continue
        if (r['inliers'] or 0) < 0.9 * (best['inliers'] or 0):
            continue
        dmm = np.linalg.norm(r['T'][:3, 3] - best['T'][:3, 3]) * 1e3
        dd = np.degrees(np.linalg.norm(Rotation.from_matrix(best['T'][:3, :3].T @ r['T'][:3, :3]).as_rotvec()))
        if dmm > 2.0 or dd > 1.0:
            return None, 'pivot_ambiguous'
    return best, 'ok'


def cases_about_G(pivot_wrist):
    """Capture cases: rotations about the grip point (wrist frame) and translations along the wrist axes."""
    cases = []
    for ai, ax in enumerate(np.eye(3)):
        for lv in ROT_LEVELS:
            cases.append(('rot%s %d deg about G' % ('xyz'[ai], lv),
                          about_point(Rotation.from_rotvec(np.radians(lv) * ax).as_matrix(), pivot_wrist), 'rot'))
    for ai, ax in enumerate(np.eye(3)):
        for lv in TRANS_LEVELS:
            Tt = np.eye(4)
            Tt[:3, 3] = ax * lv * 1e-3
            cases.append(('trans%s %d mm' % ('xyz'[ai], lv), Tt, 'trans'))
    return cases


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument('--mode', required=True, choices=('fastcheck', 'remedy'))
    ap.add_argument('--out', required=True)
    ap.add_argument('--fast', action='store_true')
    a = ap.parse_args(argv)
    out = dict(mode=a.mode, fast=bool(a.fast), instants=[], rows=[])
    for seed, hold, prior_json, n in SEEDS:
        hold = Path(hold)
        vroot = hold / 'wrist_root'
        prior_rec = json.loads((SCRATCH / prior_json).read_text())
        prior0 = np.asarray(prior_rec['prior'], float)
        traj = np.load(hold / 'trajectory.npz', allow_pickle=True)
        qall = np.asarray(traj['qpos'], float)
        inst, times = instants_for(traj, prior_rec, n)
        sensor = S.re_.WristSensor(vroot)
        cal0 = S.re_.calibration_for(vroot, hold / 'inhand_calibration.json')
        calib = dict(X=cal0['X'], cov=cal0['cov'])
        cad = S.cad_path(vroot, S.SLOT)
        POINTS = S.part_points(vroot)
        f_px = float(S.inhand.intrinsics(S.re_.FRAME_HW)[0, 0])
        pivot_wrist = prior0 @ np.append(G_PART_MM * 1e-3, 1.)
        pivot_wrist = pivot_wrist[:3]
        for t in inst:
            i = int(np.argmin(np.abs(times - t)))
            q = qall[i]
            truth, Rw = S.truth_of(sensor.m, sensor.d, q)
            depth, _ = n1_frame(sensor, q, float(times[i]), seed, t, f_px)
            if a.mode == 'fastcheck':
                ref = est(vroot, depth, q, prior0, calib, cad, False)
                fst = est(vroot, depth, q, prior0, calib, cad, True)
                same = ref['ok'] == fst['ok'] and ref['reason'] == fst['reason']
                dmm = dd = None
                if ref['ok'] and fst['ok']:
                    dmm = float(np.linalg.norm(ref['T'][:3, 3] - fst['T'][:3, 3]) * 1e3)
                    dd = float(np.degrees(np.linalg.norm(Rotation.from_matrix(ref['T'][:3, :3].T @ fst['T'][:3, :3]).as_rotvec())))
                rec = dict(seed=seed, t=round(float(t), 4), same_decision=same, dmm=dmm, ddeg=dd,
                           ref_wall=round(ref['wall'], 2), fast_wall=round(fst['wall'], 2),
                           within=bool(same and (dmm is None or (dmm <= 0.2 and dd <= 0.05))))
                print(json.dumps(rec), flush=True)
                out['rows'].append(rec)
            else:
                for label, Tcase, kind in cases_about_G(pivot_wrist):
                    P = Tcase @ prior0
                    starts = [('start 0', P)]
                    for ai, ax in enumerate(np.eye(3)):
                        for sg in (-1., 1.):
                            R = Rotation.from_rotvec(np.radians(START_ROT_DEG * sg) * ax).as_matrix()
                            starts.append(('start %s%+d' % ('xyz'[ai], sg * START_ROT_DEG), about_point(R, pivot_wrist) @ P))
                    results = []
                    for name, Ps in starts:
                        r = est(vroot, depth, q, Ps, calib, cad, a.fast)
                        r['name'] = name
                        results.append(r)
                    best, why = remedy_select(results)
                    rec = dict(seed=seed, t=round(float(t), 4), case=label, reason=why,
                               prior_offset_mm=round(float(np.linalg.norm(P[:3, 3] - truth[:3, 3]) * 1e3), 2),
                               accepted_starts=sum(1 for r in results if r['ok']), starts=len(results))
                    if best is not None:
                        e = S.pose_error(best['T'], truth, Rw, POINTS)
                        rec.update(origin_mm=round(float(e['origin_mm']), 4), mag_deg=round(float(e['rot']['mag_deg']), 4),
                                   wrong=bool(e['origin_mm'] > S.WRONG_MM or e['rot']['mag_deg'] > S.WRONG_DEG))
                    print(json.dumps(rec), flush=True)
                    out['rows'].append(rec)
                    Path(a.out).write_text(json.dumps(out))
        sensor.close()
        out['instants'].append(dict(seed=seed, n=len(inst)))
    Path(a.out).write_text(json.dumps(out))


if __name__ == '__main__':
    main()
