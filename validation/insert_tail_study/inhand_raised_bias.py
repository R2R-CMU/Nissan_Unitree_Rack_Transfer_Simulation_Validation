"""DEVELOPMENT (validation/insert_tail_study/INHAND_RAISED_NOTES.md, section "Follow-up pre-registration"). Cause tests for
the height bias, the capture range of the registration, and the fast-variant timing. Simulator only, offline.

  bias      noise-free depth, seed 9312 hold, instants 11.54 / 14.04 / 17.04 s, dense association:
            T0 run calibration; T1 true camera (evaluation-only diagnostic); T2 true prior (diagnostic only);
            T3 principal point +0.5 px (monkeypatched intrinsics in this process only).
  range     noise-free frame at 14.04 s, prior perturbed about the wrist axes through the prior origin (rotation 5 to 25 deg,
            translation 15 to 45 mm along each wrist axis); accepted and within 5 mm / 3 deg of truth counts as in range.
  fast      estimate_in_hand(..., fast=True) against the reference path on the T1 frames: same decision and pose?, wall time.

Truth is used only to render (the true-camera and true-prior arms are labelled diagnostics) and to score.
Usage: python -B inhand_raised_bias.py --hold DIR --prior JSON --out JSON [--modes bias,range,fast]
"""
import argparse
import json
import os
import sys
import time
from pathlib import Path
from unittest import mock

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

INSTANTS = (11.54, 14.04, 17.04)
RANGE_INSTANT = 14.04
ROT_LEVELS = (5., 10., 15., 20., 25.)
TRANS_LEVELS = (15., 30., 45.)


def true_camera(sensor, q):
    """Render camera pose in the wrist frame from the model (the same convention as inhand._fk)."""
    m, d = sensor.m, sensor.d
    d.qpos[:] = q
    import mujoco as mj
    mj.mj_forward(m, d)
    cam = d.cam('wrist_cam')
    Tw = S.world_T(m, d, S.HAND_BODY)
    Tc = np.eye(4)
    Tc[:3, :3] = cam.xmat.reshape(3, 3) @ np.diag([1., -1., -1.])
    Tc[:3, 3] = cam.xpos
    return np.linalg.inv(Tw) @ Tc


def noise_free(sensor, q, t, f_px):
    sensor.d.qpos[:] = q
    sensor.d.qvel[:] = 0.
    sensor.d.time = t
    import mujoco as mj
    mj.mj_forward(sensor.m, sensor.d)
    depth, frame_s = capture_depth(sensor.r, sensor.d, 'wrist_cam')
    return _sample(q, t, depth, frame_s)


def _sample(q, t, depth, frame_s):
    from trimstack.policy import Sample
    return Sample(t=round(float(t), 6), joints=np.array(q[7:50], float), rates=np.zeros(43), gyro=np.zeros(3),
                  accel=np.zeros(3), tactile=None, wrist_depth=depth, wrist_frame_s=frame_s)


def run_one(vroot, sample, prior, calib, truth, Rw, label):
    t0, c0 = time.perf_counter(), time.process_time()
    est = S.re_.estimate_from_sample(sample, vroot, prior, calib, dense_assoc=True)
    wall, cpu = time.perf_counter() - t0, time.process_time() - c0
    rec = dict(label=label, ok=bool(est.get('ok')), reason=est.get('reason'), sec_wall=round(wall, 2), sec_cpu=round(cpu, 2))
    if est.get('ok'):
        T = np.asarray(est['T_wrist_part'], float)
        e = S.pose_error(T, truth, Rw, POINTS)
        rec.update(origin_mm=round(e['origin_mm'], 4), rack_origin_mm=[round(x, 4) for x in e['origin']['rack']],
                   rot_world_deg=[round(x, 4) for x in e['rot']['world_deg']], mag_deg=round(e['rot']['mag_deg'], 4),
                   wrong=bool(e['origin_mm'] > S.WRONG_MM or e['rot']['mag_deg'] > S.WRONG_DEG))
    return rec


POINTS = None


def cmd(a):
    global POINTS
    hold = Path(a.hold)
    vroot = hold / 'wrist_root'
    prior_rec = json.loads(Path(a.prior).read_text())
    prior0 = np.asarray(prior_rec['prior'], float)
    traj = np.load(hold / 'trajectory.npz', allow_pickle=True)
    qall = np.asarray(traj['qpos'], float)
    times = np.asarray(traj['time'], float)
    sensor = S.re_.WristSensor(vroot)
    cal0 = S.re_.calibration_for(vroot, hold / 'inhand_calibration.json')
    POINTS = S.part_points(vroot)
    f_px = float(inhand.intrinsics(S.re_.FRAME_HW)[0, 0])
    X_true = true_camera(sensor, qall[int(np.argmin(np.abs(times - INSTANTS[0])))])
    calib_true = dict(X=X_true, cov=cal0['cov'])
    out = dict(meta=dict(seed=9312, X_true_mm=(X_true[:3, 3] * 1e3).round(3).tolist(),
                         X_cal_mm=(np.asarray(cal0['X'])[:3, 3] * 1e3).round(3).tolist()), bias=[], range=[], fast=[])
    modes = a.modes.split(',')
    if 'bias' in modes:
        for t in INSTANTS:
            i = int(np.argmin(np.abs(times - t)))
            q = qall[i]
            truth, Rw = S.truth_of(sensor.m, sensor.d, q)
            sample = noise_free(sensor, q, float(times[i]), f_px)
            rows = [run_one(vroot, sample, prior0, cal0, truth, Rw, 'T0 run calibration'),
                    run_one(vroot, sample, prior0, calib_true, truth, Rw, 'T1 true camera (diagnostic)'),
                    run_one(vroot, sample, truth, calib_true, truth, Rw, 'T2 true camera and true prior (diagnostic)')]
            with mock.patch.object(inhand, 'intrinsics', lambda hw, fovy=42, _o=inhand.intrinsics: _shift(_o(hw, fovy))):
                rows.append(run_one(vroot, sample, prior0, cal0, truth, Rw, 'T3 principal point +0.5 px'))
            for r in rows:
                r['t'] = t
                print(json.dumps(r), flush=True)
            out['bias'] += rows
            Path(a.out).write_text(json.dumps(out, indent=1))
    if 'range' in modes:
        i = int(np.argmin(np.abs(times - RANGE_INSTANT)))
        q = qall[i]
        truth, Rw = S.truth_of(sensor.m, sensor.d, q)
        sample = noise_free(sensor, q, float(times[i]), f_px)
        p0 = prior0[:3, 3]
        cases = []
        for ax_i, ax in enumerate(np.eye(3)):
            for lv in ROT_LEVELS:
                E = np.eye(4)
                E[:3, :3] = Rotation.from_rotvec(np.radians(lv) * ax).as_matrix()
                # rotation about the prior origin, in the wrist frame (prior maps part to wrist)
                P = _about(E, p0) @ prior0
                cases.append(('rot%s %d deg' % ('xyz'[ax_i], lv), P))
            for lv in TRANS_LEVELS:
                Tt = np.eye(4)
                Tt[:3, 3] = ax * lv * 1e-3
                cases.append(('trans%s %d mm' % ('xyz'[ax_i], lv), Tt @ prior0))
        for label, P in cases:
            r = run_one(vroot, sample, P, cal0, truth, Rw, label)
            r['prior_offset_mm'] = round(float(np.linalg.norm(P[:3, 3] - truth[:3, 3]) * 1e3), 2)
            print(json.dumps(r), flush=True)
            out['range'].append(r)
            Path(a.out).write_text(json.dumps(out, indent=1))
    if 'fast' in modes:
        for t in INSTANTS:
            i = int(np.argmin(np.abs(times - t)))
            q = qall[i]
            truth, Rw = S.truth_of(sensor.m, sensor.d, q)
            sample = noise_free(sensor, q, float(times[i]), f_px)
            ref = run_one(vroot, sample, prior0, calib_true, truth, Rw, 'reference')
            t0 = time.perf_counter()
            fast = inhand.estimate_in_hand(vroot, 'wrist_cam', sample.wrist_depth, sample.joints, prior0,
                                           S.cad_path(vroot, S.SLOT), 0.0, calibration=calib_true, selection='4l', fast=True)
            wall = time.perf_counter() - t0
            same = bool(fast.get('ok')) == ref['ok'] and fast.get('reason') == ref['reason']
            same_pose = None
            if ref['ok'] and fast.get('ok'):
                same_pose = bool(np.allclose(np.asarray(fast['T_wrist_part'], float), np.asarray(
                    S.re_.estimate_from_sample(sample, vroot, prior0, calib_true, dense_assoc=True)['T_wrist_part'], float), atol=1e-9))
            rec = dict(t=t, ref_ok=ref['ok'], fast_ok=bool(fast.get('ok')), same_decision=same, same_pose=same_pose,
                       ref_wall_s=ref['sec_wall'], fast_wall_s=round(wall, 2))
            print(json.dumps(rec), flush=True)
            out['fast'].append(rec)
            Path(a.out).write_text(json.dumps(out, indent=1))
    sensor.close()


def _about(E, p0):
    """Rotation E about the point p0 (4x4 homogeneous)."""
    Tp = np.eye(4)
    Tp[:3, 3] = p0
    Tm = np.eye(4)
    Tm[:3, 3] = -p0
    return Tp @ E @ Tm


def _shift(K):
    K = np.array(K, float)
    K[0, 2] += 0.5
    K[1, 2] += 0.5
    return K


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument('--hold', required=True)
    ap.add_argument('--prior', required=True)
    ap.add_argument('--out', required=True)
    ap.add_argument('--modes', default='bias,range,fast')
    cmd(ap.parse_args(argv))


if __name__ == '__main__':
    main()
