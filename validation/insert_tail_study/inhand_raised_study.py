"""DEVELOPMENT (validation/insert_tail_study/INHAND_RAISED_NOTES.md). Offline study of the existing wrist-camera in-hand
estimator in the raised, settled hold. Simulator only.

Subcommands (paths are passed on the command line; no store path is written into this file or its output notes):
  extract  --record JSON --out JSON          grasp-time prior of one seed (the policy's own accepted grasp frames) and the
                                              raise reference time. Reads the record only for these fields.
  collect  --hold DIR --prior JSON --seed N --out JSON [--instants k] [--arms A,B]
                                              renders wrist_cam frames from the hold run (WristSensor path), runs
                                              reestimate.estimate_from_sample with the noise, calibration and association arms.
                                              Truth is used ONLY to render and to score (the estimator never receives it).
  creep    --hold DIR --prior JSON --seed N --out JSON        0.5 s track of the estimate, fixed and causal prior.
  analyse  --rows JSON [--creep JSON]                         errors, acceptance, wrong clusters, pass rule (no simulation).

Environment as the bench: MUJOCO_GL=egl, OMP_NUM_THREADS=1, TRIM_ROOT, TRIM_MODELS.
"""
import argparse
import json
import os
import sys
import time
from pathlib import Path
from types import SimpleNamespace

os.environ.setdefault('MUJOCO_GL', 'egl')
os.environ.setdefault('OMP_NUM_THREADS', '1')
ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))

import mujoco as mj                                  # noqa: E402
import numpy as np                                   # noqa: E402
from scipy.spatial.transform import Rotation         # noqa: E402

from trimstack import reestimate as re_             # noqa: E402
from trimstack import inhand                         # noqa: E402
from trimstack.engine import capture_depth, hold_noise  # noqa: E402
from trimstack.policy import Sample, cad_path        # noqa: E402

SLOT = 'S15'
PART_BODY = 'part_S15'
PART_JOINT = 'part_S15_free'
HAND_BODY = 'right_wrist_yaw_link'
RAISE_SETTLE_S = 4.0                                 # settled window starts this long after the raise reference
STEREO_FLOOR_M = 0.0006
STEREO_DISP_PX = 0.08
STEREO_BASE_M = 0.07
DROPOUT = 0.05
EDGE_STEP_M = 0.02                                   # depth step that counts as an edge (edge dropout, 1 px wide)
CAL_LEVELS = {'C0': (0., 0.), 'C1': (0.1, 1.), 'C2': (0.5, 3.)}     # added wrist-camera error (deg, mm) on top of run calibration
ASSOC = {'A': False, 'B': True}                      # A sparse (default), B dense CAD association (selection 4l)
N_FRAMES = 5
FRAME_DT_S = 0.04                                    # 25 fps recorded trajectory
WRONG_MM, WRONG_DEG = 5.0, 3.0


def world_T(m, d, body):
    T = np.eye(4)
    T[:3, :3] = d.xmat[m.body(body).id].reshape(3, 3)
    T[:3, 3] = d.xpos[m.body(body).id]
    return T


def truth_of(m, d, q):
    """Wrist-to-part transform and the wrist world rotation for the state q (scoring and rendering only)."""
    d.qpos[:] = q
    mj.mj_kinematics(m, d)
    Tw = world_T(m, d, HAND_BODY)
    Tp = world_T(m, d, PART_BODY)
    return np.linalg.inv(Tw) @ Tp, Tw[:3, :3].copy()


def stereo_noise(depth, rng, f_px):
    """Stereo depth error (navigation._sensor_depth model with the wrist focal length), floor in quadrature, 5 percent
    dropout, and edge dropout (pixels within 1 px of a depth step above EDGE_STEP_M are set to zero)."""
    z = depth.astype(np.float64)
    sig = np.sqrt(STEREO_FLOOR_M ** 2 + (z ** 2 * STEREO_DISP_PX / (f_px * STEREO_BASE_M)) ** 2)
    out = z + rng.normal(0., 1., z.shape) * sig
    edge = np.zeros(z.shape, bool)
    shifts = ((0, 1), (1, 0), (0, -1), (-1, 0))
    for dv, du in shifts:
        edge |= np.abs(z - np.roll(z, (dv, du), axis=(0, 1))) > EDGE_STEP_M
    dil = edge.copy()
    for dv, du in shifts:
        dil |= np.roll(edge, (dv, du), axis=(0, 1))
    out[dil] = 0.
    out[rng.random(z.shape) < DROPOUT] = 0.
    out[out < 0.] = 0.                              # AMENDMENT 1: noise at far or sky pixels must not give negative depth
    return out.astype(np.float32)


def render(sensor, q, t, noise, rng, f_px):
    """Policy Sample at the state q with one wrist_cam depth frame. Same path as reestimate.WristSensor.sample; the noise
    model is the only difference (N0 = hold_noise, N1 = stereo_noise)."""
    sensor.d.qpos[:] = q
    sensor.d.qvel[:] = 0.
    sensor.d.time = t
    mj.mj_forward(sensor.m, sensor.d)
    depth, frame_s = capture_depth(sensor.r, sensor.d, 'wrist_cam')
    depth = hold_noise(depth, rng) if noise == 'N0' else stereo_noise(depth, rng, f_px)
    sample = Sample(t=round(float(t), 6), joints=np.array(q[7:50], float), rates=np.zeros(43), gyro=np.zeros(3),
                    accel=np.zeros(3), tactile=None, wrist_depth=depth, wrist_frame_s=frame_s)
    return sample, float(frame_s)


def perturb_calibration(cal, level_deg, level_mm, rng):
    """Calibration with an added rigid error (random axis and direction per draw). Covariance is kept as recorded."""
    if level_deg == 0.:
        return dict(X=np.asarray(cal['X'], float).copy(), cov=cal['cov'])
    axis = rng.normal(size=3)
    axis /= np.linalg.norm(axis)
    E = np.eye(4)
    E[:3, :3] = Rotation.from_rotvec(np.radians(level_deg) * axis).as_matrix()
    tdir = rng.normal(size=3)
    E[:3, 3] = level_mm * 1e-3 * tdir / np.linalg.norm(tdir)
    return dict(X=np.asarray(cal['X'], float) @ E, cov=cal['cov'])


def estimate(sample, vroot, prior, calib, assoc):
    t0, c0 = time.perf_counter(), time.process_time()
    est = re_.estimate_from_sample(sample, vroot, prior, calib, dense_assoc=assoc)
    wall, cpu = time.perf_counter() - t0, time.process_time() - c0
    T = est.get('T_wrist_part') if est.get('ok') else None
    return dict(ok=bool(est.get('ok')), reason=est.get('reason'), inliers=est.get('inliers'),
                inlier_fraction=inhand.finite_or_none(est.get('inlier_fraction')),
                residual_mm=inhand.finite_or_none(est.get('residual_mm')),
                sigma_t_mm=inhand.finite_or_none(est.get('sigma_t_mm')),
                sigma_r_deg=inhand.finite_or_none(est.get('sigma_r_deg')),
                T=None if T is None else np.asarray(T, float).round(8).tolist(),
                sec_wall=round(wall, 3), sec_cpu=round(cpu, 3))


def mean_T(Ts):
    return re_.mean_pose(Ts)


def load_prior(path):
    return json.loads(Path(path).read_text())


def cmd_extract(a):
    rec = json.loads(Path(a.record).read_text())
    g = rec['grasp_estimate']
    poses = [np.asarray(f['registration']['pose'], float) for f in g['frames'] if f.get('ok') and f.get('registration', {}).get('pose')]
    if not poses:
        raise SystemExit('no accepted grasp-time frames in the record')
    prior = mean_T(poses)
    cand = None
    out = dict(seed=int(rec['seed']), hold_run=str(rec['hold_run']), ref_t=float(rec['in_hand']['reference_t']),
               prior=prior.round(8).tolist(), grasp_frames=len(poses), grasp_fusion=g.get('fusion'),
               grasp_dense=bool(g['frames'][0].get('dense_assoc')), grasp_spread_mm=float(np.max(np.linalg.norm(
                   np.array([p[:3, 3] for p in poses]) - prior[:3, 3], axis=1)) * 1e3))
    Path(a.out).write_text(json.dumps(out, indent=1))
    print(json.dumps({k: v for k, v in out.items() if k != 'prior'}))


def settled_window(traj, ref_t):
    times = np.asarray(traj['time'], float)
    phase = np.asarray(traj['phase']).astype(str)
    hold = np.where(phase == 'hold for visual check')[0]
    if hold.size == 0:
        raise SystemExit('no hold phase in the trajectory')
    # AMENDMENT 1 (2026-12-22, before the scored run): the window starts no earlier than the first hold-phase sample.
    t0 = max(ref_t + RAISE_SETTLE_S, float(times[hold[0]]))
    t1 = float(times[hold[-1]])
    if t0 > t1 - 0.2:
        raise SystemExit('settled window empty')
    return t0, t1, times


def sensor_setup(hold):
    vroot = Path(hold) / 'wrist_root'
    sensor = re_.WristSensor(vroot)
    cal = re_.calibration_for(vroot, Path(hold) / 'inhand_calibration.json')
    f_px = float(inhand.intrinsics(re_.FRAME_HW)[0, 0])
    return vroot, sensor, cal, f_px


def cmd_collect(a):
    hold = Path(a.hold)
    prior_rec = load_prior(a.prior)
    prior = np.asarray(prior_rec['prior'], float)
    traj = np.load(hold / 'trajectory.npz', allow_pickle=True)
    qpos_all = np.asarray(traj['qpos'], float)
    t0, t1, times = settled_window(traj, prior_rec['ref_t'])
    if a.instants == 8:
        inst_t = [t0 + k for k in range(8) if t0 + k <= t1 - 0.2]
    else:
        inst_t = list(np.linspace(t0, t1 - 0.2, a.instants))
    vroot, sensor, cal0, f_px = sensor_setup(hold)
    if qpos_all.shape[1] != sensor.m.nq:
        raise SystemExit('trajectory state size %d differs from the wrist model %d' % (qpos_all.shape[1], sensor.m.nq))
    arms = a.arms.split(',') if a.arms else list(ASSOC)
    rows = []
    for k, t in enumerate(inst_t):
        i = int(np.argmin(np.abs(times - t)))
        if i + N_FRAMES > len(times):
            continue
        for noise in ('N0', 'N1'):
            for j in range(N_FRAMES):
                q = qpos_all[i + j]
                T_t, Rw = truth_of(sensor.m, sensor.d, q)
                rng = np.random.default_rng([int(a.seed), int(round(t * 1000)), 1 if noise == 'N1' else 0, j])
                sample, frame_s = render(sensor, q, float(times[i + j]), noise, rng, f_px)
                for cal_name, (dg, mm) in CAL_LEVELS.items():
                    crng = np.random.default_rng([int(a.seed), int(round(t * 1000)), 7, ord(cal_name[1])])
                    calib = perturb_calibration(cal0, dg, mm, crng)
                    for arm in arms:
                        est = estimate(sample, vroot, prior, calib, ASSOC[arm])
                        rows.append(dict(seed=int(a.seed), t_inst=round(float(t), 4), i_inst=int(k), frame=j,
                                         t_frame=round(float(times[i + j]), 4), noise=noise, cal=cal_name, assoc=arm,
                                         truth=T_t.round(8).tolist(), Rw=Rw.round(8).tolist(),
                                         prior=prior.round(8).tolist(), prior_truth_mm=float(np.linalg.norm(
                                             prior[:3, 3] - T_t[:3, 3]) * 1e3),
                                         prior_truth_deg=float(np.degrees(np.linalg.norm(Rotation.from_matrix(
                                             prior[:3, :3].T @ T_t[:3, :3]).as_rotvec()))),
                                         est=est))
                        print('inst %.2f frame %d %s %s %s ok=%s %s wall %.2f' % (t, j, noise, cal_name, arm, est['ok'],
                                                                                  est['reason'], est['sec_wall']), flush=True)
        pts = {n: v.tolist() for n, v in part_points(vroot).items() if n != 'axis'}
        Path(a.out).write_text(json.dumps(dict(meta=dict(seed=int(a.seed), instants=[round(float(x), 4) for x in inst_t],
                                                        f_px=f_px, arms=arms, pts=pts,
                                                        done_instants=k + 1), rows=rows)))
    sensor.close()


def cmd_creep(a):
    hold = Path(a.hold)
    prior_rec = load_prior(a.prior)
    prior0 = np.asarray(prior_rec['prior'], float)
    traj = np.load(hold / 'trajectory.npz', allow_pickle=True)
    qpos_all = np.asarray(traj['qpos'], float)
    t0, t1, times = settled_window(traj, prior_rec['ref_t'])
    vroot, sensor, cal0, f_px = sensor_setup(hold)
    inst_t = np.arange(t0, t1 - 0.2 + 1e-9, 0.5)
    out = dict(meta=dict(seed=int(a.seed), window=[round(float(t0), 3), round(float(t1), 3)], step_s=0.5, frames=3),
               fixed=[], causal=[])
    calib = dict(X=cal0['X'], cov=cal0['cov'])
    causal_prior = prior0.copy()
    for t in inst_t:
        i = int(np.argmin(np.abs(times - t)))
        q = qpos_all[i]
        T_t, Rw = truth_of(sensor.m, sensor.d, q)
        ests_fixed, ests_causal = [], []
        for j in range(3):
            rng = np.random.default_rng([int(a.seed), int(round(t * 1000)), 0, j, 99])
            sample, _ = render(sensor, qpos_all[i + j], float(times[i + j]), 'N0', rng, f_px)
            # AMENDMENT 1: the creep track uses the dense association (arm B); the sparse arm refuses at the hold.
            ef = estimate(sample, vroot, prior0, calib, True)
            ec = estimate(sample, vroot, causal_prior, calib, True)
            ests_fixed.append(ef)
            ests_causal.append(ec)
        for name, ests, store in (('fixed', ests_fixed, out['fixed']), ('causal', ests_causal, out['causal'])):
            acc = [np.asarray(e['T'], float) for e in ests if e['ok']]
            Te = mean_T(acc) if acc else None
            store.append(dict(t=round(float(t), 4), truth=T_t.round(8).tolist(), Rw=Rw.round(8).tolist(),
                              accepted=len(acc), est=None if Te is None else Te.round(8).tolist(),
                              reasons=[e['reason'] for e in ests]))
        if acc_c := [np.asarray(e['T'], float) for e in ests_causal if e['ok']]:
            causal_prior = mean_T(acc_c)
        print('t %.2f fixed acc %d causal acc %d' % (t, out['fixed'][-1]['accepted'], out['causal'][-1]['accepted']), flush=True)
    Path(a.out).write_text(json.dumps(out))
    sensor.close()


def part_points(vroot):
    """Part-frame reference points: origin and the two extremes of the part's longest principal axis (CAD vertices)."""
    V, _, _ = inhand._cad(cad_path(vroot, SLOT))
    c = V.mean(axis=0)
    _, _, vt = np.linalg.svd(V - c, full_matrices=False)
    ax = vt[0]
    s = (V - c) @ ax
    return {'origin': np.zeros(3), 'end_lo': c + ax * s.min(), 'end_hi': c + ax * s.max(), 'axis': ax}


def pose_error(Te, Tt, Rw, pts):
    """Errors at the three points in the part frame and in the rack (world-aligned) directions, plus rotation per part axis
    and world roll, pitch, yaw. Te, Tt are wrist-to-part; Rw is the wrist world rotation at the truth instant."""
    Rwp = Rw @ Tt[:3, :3]
    out = {}
    for name in ('origin', 'end_lo', 'end_hi'):
        r = np.append(pts[name], 1.)
        d_w = (Te @ r)[:3] - (Tt @ r)[:3]                  # wrist-frame difference of the same part point
        # AMENDMENT 1 (analysis only): reported in mm (the poses are in metres)
        out[name] = dict(part=(Tt[:3, :3].T @ d_w * 1e3).tolist(), rack=(Rw @ d_w * 1e3).tolist())
    dR = Tt[:3, :3].T @ Te[:3, :3]
    rv_part = Rotation.from_matrix(dR).as_rotvec()
    rv_world = Rotation.from_matrix(Rwp @ dR @ Rwp.T).as_rotvec()
    out['rot'] = dict(part_deg=np.degrees(rv_part).tolist(), world_deg=np.degrees(rv_world).tolist(),
                      mag_deg=float(np.degrees(np.linalg.norm(rv_part))))
    out['origin_mm'] = float(np.linalg.norm((Te @ np.append(pts['origin'], 1.))[:3] - (Tt @ np.append(pts['origin'], 1.))[:3]) * 1e3)
    return out


def fuse(frames_est, k):
    acc = [np.asarray(e['T'], float) for e in frames_est[:k] if e['ok']]
    return (mean_T(acc) if acc else None), len(acc)


def cmd_analyse(a):
    """Merge the collect files (one per seed) and score every arm at 1, 3 and 5 frames."""
    rows, pts = [], {}
    for path in a.rows:
        doc = json.loads(Path(path).read_text())
        rows += doc['rows']
        pts[int(doc['meta']['seed'])] = {k: np.asarray(v, float) for k, v in doc['meta']['pts'].items()}
    groups = {}
    for r in rows:
        groups.setdefault((r['seed'], r['t_inst'], r['noise'], r['cal'], r['assoc']), {})[r['frame']] = r
    summary, errs_out = {}, []
    for key, fr in groups.items():
        seed, t, noise, cal, assoc = key
        Tt = np.asarray(fr[0]['truth'], float)
        Rw = np.asarray(fr[0]['Rw'], float)
        for k in (1, 3, 5):
            ests = [fr[j]['est'] for j in range(k)]
            Te, _ = fuse(ests, k)
            arm = (noise, cal, assoc, k)
            s = summary.setdefault(arm, dict(n=0, accepted=0, wrong=0, reasons={}, origin_mm=[], part={}, rack={}, rot_part={},
                                             rot_world={}))
            s['n'] += 1
            for j in range(k):
                rsn = ests[j]['reason'] or ('ok' if ests[j]['ok'] else 'none')
                s['reasons'][rsn] = s['reasons'].get(rsn, 0) + 1
                if ests[j]['ok']:
                    # AMENDMENT 1: per-frame wrong clusters, so an averaged result cannot hide a bad frame
                    Tf = np.asarray(ests[j]['T'], float)
                    ef = pose_error(Tf, Tt, Rw, pts[seed])
                    s['frames_ok'] = s.get('frames_ok', 0) + 1
                    s['frames_wrong'] = s.get('frames_wrong', 0) + int(ef['origin_mm'] > WRONG_MM or ef['rot']['mag_deg'] > WRONG_DEG)
            if Te is None:
                continue
            s['accepted'] += 1
            e = pose_error(Te, Tt, Rw, pts[seed])
            wrong = e['origin_mm'] > WRONG_MM or e['rot']['mag_deg'] > WRONG_DEG
            s['wrong'] += int(wrong)
            for name in ('origin', 'end_lo', 'end_hi'):
                for frame in ('part', 'rack'):
                    s[frame].setdefault(name, []).append(e[name][frame])
            s['rot_part'].setdefault('v', []).append(e['rot']['part_deg'])
            s['rot_world'].setdefault('v', []).append(e['rot']['world_deg'])
            errs_out.append(dict(arm=list(arm), seed=seed, t=t, origin_mm=round(e['origin_mm'], 3), mag_deg=round(e['rot']['mag_deg'], 3), wrong=bool(wrong)))
        pr = fr[0]
        summary[(noise, cal, assoc, 1)]['prior_mm'] = summary[(noise, cal, assoc, 1)].get('prior_mm', []) + [pr['prior_truth_mm']]
        summary[(noise, cal, assoc, 1)]['prior_deg'] = summary[(noise, cal, assoc, 1)].get('prior_deg', []) + [pr['prior_truth_deg']]

    def stats(v):
        v = np.abs(np.asarray(v, float))
        if v.size == 0:
            return None
        return dict(p50=round(float(np.percentile(v, 50)), 3), p95=round(float(np.percentile(v, 95)), 3), max=round(float(v.max()), 3))

    lines = []
    for arm in sorted(summary):
        s = summary[arm]
        n = s['n']
        rec = dict(noise=arm[0], cal=arm[1], assoc=arm[2], frames=arm[3], instants=n, accepted=s['accepted'],
                   accept_share=round(s['accepted'] / max(n, 1), 3), wrong=s['wrong'], reasons=s['reasons'],
                   frames_ok=s.get('frames_ok', 0), frames_wrong=s.get('frames_wrong', 0))
        if 'prior_mm' in s:
            rec['prior_truth_mm'] = stats(s['prior_mm'])
            rec['prior_truth_deg'] = stats(s['prior_deg'])
        for frame in ('part', 'rack'):
            rec[frame] = {name: [stats([row[c] for row in s[frame][name]]) for c in range(3)] for name in s[frame]} if s[frame] else {}
        rec['rot_part_deg'] = [stats([row[c] for row in s['rot_part']['v']]) for c in range(3)] if s['rot_part'] else None
        rec['rot_world_deg'] = [stats([row[c] for row in s['rot_world']['v']]) for c in range(3)] if s['rot_world'] else None
        lines.append(rec)
    out = dict(arms=lines, per_instant=errs_out)
    Path(a.out).write_text(json.dumps(out, indent=1))
    print('wrote', a.out, 'arms', len(lines))


def main(argv=None):
    ap = argparse.ArgumentParser()
    sub = ap.add_subparsers(dest='cmd', required=True)
    e = sub.add_parser('extract'); e.add_argument('--record', required=True); e.add_argument('--out', required=True)
    c = sub.add_parser('collect'); c.add_argument('--hold', required=True); c.add_argument('--prior', required=True)
    c.add_argument('--seed', type=int, required=True); c.add_argument('--out', required=True)
    c.add_argument('--instants', type=int, default=8); c.add_argument('--arms', default='')
    k = sub.add_parser('creep'); k.add_argument('--hold', required=True); k.add_argument('--prior', required=True)
    k.add_argument('--seed', type=int, required=True); k.add_argument('--out', required=True)
    s = sub.add_parser('analyse'); s.add_argument('--rows', required=True, nargs='+'); s.add_argument('--out', required=True)
    a = ap.parse_args(argv)
    {'extract': cmd_extract, 'collect': cmd_collect, 'creep': cmd_creep, 'analyse': cmd_analyse}[a.cmd](a)


if __name__ == '__main__':
    main()
