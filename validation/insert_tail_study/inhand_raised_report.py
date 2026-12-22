"""DEVELOPMENT (validation/insert_tail_study/INHAND_RAISED_NOTES.md). Reporting for inhand_raised_study.py. No estimator
call happens here.

  creep     --creep JSON [--out JSON]        track of the repeated 0.5 s estimates against the truth displacement
  info      --hold DIR --prior JSON --cal-from DIR --out JSON --times a,b,c
                                              information-limited covariance of one frame at the truth pose (point-to-plane
                                              Jacobian over the visible CAD samples, depth sigma per point from the stereo
                                              model), in rack (world-aligned) directions. Truth is used to place the CAD;
                                              nothing here feeds an estimate.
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

import numpy as np                                   # noqa: E402
from scipy.spatial.transform import Rotation         # noqa: E402

import inhand_raised_study as S                      # noqa: E402
from trimstack import inhand                         # noqa: E402
from trimstack.policy import cad_path                # noqa: E402


def rv_deg(R):
    return np.degrees(Rotation.from_matrix(R).as_rotvec())


def cmd_creep(a):
    doc = json.loads(Path(a.creep).read_text())
    out = {}
    for name in ('fixed', 'causal'):
        rows = [r for r in doc[name] if r['est'] is not None]
        if len(rows) < 2:
            out[name] = dict(note='fewer than two accepted estimates', accepted=len(rows))
            continue
        T0t = np.asarray(doc[name][0]['truth'], float)
        first = rows[0]
        T0e = np.asarray(first['est'], float)
        track_mm, track_deg, step_mm_s = [], [], []
        prev_t = None
        for r in rows:
            Tt = np.asarray(r['truth'], float)
            Te = np.asarray(r['est'], float)
            dt_t = (Tt[:3, 3] - T0t[:3, 3]) * 1e3
            de_t = (Te[:3, 3] - T0e[:3, 3]) * 1e3
            track_mm.append((de_t - dt_t).tolist())
            rot_t = rv_deg(T0t[:3, :3].T @ Tt[:3, :3])
            rot_e = rv_deg(T0e[:3, :3].T @ Te[:3, :3])
            track_deg.append((rot_e - rot_t).tolist())
        # creep rate from truth per 0.5 s step (all instants, the step is taken from the frame-0 truth of each instant)
        tr = [np.asarray(r['truth'], float)[:3, 3] for r in doc[name]]
        steps = [np.linalg.norm(b - a_) * 1e3 / doc['meta']['step_s'] for a_, b in zip(tr, tr[1:])]
        tm = np.abs(np.asarray(track_mm))
        td = np.abs(np.asarray(track_deg))
        out[name] = dict(accepted=len(rows), instants=len(doc[name]),
                         truth_creep_mm_s_mean=round(float(np.mean(steps)), 3),
                         truth_displacement_mm_end=round(float(np.linalg.norm(tr[-1] - tr[0]) * 1e3), 3),
                         track_err_mm_max_per_axis=[round(float(x), 3) for x in tm.max(axis=0)],
                         track_err_mm_rms=round(float(np.sqrt(np.mean(np.sum(np.asarray(track_mm) ** 2, axis=1)))), 3),
                         track_err_deg_max_per_axis=[round(float(x), 3) for x in td.max(axis=0)],
                         track_err_deg_rms=round(float(np.sqrt(np.mean(np.sum(np.asarray(track_deg) ** 2, axis=1)))), 3),
                         reasons=[r['reasons'] for r in doc[name]])
    print(json.dumps(out, indent=1))
    if a.out:
        Path(a.out).write_text(json.dumps(out, indent=1))


def cmd_info(a):
    hold = Path(a.hold)
    vroot = hold / 'wrist_root'
    sensor = S.re_.WristSensor(vroot)
    X = np.asarray(S.re_.calibration_for(vroot, hold / 'inhand_calibration.json')['X'], float)
    traj = np.load(hold / 'trajectory.npz', allow_pickle=True)
    times = np.asarray(traj['time'], float)
    qpos = np.asarray(traj['qpos'], float)
    V, N, _ = inhand._cad(cad_path(vroot, S.SLOT))
    f_px = float(inhand.intrinsics(S.re_.FRAME_HW)[0, 0])
    c_cam = X[:3, 3]
    res = []
    for t in [float(x) for x in a.times.split(',')]:
        i = int(np.argmin(np.abs(times - t)))
        T_t, Rw = S.truth_of(sensor.m, sensor.d, qpos[i])
        Xw = V @ T_t[:3, :3].T + T_t[:3, 3]
        Nw = N @ T_t[:3, :3].T
        dvec = c_cam[None, :] - Xw
        # visible: the sample faces the camera and is inside the estimator's depth range (0.06 to 2.5 m)
        z = np.linalg.norm(dvec, axis=1)
        facing = np.einsum('ij,ij->i', Nw, dvec) > 0.
        vis = facing & (z > 0.06) & (z < 2.5)
        # depth along the optical axis for the stereo sigma: use the distance (conservative, larger than axial depth)
        sig = np.sqrt(S.STEREO_FLOOR_M ** 2 + (z ** 2 * S.STEREO_DISP_PX / (f_px * S.STEREO_BASE_M)) ** 2)
        r = Xw - T_t[:3, 3]
        J = np.column_stack([Nw, np.cross(r, Nw)])
        w = (1. / sig[vis] ** 2)
        I = (J[vis] * w[:, None]).T @ J[vis]
        cov = np.linalg.inv(I + np.diag([1e-12] * 6))
        R6 = np.zeros((6, 6))
        R6[:3, :3] = Rw
        R6[3:, 3:] = Rw
        cov_w = R6 @ cov @ R6.T                     # wrist-world rotation (rack-aligned at this posture)
        Rwp = Rw @ T_t[:3, :3]
        sd_t = np.sqrt(np.diag(cov_w)[:3]) * 1e3
        sd_r = np.degrees(np.sqrt(np.diag(cov_w)[3:]))
        # weakest world direction of the translational block
        ev, evec = np.linalg.eigh(cov_w[:3, :3])
        weak = evec[:, -1]
        # part-frame marginal sigmas: the same covariance rotated into the part axes (the origin is the rotation centre)
        P6 = np.zeros((6, 6))
        P6[:3, :3] = T_t[:3, :3].T                  # wrist frame to part frame (the covariance is in the wrist frame here)
        P6[3:, 3:] = T_t[:3, :3].T
        cov_p = P6 @ cov @ P6.T
        res.append(dict(t=round(t, 4), visible_samples=int(vis.sum()), of=int(len(V)),
                        sigma_t_world_mm=[round(float(x), 4) for x in sd_t],
                        sigma_r_world_deg=[round(float(x), 4) for x in sd_r],
                        sigma_t_part_mm=[round(float(x), 4) for x in np.sqrt(np.diag(cov_p)[:3]) * 1e3],
                        sigma_r_part_deg=[round(float(x), 4) for x in np.degrees(np.sqrt(np.diag(cov_p)[3:]))],
                        weakest_translation_dir_world=[round(float(x), 3) for x in weak],
                        weakest_translation_sigma_mm=round(float(np.sqrt(ev[-1]) * 1e3), 4)))
        print(json.dumps(res[-1]))
    sensor.close()
    if a.out:
        Path(a.out).write_text(json.dumps(res, indent=1))


def main(argv=None):
    ap = argparse.ArgumentParser()
    sub = ap.add_subparsers(dest='cmd', required=True)
    c = sub.add_parser('creep'); c.add_argument('--creep', required=True); c.add_argument('--out', default='')
    i = sub.add_parser('info'); i.add_argument('--hold', required=True); i.add_argument('--times', required=True)
    i.add_argument('--out', default='')
    a = ap.parse_args(argv)
    {'creep': cmd_creep, 'info': cmd_info}[a.cmd](a)


if __name__ == '__main__':
    main()
