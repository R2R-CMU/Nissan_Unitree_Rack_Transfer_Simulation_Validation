"""DEVELOPMENT (NOTES 39ae amendment 9): offline in-hand estimator accuracy study.

Collection mode (default) renders policy wrist_cam depth frames (sensor noise model: engine.hold_noise) at a set of
wrist poses from a recorded hold, runs the policy estimator (reestimate.estimate_from_sample, the same entry point the
bench uses) on each frame, and stores the estimate next to the simulator truth. Truth is used ONLY to score the
estimate after it is fixed. The estimator never receives the simulator state, truth, or any value derived from it other
than the library prior, the public CAD path, the run calibration and the frame itself.

Pose sets (all from the recorded hold run, no new physics):
  hold   the recorded hold end (final_qpos), 8 noise draws.
  tail   the recorded trajectory from 9.4 s to 19.5 s every 0.5 s (turn trim downward, hold, carry posture),
         truth from the recorded part pose at that tick, 4 noise draws.
  perturb small right-wrist joint perturbations (roll, pitch, yaw; -10, -5, +5, +10 deg) about the hold pose. The part
         is held rigidly to the wrist at the hold truth, so the in-hand truth is constant across these poses (an
         assumption of this study, disclosed in the NOTES), 4 noise draws.

Environment: MUJOCO_GL=egl, OMP_NUM_THREADS=1, TRIM_ROOT, TRIM_HOLD_RUN, TRIM_CANDIDATE_LIB (as the bench).
Run: python -B validation/insert_tail_study/estimator_study.py --group hold|align --out FILE (collection);
     python -B validation/insert_tail_study/estimator_study.py --analyse HOLD.json ALIGN.json RUN.json (no simulation).
The worktree root is put on sys.path.
"""
import argparse
import json
import os
import sys
import time
from pathlib import Path

import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))

from trimstack import insert_bench as ib            # noqa: E402
from trimstack import reestimate as re_             # noqa: E402
from trimstack.engine import capture_depth, hold_noise  # noqa: E402
from trimstack.policy import Sample                 # noqa: E402

SEED = 9312
WRIST_JOINTS = ('right_wrist_roll_joint', 'right_wrist_pitch_joint', 'right_wrist_yaw_joint')
DELTAS_DEG = (-10., -5., 5., 10.)
TAIL_T = np.arange(9.4, 19.5 + 1e-9, 0.5)


def world_T(m, d, body):
    T = np.eye(4)
    T[:3, :3] = d.xmat[m.body(body).id].reshape(3, 3)
    T[:3, 3] = d.xpos[m.body(body).id]
    return T


def truth_of(m, d, q):
    """Wrist-to-part transform of the simulator state q (scoring only)."""
    d.qpos[:] = q
    mj.mj_kinematics(m, d)
    return np.linalg.inv(world_T(m, d, 'right_wrist_yaw_link')) @ world_T(m, d, 'part_S15')


def perturbed_q(m, d, q, T_hold, joint, delta_rad):
    """Wrist joint moved by delta; the part is re-posed rigidly to the wrist at the hold truth (study assumption)."""
    q2 = q.copy()
    adr = m.jnt_qposadr[m.joint(joint).id]
    q2[adr] += delta_rad
    d.qpos[:] = q2
    mj.mj_kinematics(m, d)
    Tp = world_T(m, d, 'right_wrist_yaw_link') @ T_hold
    a = m.jnt_qposadr[m.joint('part_S15_free').id]
    x, y, z, w = Rotation.from_matrix(Tp[:3, :3]).as_quat()
    q2[a:a + 3] = Tp[:3, 3]
    q2[a + 3:a + 7] = [w, x, y, z]
    return q2


def build_poses(m, d, hold_dir):
    z = np.load(Path(hold_dir) / 'trajectory.npz', allow_pickle=True)
    q_hold = np.asarray(z['final_qpos'], float)
    T_hold = truth_of(m, d, q_hold)
    poses = [dict(pid=0, group='hold', label='hold end', q=q_hold, truth=T_hold, t=None, seeds=8)]
    times = np.asarray(z['time'], float)
    pid = 1
    for t in TAIL_T:
        i = int(np.argmin(np.abs(times - t)))
        q = np.asarray(z['qpos'][i], float)
        poses.append(dict(pid=pid, group='tail', label='tail t=%.2f' % times[i], q=q, truth=truth_of(m, d, q),
                          t=float(times[i]), seeds=4))
        pid += 1
    for j in WRIST_JOINTS:
        for dg in DELTAS_DEG:
            q = perturbed_q(m, d, q_hold, T_hold, j, np.radians(dg))
            truth = truth_of(m, d, q)
            assert np.allclose(truth, T_hold, atol=1e-6), 'perturbed part not rigid to the wrist'
            poses.append(dict(pid=pid, group='perturb', label='%s %+d deg' % (j.replace('_joint', ''), dg),
                              q=q, truth=truth, t=None, seeds=4))
            pid += 1
    return poses


REEST_RUN_ENV = 'STUDY_REEST_RUN'          # the amendment-8 run directory (run JSON with the rack log)
RAISE_TIMES = np.round(np.arange(5.201, 6.851 + 1e-9, 0.1), 3)
HOLD_TIMES = np.round(np.arange(7.451, 8.451 + 1e-9, 0.1), 3)
ARM_JOINTS = ('right_shoulder_pitch_joint', 'right_shoulder_roll_joint', 'right_shoulder_yaw_joint',
              'right_elbow_joint', 'right_wrist_roll_joint', 'right_wrist_pitch_joint', 'right_wrist_yaw_joint')


def _pose_from_log(p_mm, q_wxyz):
    T = np.eye(4)
    T[:3, :3] = Rotation.from_quat([q_wxyz[1], q_wxyz[2], q_wxyz[3], q_wxyz[0]]).as_matrix()
    T[:3, 3] = np.asarray(p_mm, float) * 1e-3
    return T


def align_pose_set(m, d, hold_dir, reest_dir):
    """Raise-trim and align-hold poses from the amendment-8 run's rack log (per tick: hand (wrist) and part world
    poses, the simulator's own values). In-hand truth = inv(hand) @ part, read from the log (evaluation only; checked
    against the hold: 0.8 to 1.4 mm and under 2.2 deg at the raise start and at 6.0 s, growing to about 18 mm and 8 deg at
    align, the amendment-7 slip). The arm is solved (IK, 7 right-arm joints) so that the rendered wrist pose equals the
    logged hand pose; the fingers are the logged finger encoders. Nothing here is an estimator input."""
    reest = json.loads((Path(reest_dir) / 'milestone-reestimate-9312.json').read_text())
    rl = reest['rack_log']
    ts = np.array([e['t'] for e in rl], float)
    z = np.load(Path(hold_dir) / 'trajectory.npz', allow_pickle=True)
    q_hold = np.asarray(z['final_qpos'], float)
    adr = [m.jnt_qposadr[m.joint(j).id] for j in ARM_JOINTS]
    hand_body = 'right_wrist_yaw_link'
    poses, pid = [], 100
    times = [('raise', float(t)) for t in RAISE_TIMES] + [('align_hold', float(t)) for t in HOLD_TIMES]
    for group, t in times:
        e = rl[int(np.argmin(np.abs(ts - t)))]
        H = _pose_from_log(e['hand_pos_mm'], e['hand_quat'])
        P = _pose_from_log(e['part_pos_mm'], e['part_quat'])
        truth = np.linalg.inv(H) @ P
        # pelvis (free joint) and waist from the log; the arm is solved below, so the base angle convention only
        # changes the arm solution, not the wrist pose (checked: the solve reaches the logged hand pose at every test time)
        q = q_hold.copy()
        q[:3] = np.asarray(e['pelvis_pos_mm'], float) * 1e-3
        ang = np.radians(np.asarray(e['pelvis_rpy_deg'], float))[::-1]          # yaw, pitch, roll (ZYX)
        x_, y_, z_, w_ = Rotation.from_euler('ZYX', ang).as_quat()
        q[3:7] = [w_, x_, y_, z_]
        q[19:22] = np.asarray(e['torso_qpos'], float)
        q[43:50] = np.asarray(e['fing_q'], float)
        seed = q_hold[adr].copy()
        q[adr] = seed

        def resid(x):
            qq = q.copy(); qq[adr] = x
            d.qpos[:] = qq; mj.mj_kinematics(m, d)
            Tw = world_T(m, d, hand_body)
            dp = Tw[:3, 3] - H[:3, 3]
            dr = Rotation.from_matrix(H[:3, :3].T @ Tw[:3, :3]).as_rotvec()
            return np.concatenate([dp, dr])
        from scipy.optimize import least_squares
        sol = least_squares(resid, seed, xtol=1e-10, ftol=1e-10, gtol=1e-10, max_nfev=200)
        arm = sol.x
        q[adr] = arm
        # the part is placed at its logged world pose (the render must show the logged part, not the hold's part)
        a_part = m.jnt_qposadr[m.joint('part_S15_free').id]
        x_p, y_p, z_p, w_p = Rotation.from_matrix(P[:3, :3]).as_quat()     # scipy order xyzw
        q[a_part:a_part + 3] = P[:3, 3]
        q[a_part + 3:a_part + 7] = [w_p, x_p, y_p, z_p]                     # MuJoCo order wxyz
        d.qpos[:] = q; mj.mj_kinematics(m, d)
        assert np.allclose(np.linalg.inv(world_T(m, d, hand_body)) @ world_T(m, d, 'part_S15'), truth, atol=1e-6), \
            'logged part not placed at its logged pose'
        ik_mm = float(np.linalg.norm(resid(arm)[:3]) * 1e3)     # the solve reaches the logged hand pose (0.0 mm)
        ik_deg = float(np.degrees(np.linalg.norm(resid(arm)[3:])))
        poses.append(dict(pid=pid, group=group, label='%s t=%.3f' % (group, t), q=q.copy(), truth=truth, t=t, seeds=4,
                          ik_mm=round(ik_mm, 4), ik_deg=round(ik_deg, 4)))
        pid += 1
    # small wrist perturbations about the align-hold pose at 8.45 s, truth fixed (the part is rigid to the wrist)
    base_p = [p for p in poses if p['group'] == 'align_hold'][-1]
    for j in WRIST_JOINTS:
        for dg in DELTAS_DEG:
            q2 = perturbed_q(m, d, base_p['q'], base_p['truth'], j, np.radians(dg))
            poses.append(dict(pid=pid, group='align_perturb', label='%s %+d deg' % (j.replace('_joint', ''), dg),
                              q=q2, truth=truth_of(m, d, q2), t=base_p['t'], seeds=4))
            pid += 1
    drift = [dict(t=p['t'], mm=round(float(np.linalg.norm(p['truth'][:3, 3] - poses[0]['truth'][:3, 3]) * 1e3), 3),
                  ik_mm=p.get('ik_mm'), ik_deg=p.get('ik_deg')) for p in poses[:len(times)]]
    return poses, drift


def collect(hold_dir, out_path, limit=None, group='hold', reest_dir=None):
    hold_dir = Path(hold_dir)
    vroot = hold_dir / 'wrist_root'
    ws = re_.WristSensor(vroot)
    m, d = ws.m, ws.d
    cal = re_.calibration_for(vroot, hold_dir / 'inhand_calibration.json')
    cand = next(c for c in json.loads(ib.CANDIDATE_LIB.read_text())['candidates'] if c['id'] == 'part1-83-66784-c80')
    prior = np.linalg.inv(np.asarray(cand['T_part_hand'], float))
    drift = None
    if group == 'hold':
        poses = build_poses(m, d, hold_dir)
    else:
        poses, drift = align_pose_set(m, d, hold_dir, reest_dir)
    if limit:
        poses = poses[:limit]
    recs = []
    t_start = time.time()
    for p in poses:
        for s in range(p['seeds']):
            rng = np.random.default_rng([SEED, 9, p['pid'], s])
            d.qpos[:] = p['q']
            d.qvel[:] = 0.
            d.time = 1.0
            mj.mj_forward(m, d)
            depth, _ = capture_depth(ws.r, d, 'wrist_cam')
            depth = hold_noise(depth, rng)
            sample = Sample(t=1.0, joints=np.array(p['q'][7:50], float), rates=np.zeros(43), gyro=np.zeros(3),
                            accel=np.zeros(3), tactile=None, wrist_depth=depth, wrist_frame_s=1.0)
            t0 = time.time()
            est = re_.estimate_from_sample(sample, vroot, prior, cal)
            rec = dict(pid=p['pid'], group=p['group'], label=p['label'], seed=s, ok=bool(est.get('ok')),
                       reason=est.get('reason'), inliers=est.get('inliers'), inlier_fraction=est.get('inlier_fraction'),
                       residual_mm=est.get('residual_mm'), sigma_t_mm=est.get('sigma_t_mm'),
                       sigma_r_deg=est.get('sigma_r_deg'), points=est.get('points'),
                       T=est['T_wrist_part'] if est.get('ok') else None,
                       err=re_.error_vs_truth(est['T_wrist_part'], p['truth']) if est.get('ok') else None,
                       sec=round(time.time() - t0, 2))
            # Second pass (variant d input): same frame, prior = the first accepted estimate. Policy-side only.
            if est.get('ok'):
                est2 = re_.estimate_from_sample(sample, vroot, np.asarray(est['T_wrist_part'], float), cal)
                rec['pass2'] = dict(ok=bool(est2.get('ok')), reason=est2.get('reason'), inliers=est2.get('inliers'),
                                    residual_mm=est2.get('residual_mm'),
                                    T=est2['T_wrist_part'] if est2.get('ok') else None,
                                    err=re_.error_vs_truth(est2['T_wrist_part'], p['truth']) if est2.get('ok') else None)
            recs.append(rec)
            print('pid %d %s seed %d ok %s %s err %s (%.1f s)' % (p['pid'], p['label'], s, rec['ok'], rec['reason'],
                                                              rec['err'], rec['sec']), flush=True)
        # keep partial results on disk after each pose
        Path(out_path).write_text(json.dumps(dict(meta=dict(seed=SEED, hold_run_name=hold_dir.name, group=group,
                                                           candidate=cand['id'], truth_drift_vs_hold=drift,
                                                           wall_s=round(time.time() - t_start, 1),
                                                           done_poses=p['pid'] + 1, total_poses=len(poses)),
                                                  records=recs), indent=1))
    ws.close()
    return recs


# ---------------------------------------------------------------------------------------------------------------
# Analysis (NOTES 39ae amendment 9). Reads the collected JSON files; no simulation. Variant definitions are the
# pre-registered ones in the NOTES. Evaluation only: truth is read from the amendment-8 rack log (the simulator's own
# hand and part poses, in-hand truth = inv(hand) @ part) by the record's time; it is never an estimator input.
# ---------------------------------------------------------------------------------------------------------------
ANALYSIS_BUDGET = dict(mm=3.40, deg=1.00)     # NOTES 2030 in-hand band; unchanged
PRIMARY_GROUPS = ('raise', 'align_hold', 'align_perturb')


def _stats(errs_mm, errs_deg, n_total):
    a = np.asarray(errs_mm, float); b = np.asarray(errs_deg, float)
    if len(a) == 0:
        return dict(n_total=int(n_total), n_estimate=0, acceptance=0.0, p95_mm=None, p95_deg=None, median_mm=None,
                    median_deg=None, max_mm=None, max_deg=None, p95_within_budget=False)
    p95m, p95d = float(np.percentile(a, 95)), float(np.percentile(b, 95))
    return dict(n_total=int(n_total), n_estimate=int(len(a)), acceptance=round(len(a) / n_total, 3),
                median_mm=round(float(np.median(a)), 3), median_deg=round(float(np.median(b)), 3),
                p95_mm=round(p95m, 3), p95_deg=round(p95d, 3), max_mm=round(float(a.max()), 3),
                max_deg=round(float(b.max()), 3),
                p95_within_budget=bool(p95m <= ANALYSIS_BUDGET['mm'] and p95d <= ANALYSIS_BUDGET['deg']))


def _mean_pose(Ts):
    Ts = [np.asarray(T, float) for T in Ts]
    out = np.eye(4)
    out[:3, :3] = Rotation.from_matrix(np.stack([T[:3, :3] for T in Ts])).mean().as_matrix()
    out[:3, 3] = np.mean([T[:3, 3] for T in Ts], axis=0)
    return out


def _log_truth(rack_log, t):
    """EVALUATION ONLY: in-hand truth at time t from the amendment-8 rack log (simulator hand and part poses)."""
    ts = np.array([e['t'] for e in rack_log], float)
    e = rack_log[int(np.argmin(np.abs(ts - t)))]
    return np.linalg.inv(_pose_from_log(e['hand_pos_mm'], e['hand_quat'])) @ _pose_from_log(e['part_pos_mm'],
                                                                                          e['part_quat'])


def _time_of(label):
    return float(label.split('t=')[1]) if 't=' in label else 8.451


def analyse(hold_json, align_json, rack_log_json):
    """Variant table. hold_json: collect(group='hold'); align_json: collect(group='align'); rack_log_json: the
    amendment-8 run JSON (for the evaluation truth of the align group)."""
    hold = json.loads(Path(hold_json).read_text())['records']
    align = json.loads(Path(align_json).read_text())['records']
    rack_log = json.loads(Path(rack_log_json).read_text())['rack_log']
    prim = [r for r in align if r['group'] in PRIMARY_GROUPS]
    truth_of_pid = {}
    for r in prim:
        truth_of_pid[r['pid']] = _log_truth(rack_log, _time_of(r['label']))
    sec = [r for r in hold if r['group'] in ('hold', 'tail', 'perturb')]
    out = {}
    # (a) single frame: primary = raise and align poses; secondary = the hold-run poses (hold, tail, perturb)
    out['a_single_frame_primary'] = _stats([r['err']['err_mm'] for r in prim if r['ok']],
                                           [r['err']['err_deg'] for r in prim if r['ok']], len(prim))
    out['a_single_frame_secondary_hold_run'] = _stats([r['err']['err_mm'] for r in sec if r['ok']],
                                                      [r['err']['err_deg'] for r in sec if r['ok']], len(sec))
    per = {}
    for r in prim:
        per.setdefault(r['pid'], []).append(r)
    # (b) N-frame fusion at one pose: the first N seeds; the mean pose of the accepted frames (needs at least 2)
    for N in (2, 4):
        fm, fd, n_pose = [], [], 0
        for pid, rs in per.items():
            acc = [r for r in sorted(rs, key=lambda r: r['seed'])[:N] if r['ok']]
            if len(acc) < 2:
                continue
            e = re_.error_vs_truth(_mean_pose([r['T'] for r in acc]), truth_of_pid[pid])
            fm.append(e['err_mm']); fd.append(e['err_deg'])
        out['b_fusion_N%d_primary' % N] = _stats(fm, fd, len(per))
    # (c) multi-view at the last align-hold pose: views are that pose and its wrist perturbations (roll, pitch, yaw
    # +5 deg). Fuse the views' estimates of the same seed index (needs at least 2 accepted views).
    base_pid = [r['pid'] for r in prim if r['group'] == 'align_hold'][-1]
    view_pid = {'base': base_pid}
    for r in prim:
        if r['group'] == 'align_perturb':
            key = r['label'].replace('right_wrist_', '').replace(' deg', '').replace(' ', '')
            view_pid[key] = r['pid']
    for vname, views in dict(V2=('base', 'roll+5'), V3=('base', 'roll+5', 'pitch+5'),
                             V4=('base', 'roll+5', 'pitch+5', 'yaw+5')).items():
        fm, fd = [], []
        for s in range(4):
            acc = []
            for v in views:
                rr = [r for r in per.get(view_pid.get(v, -1), []) if r['seed'] == s and r['ok']]
                if rr:
                    acc.append(rr[0])
            if len(acc) < 2:
                continue
            e = re_.error_vs_truth(_mean_pose([r['T'] for r in acc]), truth_of_pid[base_pid])
            fm.append(e['err_mm']); fd.append(e['err_deg'])
        out['c_multiview_%s_align_base' % vname] = _stats(fm, fd, 4)
    # (d) prior: second pass with the first accepted estimate as the prior, same frame (primary population)
    p2 = [r['pass2'] for r in prim if r.get('pass2') and r['pass2']['ok']]
    out['d_second_pass_prior_primary'] = _stats([x['err']['err_mm'] for x in p2], [x['err']['err_deg'] for x in p2],
                                                len(prim))
    # residual and inliers against error, accepted single frames (both populations)
    from scipy.stats import rankdata, spearmanr
    acc = [r for r in prim + sec if r['ok']]
    res = np.array([r['residual_mm'] for r in acc], float)
    inl = np.array([r['inliers'] for r in acc], float)
    err = np.array([r['err']['err_mm'] for r in acc], float)
    bad = err > ANALYSIS_BUDGET['mm']
    rel = dict(n=len(acc), n_out_of_budget=int(bad.sum()))
    if len(acc) > 2 and bad.any() and (~bad).any():
        rel['spearman_residual_vs_err_mm'] = round(float(spearmanr(res, err).correlation), 3)
        rel['spearman_inliers_vs_err_mm'] = round(float(spearmanr(inl, err).correlation), 3)
        for nm, sc in (('residual_mm', res), ('inliers_minus', -inl)):
            rk = rankdata(sc)
            npos, nneg = bad.sum(), (~bad).sum()
            auc = (rk[bad].sum() - npos * (npos + 1) / 2) / (npos * nneg)
            rel['auc_out_of_budget_by_' + nm] = round(float(auc), 3)
    out['residual_vs_error'] = rel
    thr = []
    for th in (0.80, 0.85, 0.90, 0.95):
        rj = res > th
        thr.append(dict(rule='residual_mm >', threshold=th, bad_rejected=int((rj & bad).sum()),
                        good_rejected=int((rj & ~bad).sum())))
    for th in (600, 650, 700):
        rj = inl < th
        thr.append(dict(rule='inliers <', threshold=th, bad_rejected=int((rj & bad).sum()),
                        good_rejected=int((rj & ~bad).sum())))
    out['gate_thresholds'] = dict(n_bad=int(bad.sum()), n_good=int((~bad).sum()), table=thr)
    # (b-t) time-separated fusion over the align hold: instants ordered by time, one draw per instant (the first
    # accepted, registered); and the same over every draw index (post hoc sensitivity, labelled as such)
    holdp = {}
    for r in align:
        if r['group'] == 'align_hold':
            holdp.setdefault(r['pid'], {'t': float(r['label'].split('t=')[1]), 'draws': []})['draws'].append(r)
    order = sorted(holdp, key=lambda p_: holdp[p_]['t'])
    tt = {p_: holdp[p_]['t'] for p_ in order}
    rack_ts = np.array([e['t'] for e in rack_log], float)

    def truth_at(t):
        e = rack_log[int(np.argmin(np.abs(rack_ts - t)))]
        return np.linalg.inv(_pose_from_log(e['hand_pos_mm'], e['hand_quat'])) @ _pose_from_log(e['part_pos_mm'],
                                                                                             e['part_quat'])

    def fused_table(select):
        tab = {}
        for K in (2, 3, 4):
            fm, fd, times_ = [], [], []
            for i in range(K - 1, len(order)):
                win = order[i - K + 1:i + 1]
                got = []
                for p_ in win:
                    got.extend(select(holdp[p_]['draws']))
                if len(got) < 2:
                    continue
                e = re_.error_vs_truth(_mean_pose([g['T'] for g in got]), truth_at(tt[order[i]]))
                fm.append(e['err_mm']); fd.append(e['err_deg']); times_.append(tt[order[i]])
            tab['K%d' % K] = _stats(fm, fd, len(order) - K + 1)
            tab['K%d' % K]['end_instants_s'] = times_
        return tab

    def first_accepted(draws):
        acc = [r for r in sorted(draws, key=lambda r: r['seed']) if r['ok']]
        return acc[:1]

    out['b_t_time_fusion_registered_first_accepted_per_instant'] = fused_table(first_accepted)
    out['b_t_all_accepted_draws_post_hoc'] = fused_table(lambda draws: [r for r in draws if r['ok']])
    # post hoc sensitivity (labelled): one fixed draw index d in every window (the registered rule uses the first
    # accepted draw per instant; this asks whether the verdict depends on which draw is used)
    out['b_t_fixed_draw_index_post_hoc'] = {}
    for dsel in range(4):
        out['b_t_fixed_draw_index_post_hoc']['draw%d' % dsel] = fused_table(
            lambda draws, dsel=dsel: [r for r in draws if r['seed'] == dsel and r['ok']])
    return out


if __name__ == '__main__':
    ap = argparse.ArgumentParser()
    ap.add_argument('--analyse', nargs=3, metavar=('HOLD_JSON', 'ALIGN_JSON', 'RUN_JSON'), default=None,
                    help='no simulation: variant table from the collected files and the amendment-8 run JSON')
    ap.add_argument('--hold', default=os.environ.get('TRIM_HOLD_RUN'))
    ap.add_argument('--out', default=None)
    ap.add_argument('--limit', type=int, default=None)
    ap.add_argument('--group', choices=('hold', 'align'), default='hold')
    ap.add_argument('--reest', default=os.environ.get(REEST_RUN_ENV))
    a = ap.parse_args()
    if a.analyse:
        print(json.dumps(analyse(*a.analyse), indent=1))
    else:
        if not a.out:
            ap.error('--out is required for collection')
        collect(a.hold, a.out, a.limit, a.group, a.reest)
