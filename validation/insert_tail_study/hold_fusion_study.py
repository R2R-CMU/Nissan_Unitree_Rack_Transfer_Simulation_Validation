"""Offline study for the fused hold state (39bx, FUSION_NOTES.md). DEVELOPMENT; offline; simulation only.

Usage:
  TRIM_ROOT=<workcell root> hold_fusion_study.py cache --log <policy log json> --out <npz>
  TRIM_ROOT=<workcell root> hold_fusion_study.py run --cache <npz> --cam-dir <dir of rack_track_study JSON>
        --draws N --out <json> [--arms L0,L1,L2,F0,F1,F2,F3,F4]

The estimator (trimstack/hold_fusion.py, PlantedBase V3) reads policy-side inputs only. Truth (hand, pelvis) is used
here to score and, for the leg-only comparator, to align the key at hold start (labelled). Camera measurements are the
estimator outputs logged by rack_track_study.py (pos_est_mm, R_hand_est). All sensor errors are ASSUMED.
"""
import argparse
import json
import os
import sys
from pathlib import Path

import numpy as np
import mujoco as mj
from scipy.spatial.transform import Rotation as Rot

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO))
from trimstack import hold_fusion as hf  # noqa: E402
from trimstack.planted_base import PlantedBase, PLANTED_VARIANTS, LEG_NAMES, WAIST_NAMES, _quat_to_R, _yaw_R  # noqa: E402
from trimstack.unloaded import _model  # noqa: E402

HOLD_T0 = 8.601
RARM = ['right_shoulder_pitch_joint', 'right_shoulder_roll_joint', 'right_shoulder_yaw_joint', 'right_elbow_joint',
        'right_wrist_roll_joint', 'right_wrist_pitch_joint', 'right_wrist_yaw_joint']
HAND_BODY = 'right_wrist_yaw_link'
ENC_RAD = np.radians(0.2)
NOISE_RAD = np.radians(0.05)
PITCH_M = 0.141          # destination plate pitch (rack CAD parameter)
WIN_LEN = 4.3
WIN_STARTS = np.round(np.arange(0.0, 5.5 + 1e-9, 0.05), 3)   # every 0.05 s; scored 0 to 5 s; 4 to 5.5 s reported separately (amendment 3)
MAIN_HI, LATE_LO, LATE_HI = 5.0, 4.0, 5.5
KEY_AVAIL_S = 0.2 + 0.10 + 0.02   # key frames at 0 to 0.2 s, released after delay and compute (causal output starts here)


def make_T(R, p):
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = p
    return T


def cache(log, out):
    d = json.load(open(log))
    L = d['rack_log']
    keep = [r for r in L if r['stage'] in ('raise trim', 'step hold')]
    pl = lambda k: np.array([r['policy'][k] for r in keep], float)
    np.savez(out, t=np.array([r['t'] for r in keep], float),
             enc_legs=pl('enc_legs'), enc_waist=pl('enc_waist'), enc_arm=pl('enc_arm'), imu_q=pl('imu_q'),
             skill_height=pl('skill_height').reshape(-1),
             truth7=np.array([r['evaluator_truth_base7'] for r in keep], float),
             hand_pos_mm=np.array([r['hand_pos_mm'] for r in keep], float),
             hand_quat=np.array([r['hand_quat'] for r in keep], float))
    print('cached', len(keep))


class Sim:
    def __init__(self, root, cache_path):
        self.M = _model(Path(root))
        self.D = dict(np.load(cache_path))
        t = self.D['t']
        h0 = int(np.argmin(np.abs(t - HOLD_T0)))
        idx = np.arange(h0 % 10, len(t), 10)          # 100 Hz grid aligned to the hold start row
        idx = idx[idx >= 0]
        self.idx = idx
        self.t_abs = t[idx]
        self.h0 = int(np.argmin(np.abs(self.t_abs - HOLD_T0)))     # tick at hold start
        self.tau = self.t_abs - self.t_abs[self.h0]                 # hold-relative time (s), 0 at hold start
        self.K = mj.MjData(self.M)
        self.radr = [int(self.M.jnt_qposadr[self.M.joint(n).id]) for n in RARM]
        self.wadr = [int(self.M.jnt_qposadr[self.M.joint(n).id]) for n in WAIST_NAMES]
        self.ladr = [int(self.M.jnt_qposadr[self.M.joint(n).id]) for n in LEG_NAMES]
        self.hand_id = self.M.body(HAND_BODY).id
        self.legs = self.D['enc_legs'][idx]
        self.waist = self.D['enc_waist'][idx]
        self.arm = self.D['enc_arm'][idx]
        self.imu = self.D['imu_q'][idx]
        self.height = self.D['skill_height'][idx]
        self.truth_p = self.D['truth7'][idx][:, :3]
        self.truth_R = [_quat_to_R(q) for q in self.D['truth7'][idx][:, 3:7]]
        self.hand_truth_p = self.D['hand_pos_mm'][idx] / 1e3
        self.hand_truth_R = [Rot.from_quat([q[1], q[2], q[3], q[0]]).as_matrix() for q in self.D['hand_quat'][idx]]

    def hand_base(self, waist3, arm7):
        """Right hand pose in the base (pelvis at identity) from sensed waist and arm encoders."""
        K = self.K
        K.qpos[:] = 0.
        K.qpos[3] = 1.
        for i, a in enumerate(self.wadr):
            K.qpos[a] = waist3[i]
        for i, a in enumerate(self.radr):
            K.qpos[a] = arm7[i]
        mj.mj_kinematics(self.M, K)
        return make_T(K.xmat[self.hand_id].reshape(3, 3).copy(), K.xpos[self.hand_id].copy())

    def hand_base_series(self, waist, arm):
        return [self.hand_base(waist[i], arm[i]) for i in range(len(waist))]

    def leg_pose_series(self, legs, waist, imu, gyro_deg_s=0.0):
        """PlantedBase V3 pose per tick; gyro yaw bias applied to the IMU quaternion as in 39bu."""
        est = PlantedBase(self.M, **PLANTED_VARIANTS['V3'])
        ts = self.t_abs - self.t_abs[0]          # gyro bias integrates from the start of the record, as in 39bu
        out = []
        for i in range(len(legs)):
            q = imu[i]
            if gyro_deg_s != 0.0:
                R = _yaw_R(np.radians(gyro_deg_s) * ts[i]) @ _quat_to_R(q)
            else:
                R = _quat_to_R(q)
            qq = Rot.from_matrix(R).as_quat()
            qwxyz = np.array([qq[3], qq[0], qq[1], qq[2]])
            o = est.step(legs[i], waist[i], qwxyz)
            out.append(make_T(_yaw_R(o[3]) @ R, o[:3]))
        return out


# ---- sensor draws (ASSUMED sensor errors), leg side as in 39bu (seed 39001 + k), camera side from the camera JSON
LEG_ARMS = {'L0': dict(zeros=False, gyro=0.0), 'L1': dict(zeros=True, gyro=0.0), 'L2': dict(zeros=True, gyro=0.05)}
# ladder: arm -> (camera scenario, leg arm); camera scenario names are the rack_track_study scenarios
LADDER = [('A0', 'ideal', 'L0'), ('A1', 'noise', 'L0'), ('A2', 'encn', 'L1'), ('A3', 'encn', 'L2'),
          ('A4', 'mount05n', 'L2'), ('A5', 'mount01n', 'L2')]


def leg_draw(sim, k, arm):
    """Legs, waist, arm series with the ASSUMED errors of leg arm `arm` for draw k (as the 39bu harness)."""
    spec = LEG_ARMS[arm]
    legs, waist, arm7 = sim.legs.copy(), sim.waist.copy(), sim.arm.copy()
    gyro = 0.0
    offs_wa = np.zeros(10)
    if spec['zeros']:
        rng = np.random.default_rng(39001 + k)
        offs = rng.normal(0, ENC_RAD, 22)
        gyro = rng.uniform(-spec['gyro'], spec['gyro']) if spec['gyro'] else 0.0
        rn = np.random.default_rng(39101 + k)
        legs = legs + offs[:12] + rn.normal(0, NOISE_RAD, legs.shape)
        waist = waist + offs[12:15] + rn.normal(0, NOISE_RAD, waist.shape)
        arm7 = arm7 + offs[15:22] + rn.normal(0, NOISE_RAD, arm7.shape)
        offs_wa = np.concatenate([offs[12:15], offs[15:22]])
    return legs, waist, arm7, gyro, offs_wa


def cam_draw(cam_dir, scen, k):
    p = Path(cam_dir) / f'{scen}_{k}.json'
    if not p.exists():
        return None
    d = json.load(open(p))
    return d


def cam_offsets(d):
    if d is None or d.get('enc_offsets_deg') is None or len(d['enc_offsets_deg']) != 10:
        return np.zeros(3), np.zeros(7)
    o = np.radians(np.array(d['enc_offsets_deg'], float))
    return o[:3], o[3:]


def cam_meas(d, h0):
    """Camera measurements as (tick, T_hand_meas) from the logged estimator outputs; refused rows are skipped."""
    out = {}
    for r in d['rows']:
        if not r.get('ok'):
            continue
        tick = h0 + int(round(r['t'] * 100))
        Tm = make_T(np.array(r['R_hand_est'], float), np.array(r['pos_est_mm'], float) / 1e3)
        out[tick] = Tm
    return out


def yaw_of(R):
    return np.arctan2(R[1, 0], R[0, 0])


def window_changes(err_p, err_y, h0, n):
    """Change error over 4.3 s windows starting in 0 to 5 s (every 0.1 s, on the 100 Hz grid). NaN-safe."""
    rows = []
    for s0 in WIN_STARTS:
        i0 = h0 + int(round(s0 * 100))
        i1 = i0 + int(round(WIN_LEN * 100))
        if i1 >= n:
            rows.append(None)
            continue
        if np.any(np.isnan(err_p[i0])) or np.any(np.isnan(err_p[i1])):
            rows.append(None)
            continue
        dp = np.abs((err_p[i1] - err_p[i0]) * 1e3)
        dy = np.degrees((err_y[i1] - err_y[i0] + np.pi) % (2 * np.pi) - np.pi)
        rows.append(np.concatenate([dp, [np.linalg.norm(dp), abs(dy)]]))
    return rows


def longest_gap(valid):
    best = cur = 0
    for v in valid:
        cur = 0 if v else cur + 1
        best = max(best, cur)
    return best / 100.0


def series_errors(sim, hand_est):
    """hand_est: list of 4x4 or None per tick. Returns error position (N,3) and yaw error (N,), NaN where no estimate."""
    n = len(hand_est)
    ep = np.full((n, 3), np.nan)
    ey = np.full(n, np.nan)
    for i, Th in enumerate(hand_est):
        if Th is None:
            continue
        ep[i] = Th[:3, 3] - sim.hand_truth_p[i]
        ey[i] = yaw_of(Th[:3, :3]) - yaw_of(sim.hand_truth_R[i])
    return ep, ey


def run_leg_only(sim, arm, k):
    legs, waist, arm7, gyro, _ = leg_draw(sim, k, arm)
    T_leg = sim.leg_pose_series(legs, waist, sim.imu, gyro)
    H = sim.hand_base_series(waist, arm7)
    h0 = sim.h0
    T_key = make_T(sim.truth_R[h0], sim.truth_p[h0])      # labelled comparator: key aligned to truth at hold start
    rel0 = np.linalg.inv(T_leg[h0])
    est = [None] * len(T_leg)
    for i in range(h0, len(T_leg)):
        est[i] = T_key @ rel0 @ T_leg[i] @ H[i]
    return est


def run_fused(sim, cam_arm_scen, cam_d, legs_arm, k):
    """Fused estimate for one draw: camera JSON (draw k) plus the leg draw of arm legs_arm. None if the key is refused."""
    h0 = sim.h0
    if cam_d is None or cam_d.get('status') == 'key_refused' or not cam_d.get('key', {}).get('ok'):
        return None, dict(key='refused')
    legs, waist, arm7, gyro, offs_leg = leg_draw(sim, k, legs_arm)
    # amendment 3 (shared zeros): the waist and arm zeros are the camera draw's zeros (one physical offset per joint,
    # read by both chains). The leg draw's own noise on those encoders is kept (camera-side noise samples are not stored).
    off_w, off_a = cam_offsets(cam_d)
    waist = waist - offs_leg[:3] + off_w
    arm7 = arm7 - offs_leg[3:] + off_a
    T_leg = sim.leg_pose_series(legs, waist, sim.imu, gyro)
    H = sim.hand_base_series(waist, arm7)
    key = cam_d['key']
    yaw0 = yaw_of(_quat_to_R(sim.imu[h0]))
    Rlev = _yaw_R(-yaw0) @ _quat_to_R(sim.imu[h0])
    T_key = make_T(_yaw_R(key['yaw']) @ Rlev, np.array([key['x'], key['y'], float(sim.height[h0])]))
    fz = hf.HoldFusion(sim.M, PITCH_M, S_POS_M, S_ROT_RAD)
    fz.set_key(0.0, T_key, T_leg[h0])
    meas = cam_meas(cam_d, h0)
    est = [None] * len(T_leg)
    n_invalid = 0
    for i in range(h0, len(T_leg)):
        t = float(sim.tau[i])
        fz.step(t, T_leg[i], H[i])
        if i in meas:
            fz.offer(t, meas[i], H[i])
        fz.release(t)
        if t < KEY_AVAIL_S:                   # causal: no output before the key exists
            continue
        if fz.invalid:                        # flagged output is not scored as valid
            n_invalid += 1
            continue
        est[i] = fz.pose(fz.x, t, T_leg[i]) @ H[i]
    return est, dict(counts=fz.counts, invalid_ticks=n_invalid)


def run_camera(sim, cam_d):
    """Camera-only: the latest released camera measurement (exposure + delay + compute), zero-order hold."""
    h0 = sim.h0
    n = len(sim.tau)
    est = [None] * n
    if cam_d is None or not cam_d.get('key', {}).get('ok'):
        return est
    meas = sorted(cam_meas(cam_d, h0).items())
    lag = DELAY_S + COMPUTE_S
    cur = None
    j = 0
    for i in range(h0, n):
        t = float(sim.tau[i])
        while j < len(meas) and (meas[j][0] - h0) / 100.0 + lag <= t + 1e-9:
            cur = meas[j][1]
            j += 1
        est[i] = cur if t >= KEY_AVAIL_S else None
    return est


# 39bx item 7 (development rule, fixed on the dev record): sd of the noise-arm camera error over the hold, seeds 1 to 32
# (registered), inflated by sqrt(1 + 2 sum of lag 1 to 5 autocorrelations), median over draws, per axis.
# Source: hold_fusion_study.py srule --draws 32 on the dev record (output in the scratch area). Values in mm and deg.
S_POS_M = np.array([0.5311, 0.5214, 4.1408]) * 1e-3
S_ROT_RAD = np.radians([0.04684, 0.05753, 0.03968])
DELAY_S = 0.10
COMPUTE_S = 0.02


def wsub(rows_per_draw, lo, hi):
    """Keep the windows whose start is in [lo, hi] (per draw lists aligned to WIN_STARTS)."""
    idx = [i for i, s0 in enumerate(WIN_STARTS) if lo - 1e-9 <= s0 <= hi + 1e-9]
    return [[r[i] for i in idx] for r in rows_per_draw]


def stats_of(rows_per_draw):
    """Pool all windows of all draws; per-draw p95 summaries."""
    pooled = [r for rows in rows_per_draw for r in rows if r is not None]
    if not pooled:
        return None
    A = np.array(pooled)
    out = {}
    names = ['x', 'y', 'z', 'norm', 'yaw']
    cols = [0, 1, 2, 3, 4]
    per_draw = {}
    for nm, c in zip(names, cols):
        vals = [np.array([r[c] for r in rows if r is not None]) for rows in rows_per_draw]
        vals = [v for v in vals if len(v)]
        if not vals:
            continue
        # per-axis columns: x,y,z are abs changes; norm; yaw abs
        pooled_c = np.concatenate(vals)
        out[nm] = dict(median=float(np.median(pooled_c)), p95=float(np.percentile(pooled_c, 95)), max=float(np.max(pooled_c)))
        per_draw[nm] = dict(median_over_draws_p95=float(np.median([np.percentile(v, 95) for v in vals])),
                            p95_over_draws_p95=float(np.percentile([np.percentile(v, 95) for v in vals], 95)))
    out['per_draw'] = per_draw
    return out


def arm_windows(sim, series):
    ep, ey = series_errors(sim, series)
    return window_changes(ep, ey, sim.h0, len(series)), ep, ey


def controller_view(ep_list, h0):
    """|error| at the current time over hold 0 to 5 s (no change), pooled over draws: median and p95 of the norm (mm)."""
    v = []
    for ep in ep_list:
        if ep is None:
            continue
        seg = ep[h0:h0 + 501]
        v.append(np.linalg.norm(seg * 1e3, axis=1))
    if not v:
        return None
    A = np.concatenate([x[~np.isnan(x)] for x in v])
    if A.size == 0:
        return None
    return dict(median_mm=float(np.median(A)), p95_mm=float(np.percentile(A, 95)), max_mm=float(np.max(A)))


def cmd_run(args):
    sim = Sim(os.environ['TRIM_ROOT'], args.cache)
    n = len(sim.tau)
    res = dict(record_role=args.role, draws_leg=args.draws_leg, draws_cam=args.draws_cam, s_pos_mm=(S_POS_M * 1e3).tolist(),
               s_rot_deg=np.degrees(S_ROT_RAD).tolist(), delay_s=DELAY_S, compute_s=COMPUTE_S, pitch_m=PITCH_M,
               n_ticks=n, hold_ticks=n - sim.h0, arms={})
    # leg-only comparator (own draws, 200 per leg arm; key aligned to truth, labelled)
    res['leg_only'] = {}
    for la in ([] if args.skip_leg else ['L0', 'L1', 'L2']):
        rows_all, ep_all = [], []
        draws = [1] if la == 'L0' else list(range(1, args.draws_leg + 1))
        for k in draws:
            est = run_leg_only(sim, la, k)
            rows, ep, ey = arm_windows(sim, est)
            rows_all.append(rows)
            ep_all.append(ep)
        res['leg_only'][la] = dict(draws=len(draws), stats=stats_of(wsub(rows_all, 0, MAIN_HI)),
                                   stats_late=stats_of(wsub(rows_all, LATE_LO, LATE_HI)),
                                   coverage=coverage(wsub(rows_all, 0, MAIN_HI)),
                                   controller=controller_view(ep_all, sim.h0), longest_gap_s=0.0)
        print('leg', la, res['leg_only'][la]['stats'] and res['leg_only'][la]['stats']['norm'], flush=True)
    names = args.ladder_names.split(',') if args.ladder_names else None
    for name, cscen, la in LADDER:
        if names and name not in names:
            continue
        draws = [1] if name == 'A0' else list(range(1, args.draws_cam + 1))
        cam_rows, cam_ep, fus_rows, fus_ep, fus_refused, cam_refused, cam_gap, fus_counts = [], [], [], [], 0, 0, [], []
        reasons, n_missing, invalid_total = {}, 0, 0
        for k in draws:
            cd = cam_draw(args.cam_dir, cscen, k)
            if cd is None:
                n_missing += 1          # counted, not silently skipped (amendment 1)
                continue
            if not cd.get('key', {}).get('ok'):
                cam_refused += 1
                rk = str(cd.get('key', {}).get('reason', 'none')).split(':')[0]
                reasons[rk] = reasons.get(rk, 0) + 1
            # camera-only
            est_c = run_camera(sim, cd)
            rc, epc, _ = arm_windows(sim, est_c)
            cam_rows.append(rc); cam_ep.append(epc)
            valid = [e is not None for e in est_c]
            cam_gap.append(longest_gap(valid[sim.h0:]))
            # fused
            est_f, info = run_fused(sim, cscen, cd, la, k)
            if est_f is None:
                fus_refused += 1
                fus_rows.append([None] * len(sim_windows_template(sim)))
                fus_ep.append(None)
                continue
            rf, epf, _ = arm_windows(sim, est_f)
            fus_rows.append(rf); fus_ep.append(epf)
            fus_counts.append(info['counts'])
            invalid_total += info['invalid_ticks']
        res['arms'][name] = dict(camera_scen=cscen, leg_arm=la, draws=len(draws),
                                 draws_missing_files=n_missing, key_refusal_reasons=reasons,
                                 fused_invalid_ticks=invalid_total,
                                 camera_only=dict(stats=stats_of(wsub(cam_rows, 0, MAIN_HI)),
                                                  stats_late=stats_of(wsub(cam_rows, LATE_LO, LATE_HI)),
                                                  coverage=coverage(wsub(cam_rows, 0, MAIN_HI)),
                                                  controller=controller_view(cam_ep, sim.h0), key_refused=cam_refused,
                                                  longest_gap_s_per_draw=cam_gap),
                                 fused=dict(stats=stats_of(wsub(fus_rows, 0, MAIN_HI)),
                                            stats_late=stats_of(wsub(fus_rows, LATE_LO, LATE_HI)),
                                            coverage=coverage(wsub(fus_rows, 0, MAIN_HI)),
                                            coverage_late=coverage(wsub(fus_rows, LATE_LO, LATE_HI)),
                                            controller=controller_view(fus_ep, sim.h0), key_refused=fus_refused,
                                            gate_counts=fus_counts))
        print(name, 'cam', (res['arms'][name]['camera_only']['stats'] or {}).get('norm'),
              'fused', (res['arms'][name]['fused']['stats'] or {}).get('norm'), flush=True)
    json.dump(res, open(args.out, 'w'), indent=1, default=float)
    print('wrote', args.out)


def sim_windows_template(sim):
    return [0] * len(WIN_STARTS)


def coverage(rows_per_draw):
    tot = ok = 0
    for rows in rows_per_draw:
        for r in rows:
            tot += 1
            ok += r is not None
    return dict(windows=tot, included=ok, excluded=tot - ok, fraction_included=(ok / tot if tot else None))


def cmd_rank(args):
    """Observability of the 12 leg zeros (FUSION_NOTES 39bx item 11, dev record only): Jacobian of the leg-only hand
    change over the 0 to 5 s windows (signed x, y, z) with respect to each leg zero, by a 0.2 deg finite difference."""
    sim = Sim(os.environ['TRIM_ROOT'], args.cache)
    h0 = sim.h0
    eps = np.radians(0.2)

    def change_vec(legs_off):
        T_leg = sim.leg_pose_series(sim.legs + legs_off, sim.waist, sim.imu, 0.0)
        H = sim.hand_base_series(sim.waist, sim.arm)
        T_key = make_T(sim.truth_R[h0], sim.truth_p[h0])
        rel0 = np.linalg.inv(T_leg[h0])
        est = np.array([(T_key @ rel0 @ T_leg[i] @ H[i])[:3, 3] if i >= h0 else np.full(3, np.nan) for i in range(len(T_leg))])
        out = []
        for s0 in WIN_STARTS:
            i0 = h0 + int(round(s0 * 100))
            out.append(est[i0 + 430] - est[i0])
        return np.concatenate(out) * 1e3
    base = change_vec(np.zeros(12))
    J = np.zeros((base.size, 12))
    for j in range(12):
        off = np.zeros(12)
        off[j] = eps
        J[:, j] = (change_vec(off) - base) / (eps)     # mm per rad
    sv = np.linalg.svd(J, compute_uv=False)
    # hand change (mm) produced by 0.2 deg of the weakest unit direction
    res = dict(singular_values_mm_per_rad=sv.tolist(), smallest_mm_per_0p2deg=float(sv[-1] * eps),
               rule_threshold_mm=0.2, observable=bool(sv[-1] * eps >= 0.2), n_windows=len(WIN_STARTS))
    print(json.dumps(res, indent=1))
    json.dump(res, open(args.out, 'w'), indent=1)


def cmd_srule(args):
    """Measurement sigmas from the dev-record camera depth-noise draws (FUSION_NOTES 39bx item 7). Per draw and per
    axis: sd of the logged position error (err_mm) times sqrt(1 + 2 sum of lag 1 to 5 autocorrelations); rotation: the
    same for the rotation error of R_hand_est against the truth hand rotation. Median over draws, mean over axes."""
    sim = Sim(os.environ['TRIM_ROOT'], args.cache)
    pos_s, rot_s = [], []
    n_skip = 0
    for k in range(1, args.draws + 1):
        d = cam_draw(args.cam_dir, 'noise', k)
        if d is None or d.get('status') == 'key_refused':
            continue
        # frames whose 100 Hz tick falls outside the cached record (the 20.0 s row lies one tick past a 20 s hold
        # on the cached grid) are dropped and counted; they have no truth to compare with.
        rows = []
        for r in d['rows']:
            if not r.get('ok'):
                continue
            i = int(round(float(r['t']) * 100)) + sim.h0
            if i >= len(sim.hand_truth_R):
                n_skip += 1
                continue
            rows.append((r, i))
        if len(rows) < 30:
            continue
        e = np.array([r['err_mm'] for r, _ in rows]) * 1e-3
        rv = []
        for r, i in rows:
            Rt = sim.hand_truth_R[i]
            Re = np.array(r['R_hand_est'], float)
            rv.append(Rot.from_matrix(Re @ Rt.T).as_rotvec())
        rv = np.array(rv)
        def infl(x):
            out = []
            for a in range(3):
                z = x[:, a] - x[:, a].mean()
                v = np.var(z)
                acc = 0.
                for lag in range(1, 6):
                    acc += np.sum(z[:-lag] * z[lag:]) / (len(z) * v) if v > 0 else 0.
                out.append(np.sqrt(v * max(1 + 2 * acc, 1.)))
            return np.array(out)
        pos_s.append(infl(e))
        rot_s.append(infl(rv))
    # one scalar per quantity: median over draws of the mean over the three axes (the filter uses one sigma per axis)
    res = dict(draws=len(pos_s), frames_skipped_off_record=n_skip,
               s_pos_mm=float(np.median(np.mean(pos_s, axis=1))) * 1e3,
               s_rot_deg=float(np.degrees(np.median(np.mean(rot_s, axis=1)))),
               per_axis_pos_mm=(np.median(pos_s, axis=0) * 1e3).tolist(),
               per_axis_rot_deg=np.degrees(np.median(rot_s, axis=0)).tolist())
    print(json.dumps(res, indent=1))
    json.dump(res, open(args.out, 'w'), indent=1)


def main():
    ap = argparse.ArgumentParser()
    sub = ap.add_subparsers(dest='cmd', required=True)
    c = sub.add_parser('cache')
    c.add_argument('--log', required=True)
    c.add_argument('--out', required=True)
    g = sub.add_parser('srule')
    g.add_argument('--cache', required=True)
    g.add_argument('--cam-dir', required=True)
    g.add_argument('--draws', type=int, default=40)
    g.add_argument('--out', required=True)
    k = sub.add_parser('rank')
    k.add_argument('--cache', required=True)
    k.add_argument('--out', required=True)
    r = sub.add_parser('run')
    r.add_argument('--cache', required=True)
    r.add_argument('--cam-dir', required=True)
    r.add_argument('--draws-leg', type=int, default=200)
    r.add_argument('--draws-cam', type=int, default=32)
    r.add_argument('--out', required=True)
    r.add_argument('--skip-leg', action='store_true')
    r.add_argument('--role', default='dev')
    r.add_argument('--ladder-names', default='')
    args = ap.parse_args()
    if args.cmd == 'cache':
        cache(args.log, args.out)
    elif args.cmd == 'rank':
        cmd_rank(args)
    elif args.cmd == 'srule':
        cmd_srule(args)
    else:
        cmd_run(args)


if __name__ == '__main__':
    main()
