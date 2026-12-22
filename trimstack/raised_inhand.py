"""DEVELOPMENT (validation/insert_tail_study/INHAND_RAISED_NOTES.md). In-hand pose of the part in the raised, settled hold,
from the EXISTING wrist-camera estimator (inhand.estimate_in_hand, dense CAD association, selection 4l, the same call
as reestimate.estimate_from_sample with dense_assoc=True). No new estimator is written here.

Sensor-only interface. The settle hook passes only:
  vroot         wrist root model directory (the public robot kinematics and the wrist_cam)
  frames        a list of (frame_time_s, depth, joints): wrist_cam depth in metres (540 x 960), the arm encoders
                (43 values, the policy's joint vector)
  prior         4x4 wrist-to-part, the grasp-time estimate (not the planner's assumption and never truth)
  calibration   dict(X=4x4 wrist-to-camera, cov=covariance) from the run's calibration
  cad_file      public part CAD path
  now_s         the time of the request (for the frame-age gate); None means no age check beyond zero
Option 'retry' (follow-up 4) takes live frames as (t, depth, joints, joint_rate_rad_s): the joint rate is the largest
encoder rate over the arm. It tries at most three frames in order, runs rule R1 per frame (seven starts about the grip
pivot, the last accepted estimate as the first start), refuses a frame not at rest or outside 60 mm / 25 deg of the last
accepted estimate, and returns 'in-hand pose unknown' after three refusals. Only the grip pivot (policy knowledge from the
grasp library, part frame, metres) is an extra input.
Nothing else reaches this module: no simulator object, no part pose, no contact, no segmentation, no truth. The
leakage test in test_raised_inhand.py checks the imports and the signature, and checks at run time what the estimator
receives.

Output: dict with ok, reason, pose (wrist-to-part 4x4 or None), time_s (time stamp of the latest accepted frame),
n_frames, n_accepted, frame reasons, spread (max deviation of accepted frames from their mean, mm and deg),
covariance_single (6x6, first accepted frame's estimator covariance, no fusion credit), covariance_fused (6x6, the
single-frame covariance divided by the accepted count; optimistic because the calibration part is systematic and is
not averaged out), and the distance of the output from the prior (diagnostic).
"""
import numpy as np
from scipy.spatial.transform import Rotation

from . import inhand

CAM = 'wrist_cam'
FRAME_HW = (540, 960)          # wrist_cam depth frame, sensor contract (reestimate.FRAME_HW)
SELECTION = '4l'               # dense CAD association: the dense arm of the study (reestimate dense_assoc=True)
MAX_FRAMES = 4                 # 4 frames at 25 fps span 0.12 s, inside the estimator's 0.15 s frame-age limit when now_s is
                               # the newest frame time (5 frames span 0.16 s and the oldest would be refused as stale).
                               # The study used 5 frames with the age check off; its 1/3/5 numbers are not affected.
AGREE_MM = 5.                  # accepted frames must agree pairwise within this (the held-out wrong-cluster criterion)
AGREE_DEG = 3.


def _refusal(reason, frames=0, reasons=None):
    return dict(ok=False, reason=reason, pose=None, time_s=None, n_frames=frames, n_accepted=0,
                frame_reasons=reasons or [], spread=None, covariance_single=None, covariance_fused=None,
                prior_offset_mm=None, prior_offset_deg=None)


def _rot_deg(R):
    return float(np.degrees(np.linalg.norm(Rotation.from_matrix(R).as_rotvec())))


def _mean_pose(Ts):
    out = np.eye(4)
    out[:3, :3] = Rotation.from_matrix(np.stack([T[:3, :3] for T in Ts])).mean().as_matrix()
    out[:3, 3] = np.mean([T[:3, 3] for T in Ts], axis=0)
    return out


def _spread(Ts, mean):
    """Largest pairwise translation (mm) and rotation (deg) difference among the accepted frames (agreement is pairwise,
    so one outlier cannot hide behind the mean)."""
    mm, deg = 0., 0.
    for i, A in enumerate(Ts):
        for B in Ts[i + 1:]:
            mm = max(mm, float(np.linalg.norm(A[:3, 3] - B[:3, 3]) * 1e3))
            deg = max(deg, _rot_deg(A[:3, :3].T @ B[:3, :3]))
    return dict(mm=round(mm, 4), deg=round(deg, 4))


def estimate(vroot, frames, prior, calibration, cad_file, now_s=None, max_frames=MAX_FRAMES):
    """Fuse up to max_frames of the newest wrist_cam frames of the raised hold. Returns the dict described in the module
    docstring.

    A frame is used only if the estimator accepts it. Accepted frames are fused by mean pose when they agree pairwise
    within AGREE_MM / AGREE_DEG; otherwise the result is refused ('frames_disagree') and no pose is returned.
    The estimator's own gates (prior distance, weak covariance, ambiguity, frame age) apply unchanged. The frame age is
    now_s minus the frame time; with now_s None it is measured from the newest frame of the set.
    """
    frames = list(frames)[-max_frames:]
    if not frames:
        return _refusal('no frames')
    if prior is None or np.asarray(prior, float).shape != (4, 4) or not np.isfinite(np.asarray(prior, float)).all():
        return _refusal('bad prior')
    if calibration is None or 'X' not in calibration:
        return _refusal('no calibration')
    if calibration.get('cov') is None:
        return _refusal('no calibration')
    prior = np.asarray(prior, float)
    X = np.asarray(calibration['X'], float)
    if X.shape != (4, 4) or not np.isfinite(X).all():
        return _refusal('bad calibration')
    newest = max(float(f[0]) for f in frames)
    times = [float(f[0]) for f in frames]
    if any(b <= a for a, b in zip(times, times[1:])):
        return _refusal('frame times not increasing')
    accepted, reasons, cov_first = [], [], None
    for t_frame, depth, joints in frames:
        depth = np.asarray(depth)
        if depth.shape != FRAME_HW:
            reasons.append('bad depth shape')
            continue
        joints = np.asarray(joints, float)
        if joints.shape != (43,) or not np.isfinite(joints).all():
            reasons.append('bad joints')
            continue
        age = (newest if now_s is None else float(now_s)) - float(t_frame)
        est = inhand.estimate_in_hand(vroot, CAM, depth, joints, prior, cad_file, age, calibration=calibration,
                                      selection=SELECTION)
        reasons.append(est.get('reason'))
        if est.get('ok') and est.get('T_wrist_part') is not None:
            accepted.append((float(t_frame), np.asarray(est['T_wrist_part'], float)))
            if cov_first is None and est.get('covariance') is not None:
                cov_first = np.asarray(est['covariance'], float)
    n = len(frames)
    if not accepted:
        return _refusal(reasons[0] if reasons and reasons[0] else 'no accepted frame', n, reasons)
    Ts = [T for _, T in accepted]
    mean = _mean_pose(Ts) if len(Ts) > 1 else Ts[0]
    spread = _spread(Ts, mean)
    if len(Ts) > 1 and (spread['mm'] > AGREE_MM or spread['deg'] > AGREE_DEG):
        return dict(_refusal('frames_disagree', n, reasons), n_accepted=len(Ts), spread=spread)
    pose_offset_mm = float(np.linalg.norm(mean[:3, 3] - prior[:3, 3]) * 1e3)
    pose_offset_deg = _rot_deg(prior[:3, :3].T @ mean[:3, :3])
    cov_single = cov_first.tolist() if cov_first is not None else None
    cov_fused = (cov_first / len(Ts)).tolist() if cov_first is not None else None
    return dict(ok=True, reason='registered', pose=mean.round(8).tolist(), time_s=round(accepted[-1][0], 6), n_frames=n,
                n_accepted=len(Ts), frame_reasons=reasons, spread=spread, covariance_single=cov_single,
                covariance_fused=cov_fused, prior_offset_mm=round(pose_offset_mm, 4),
                prior_offset_deg=round(pose_offset_deg, 4))


SETTLE_OPTIONS = ('off', 'wrist', 'retry')

# ---- option 'retry' (registered in INHAND_RAISED_NOTES.md, follow-up 4): live frames in order, rule R1 per frame, first
# accepted frame counts, at most RETRY_TRIES; then the outcome 'in-hand pose unknown' (no insertion).
RETRY_TRIES = 3
REST_RAD_S = 0.02                # encoder rate limit (rad/s, largest arm joint); the hold must be at rest
SANITY_MM = 60.                  # sanity check against the last accepted estimate
SANITY_DEG = 25.
START_DEG = 15.                  # remedy starts: the last accepted pose and six rotations of 15 deg about G
UNKNOWN_REASON = 'in-hand pose unknown'
MERGE_MM, MERGE_DEG = inhand.REFINE['merge_mm'], inhand.REFINE['merge_deg']
MARGIN_POINTS = inhand.REFINE['margin_points']
MIN_MEMBERS = 2


def _about(R, p):
    E = np.eye(4)
    E[:3, :3] = R
    Tp, Tm = np.eye(4), np.eye(4)
    Tp[:3, 3], Tm[:3, 3] = p, -p
    return Tp @ E @ Tm


def r1_rule(V, N, P, c, starts):
    """Rule R1 (as corrected in follow-up 2c): dense refinement of every start; a start whose refinement fails refuses
    ('start_failed'); clusters within MERGE_MM / MERGE_DEG; the winner must have at least MIN_MEMBERS starts and must beat
    every other cluster by MARGIN_POINTS support points. Returns (T or None, reason)."""
    if not starts:
        return None, 'no accepted start', None
    cands = []
    for k, T in enumerate(starts):
        out = inhand.refine_dense(V, N, P, c, np.asarray(T, float)[:3, :3], np.asarray(T, float)[:3, 3])
        if out is None:
            return None, 'start_failed', None
        R, t, _its = out
        Tn = np.eye(4)
        Tn[:3, :3], Tn[:3, 3] = R, t
        cands.append(dict(T=Tn, n1=inhand.tight_support(V, N, P, c, R, t), idx=k))
    clusters = []
    for x in sorted(cands, key=lambda x: -x['n1']):
        for cl in clusters:
            y = cl['lead']
            if (np.linalg.norm(x['T'][:3, 3] - y['T'][:3, 3]) * 1e3 < MERGE_MM and
                    _rot_deg(x['T'][:3, :3].T @ y['T'][:3, :3]) < MERGE_DEG):
                cl['members'] += 1
                break
        else:
            clusters.append(dict(lead=x, members=1))
    clusters.sort(key=lambda cl: -cl['lead']['n1'])
    best = clusters[0]
    for cl in clusters[1:]:
        if best['lead']['n1'] - cl['lead']['n1'] < MARGIN_POINTS:
            return None, 'ambiguous', None
    if best['members'] < MIN_MEMBERS:
        return None, 'lone_start', None
    return best['lead']['T'], 'ok', best['lead']['idx']


def frame_r1(vroot, depth, joints, last, calibration, cad_file, pivot_part_m, age_s=0.0):
    """Rule R1 on one frame: seven starts (the last accepted estimate and six 15 deg rotations about the grip pivot G,
    given in the part frame in metres), each through the estimator (fast path, equal to the reference on the study's
    15 instants), then r1_rule. Returns dict(T, reason, n_points, n_accepted_starts). Sensor-only inputs."""
    depth = np.asarray(depth)
    joints = np.asarray(joints, float)
    V, N, P, c = inhand.observed_points(vroot, CAM, depth, joints, last, cad_file, calibration)
    if len(P) < inhand.GATE['points']:
        return dict(T=None, reason='no visible surface', n_points=int(len(P)), n_accepted_starts=0)
    pivot = (last @ np.append(np.asarray(pivot_part_m, float), 1.))[:3]
    starts = [last]
    for ax in np.eye(3):
        for sg in (-1., 1.):
            Rm = Rotation.from_rotvec(np.radians(START_DEG * sg) * ax).as_matrix()
            starts.append(_about(Rm, pivot) @ last)
    acc, covs = [], []
    for Ps in starts:
        est = inhand.estimate_in_hand(vroot, CAM, depth, joints, Ps, cad_file, float(age_s), calibration=calibration,
                                      selection=SELECTION, fast=True)
        if est.get('ok') and est.get('T_wrist_part') is not None:
            acc.append(np.asarray(est['T_wrist_part'], float))
            covs.append(None if est.get('covariance') is None else np.asarray(est['covariance'], float))
    T, why, win = r1_rule(V, N, P, c, acc)
    cov = None if win is None else covs[win]     # the winning cluster's lead start: its own estimator covariance
    return dict(T=None if T is None else T, reason=why, n_points=int(len(P)), n_accepted_starts=len(acc), covariance=cov)


def retry(vroot, frames, last, calibration, cad_file, pivot_part_m, now_s=None):
    """Option 'retry'. frames: live wrist_cam frames in capture order, each (t_s, depth, joints, joint_rate_rad_s); the
    joint rate is the largest encoder rate over the arm (from the encoders, not the simulator). Only the first RETRY_TRIES
    frames are tried. A frame is tried only if the hold is at rest (rate <= REST_RAD_S). A frame is accepted when R1 accepts
    it, its pose is within SANITY_MM / SANITY_DEG of the last accepted estimate, and the part surface is visible. The first
    accepted frame counts. After the last try the outcome is UNKNOWN_REASON with no pose. Every try is logged with its time
    and reason."""
    if last is None or np.asarray(last, float).shape != (4, 4) or not np.isfinite(np.asarray(last, float)).all():
        return dict(ok=False, reason='bad prior', pose=None, time_s=None, tries_used=0, attempts=[])
    if calibration is None or calibration.get('cov') is None or 'X' not in calibration:
        return dict(ok=False, reason='no calibration', pose=None, time_s=None, tries_used=0, attempts=[])
    X = np.asarray(calibration['X'], float)
    if X.shape != (4, 4) or not np.isfinite(X).all():
        return dict(ok=False, reason='bad calibration', pose=None, time_s=None, tries_used=0, attempts=[])
    last = np.asarray(last, float)
    attempts = []
    prev_t = None
    for fr in list(frames)[:RETRY_TRIES]:
        t = float(fr[0])
        rate = fr[3] if len(fr) > 3 else None
        if not np.isfinite(t):
            attempts.append(dict(t=t, reason='bad frame time'))
            continue
        if prev_t is not None and t <= prev_t:
            attempts.append(dict(t=t, reason='frame time not increasing'))
            continue
        prev_t = t
        if rate is None or not np.isfinite(float(rate)) or abs(float(rate)) > REST_RAD_S:
            attempts.append(dict(t=t, reason='not at rest', rate=None if rate is None else round(float(rate), 4)))
            continue
        age = 0.0 if now_s is None else float(now_s) - t
        if not (0.0 <= age <= inhand.MAX_AGE_S):
            attempts.append(dict(t=t, reason='frame age out of limit', age_s=round(age, 4)))
            continue
        depth = np.asarray(fr[1])
        if depth.shape != FRAME_HW:
            attempts.append(dict(t=t, reason='bad depth shape'))
            continue
        joints = np.asarray(fr[2], float)
        if joints.shape != (43,) or not np.isfinite(joints).all():
            attempts.append(dict(t=t, reason='bad joints'))
            continue
        r = frame_r1(vroot, depth, joints, last, calibration, cad_file, pivot_part_m, age_s=age)
        if r['T'] is None:
            attempts.append(dict(t=t, reason=r['reason'], n_points=r['n_points'], accepted_starts=r['n_accepted_starts']))
            continue
        T = np.asarray(r['T'], float)
        off_mm = float(np.linalg.norm(T[:3, 3] - last[:3, 3]) * 1e3)
        off_deg = _rot_deg(last[:3, :3].T @ T[:3, :3])
        if off_mm > SANITY_MM or off_deg > SANITY_DEG:
            attempts.append(dict(t=t, reason='sanity: %.1f mm / %.1f deg from last accepted' % (off_mm, off_deg)))
            continue
        attempts.append(dict(t=t, reason='registered', accepted_starts=r['n_accepted_starts']))
        return dict(ok=True, reason='registered', pose=T.round(8).tolist(), time_s=round(t, 6),
                    tries_used=len(attempts), attempts=attempts, sanity_offset_mm=round(off_mm, 3),
                    sanity_offset_deg=round(off_deg, 3),
                    covariance=None if r.get('covariance') is None else np.asarray(r['covariance'], float).round(10).tolist())
    return dict(ok=False, reason=UNKNOWN_REASON, pose=None, time_s=None, tries_used=len(attempts), attempts=attempts,
                covariance=None)


def settle_hook(option, vroot, frames, prior, calibration, cad_file, now_s=None, pivot_part_m=None):
    """Entry for the settle hook (--inhand-remeasure off | wrist | retry; default off). With option 'off' it returns None
    without any call (the caller's default path is unchanged). With 'wrist' it returns estimate(...). With 'retry' it returns
    retry(...) with prior = the last accepted estimate and pivot_part_m = the grip pivot (part frame, metres, from the grasp
    library). Sensor-only inputs; nothing else is accepted."""
    if option is None or option == 'off':
        return None
    if option == 'wrist':
        return estimate(vroot, frames, prior, calibration, cad_file, now_s=now_s)
    if option == 'retry':
        if pivot_part_m is None:
            raise ValueError('retry needs the grip pivot pivot_part_m (part frame, metres)')
        return retry(vroot, frames, prior, calibration, cad_file, pivot_part_m, now_s=now_s)
    raise ValueError('unknown settle in-hand option: %r' % (option,))
