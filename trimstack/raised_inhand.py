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


SETTLE_OPTIONS = ('off', 'wrist')


def settle_hook(option, vroot, frames, prior, calibration, cad_file, now_s=None):
    """Entry for the settle hook (proposed option --settle-inhand, values off | wrist; default off). With option 'off' it
    returns None without any call (the caller's default path is unchanged). With 'wrist' it returns estimate(...).
    Same sensor-only inputs as estimate; nothing else is accepted."""
    if option is None or option == 'off':
        return None
    if option != 'wrist':
        raise ValueError('unknown settle in-hand option: %r' % (option,))
    return estimate(vroot, frames, prior, calibration, cad_file, now_s=now_s)
