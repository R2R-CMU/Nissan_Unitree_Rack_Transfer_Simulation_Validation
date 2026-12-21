"""DEVELOPMENT (NOTES 39ae amendment 8; flag --milestone-reestimate in insert_bench, default off).

Policy-side in-hand re-estimate at the align-at-mouth hold, from one wrist_cam depth frame and the encoders only.

Leakage boundary. estimate_from_sample takes a policy Sample, the library prior, the wrist-root path and the calibration.
It never receives the simulator, the bench, the part pose or any truth value (its signature is checked in
test_reestimate). WristSensor is the only simulator-facing object: it renders the wrist_cam depth of the wrist-root
scene at the encoder state and reads the IMU and clock, the same as the engine's capture. error_vs_truth is
evaluation only and is never passed to the estimator.
"""
import hashlib
from pathlib import Path

import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation

from .engine import scene_for, model, capture_depth, hold_noise
from .inhand import estimate_in_hand, finite_or_none, refused
from .inhand_calibration import load_calibration
from .policy import Sample, cad_path
from .sensor_contract import validate

REESTIMATE_HOLD_S = 1.0       # the still hold at the align pose before the estimate is taken
BUDGET_MM = 3.40              # NOTES 2030: in-hand translation term of the band check
BUDGET_DEG = 1.00             # NOTES 2030: in-hand rotation term of the band check
SLOT = 'S15'                  # bench part slot (CAD path of the policy's part)
FRAME_HW = (540, 960)         # wrist_cam depth frame, sensor contract


def _sha256(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def calibration_for(vroot, calibration_path):
    """Policy calibration (X, cov) for the wrist root, checked as the engine checks it (same wrist model SHA)."""
    cal = load_calibration(calibration_path)
    if cal['record']['wrist_approach_sha'] != _sha256(Path(vroot) / 'approach.xml'):
        raise ValueError('Calibration is for another wrist model')
    return dict(X=cal['X'], cov=cal['cov'])


def estimate_from_sample(sample, vroot, prior, calibration, dense_assoc=False):
    """One policy-side estimate. Inputs: sample.wrist_depth and sample.wrist_frame_s (validated against sample.t),
    sample.joints (encoders), the library prior (4x4, wrist to part), the public CAD path and the calibration.
    Returns the estimator record (ok, T_wrist_part or None, reason, ...). Nothing is substituted on refusal.
    dense_assoc (NOTES 39ae amendment 12, default off): selection '4l' (dense CAD association) instead of the default
    sparse association. Off passes selection=None, the same call as before the flag."""
    if not isinstance(sample, Sample):
        raise ValueError('estimate_from_sample takes a policy Sample')
    validate(sample)
    if sample.wrist_depth is None:
        return refused('wrist_cam', 'no wrist frame in this sample')
    root = Path(vroot)
    extra = dict(selection='4l') if dense_assoc else {}     # flag off: the call is exactly the amendment-8 call
    return estimate_in_hand(root, 'wrist_cam', sample.wrist_depth, sample.joints, np.asarray(prior, float),
                            cad_path(root, SLOT), float(sample.t - sample.wrist_frame_s), calibration=calibration, **extra)


def registration_record(est, frame_age_s, cluster=None):
    """Per-frame registration record for the run record (logging only; no decision reads it). Fields: ok, reason, inliers,
    inlier_fraction, residual_mm, sigma_t_mm, sigma_r_deg, the 4x4 wrist-to-part pose (None if not ok), the cluster label
    (None for a single frame) and the frame age in seconds."""
    T = est.get('T_wrist_part') if est.get('ok') else None
    return dict(ok=bool(est.get('ok')), reason=est.get('reason'), inliers=est.get('inliers'),
                inlier_fraction=finite_or_none(est.get('inlier_fraction')), residual_mm=finite_or_none(est.get('residual_mm')),
                sigma_t_mm=finite_or_none(est.get('sigma_t_mm')), sigma_r_deg=finite_or_none(est.get('sigma_r_deg')),
                pose=None if T is None else np.round(np.asarray(T, float), 6).tolist(),
                cluster=cluster, frame_age_s=round(float(frame_age_s), 6))


def safe_registration_record(est, frame_age_s, cluster=None):
    """registration_record inside containment: a logging error is recorded in the record, never raised (the run's
    decisions never depend on it)."""
    try:
        return registration_record(est, frame_age_s, cluster)
    except Exception as exc:
        return dict(ok=bool(est.get('ok')) if isinstance(est, dict) else None, logging_error=str(exc)[:200])


class WristSensor:
    """Simulator-facing sensor. Renders the wrist_cam depth of the wrist-root scene at the bench's encoder state.
    The bench simulation is only read (qpos, qvel, time, IMU sensors); nothing is written back into it."""

    def __init__(self, vroot):
        self.vroot = Path(vroot)
        self.m = model(scene_for(SLOT, 'standard', True, self.vroot))
        self.d = mj.MjData(self.m)
        self.r = mj.Renderer(self.m, height=FRAME_HW[0], width=FRAME_HW[1], max_geom=max(5200, self.m.ngeom + 250))

    def sample(self, sim, rng):
        """Policy Sample at the simulator's current state (encoders, IMU, clock) with one wrist_cam depth frame."""
        self.d.qpos[:] = sim.qpos
        self.d.qvel[:] = sim.qvel
        self.d.time = sim.time
        mj.mj_forward(self.m, self.d)
        depth, frame_s = capture_depth(self.r, self.d, 'wrist_cam')
        depth = hold_noise(depth, rng)
        t = round(float(sim.time), 6)
        return Sample(t=t, joints=np.array(sim.qpos[7:50], float), rates=np.array(sim.qvel[6:49], float),
                      gyro=np.array(sim.sensor('imu-pelvis-angular-velocity').data, float),
                      accel=np.array(sim.sensor('imu-pelvis-linear-acceleration').data, float),
                      tactile=None, wrist_depth=depth, wrist_frame_s=frame_s), frame_s

    def close(self):
        self.r.close()


def error_vs_truth(T_est, truth_T):
    """EVALUATION ONLY (never an estimator input): translation (mm) and rotation (deg) of the estimate against the
    simulator's wrist-to-part pose at the same instant. The engine's hold_error convention (engine.py hold_error)."""
    Te = np.asarray(T_est, float)
    Tt = np.asarray(truth_T, float)
    err_mm = float(np.linalg.norm(Te[:3, 3] - Tt[:3, 3]) * 1e3)
    err_deg = float(np.degrees(np.linalg.norm(Rotation.from_matrix(Te[:3, :3].T @ Tt[:3, :3]).as_rotvec())))
    return dict(err_mm=round(err_mm, 4), err_deg=round(err_deg, 4))


def mean_pose(Ts):
    """Fusion of accepted wrist-to-part estimates (NOTES 39ae amend. 9): mean translation and scipy's rotation mean (the
    quaternion average). Scipy's Rotation.mean is an L2 mean on SO(3) for close rotations; not separately checked against an SVD projection."""
    Ts = [np.asarray(T, float) for T in Ts]
    out = np.eye(4)
    out[:3, :3] = Rotation.from_matrix(np.stack([T[:3, :3] for T in Ts])).mean().as_matrix()
    out[:3, 3] = np.mean([T[:3, 3] for T in Ts], axis=0)
    return out


def within_budget(err):
    return bool(err['err_mm'] <= BUDGET_MM and err['err_deg'] <= BUDGET_DEG)
