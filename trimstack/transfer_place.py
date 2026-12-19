"""Dock -> insert stage for the transfer (TRIM_TRANSFER_PLACE=1, development only, default off).

Policy side. Inputs are sensor-only: head depth at the dock, joint encoders, the IMU attitude (roll and pitch), the
navigation's destination fit (range b and lateral y), and the accepted 4l in-hand pose. No simulator truth and no
evaluator import (the placement score is computed by the evaluator, trimstack/carry_eval.py).

Base estimate (pelvis pose in the destination frame, planner convention): x = -b, y = lateral, z = nominal pelvis
height, yaw = the bias-free rack-front heading. The bias-free heading comes from unloaded_dock.rack_front on a model
whose base yaw is zero and whose roll and pitch come from the IMU, so the fit is an absolute yaw (no odometry bias).
Validated offline on three sim runs (truth x = -b within 2 mm, y within 5 mm, yaw within 0.17 deg).
"""
import numpy as np
from scipy.spatial.transform import Rotation

PLACE_BASE_Z = 0.78420218      # nominal pelvis height in the dock (planner convention)
PLACE_SETTINGS = dict(          # c80 settings of the bench (validation/insert_tail_study/NOTES.md, per-finger release)
    squeeze=0.3, raise_order='slerp', open_order='thumb_last', release_mode='open', open_frac=0.5,
    finger_open=(1.0, 0.5, 1.0), retract_reverse=True, retract_nudge_m=0.001, retract_nudge_dir=(0., 0., 1.),
    stop_m=-1.0, place=True, stop_insert=True)
STALL_ARM_RAD = .02            # proprioception only: right-arm lag over its baseline during the insert (bench TRIG_ARM_RAD)
STALL_TICKS = 20               # sustained for this many 1 ms ticks (bench TRIG_TICKS)
ARM = slice(29, 36)            # right arm motors, actuator order (bench ARM)
BASE_TICKS = 50                # the lag baseline is the mean over the first ticks of the insert
DT = .001


def base_estimate(b, lateral_y, heading_rad):
    """Planner base (wxyz quaternion) from the destination fit: pelvis x = -b, y = lateral, yaw = bias-free heading."""
    q = Rotation.from_euler('z', float(heading_rad)).as_quat()          # x, y, z, w
    return np.array([-float(b), float(lateral_y), PLACE_BASE_Z, q[3], q[0], q[1], q[2]], float)


def level_quat(roll, pitch):
    """Attitude with yaw zero and the given roll and pitch (wxyz), for the yaw-free rack fit."""
    q = Rotation.from_euler('ZYX', [0., float(pitch), float(roll)]).as_quat()
    return np.array([q[3], q[0], q[1], q[2]], float)


def imu_roll_pitch(imu_wxyz):
    """Roll and pitch (rad) of the integrated IMU attitude (wxyz). Yaw is discarded: the gyro yaw drifts."""
    w, x, y, z = np.asarray(imu_wxyz, float) / np.linalg.norm(imu_wxyz)
    yaw, pitch, roll = Rotation.from_quat([x, y, z, w]).as_euler('ZYX')
    return float(roll), float(pitch)


def plan_insert(root, base, T_wrist_part, q_joints, candidate, arm_order, dest_slot='D01'):
    """Planner segments [(name, seconds, angles, ff)] with the c80 settings. Raises on any rejection (the caller holds)."""
    from .insert_plan import InsertPlanner
    planner = InsertPlanner(root, dest_slot, base, torso_align=np.array([-0.2, 0., 0.]),
                            torso_end=np.array([0.85, 0.30, 0.40]), z_c=1.17)
    if not np.array_equal(np.asarray(planner.arm.order), np.asarray(arm_order)):
        raise ValueError('planner actuator order differs from the carry arm')
    q_hold = np.zeros(50)
    q_hold[7:50] = np.asarray(q_joints, float)                       # joint order, as the planner reads it
    segments = planner.plan(q_hold, np.asarray(T_wrist_part, float), candidate, **PLACE_SETTINGS)
    return segments, dict(planner.report)


def _smooth_index(u, n):
    """Pick smoothstep between postures, as the bench runs its segments: returns (index, fraction)."""
    frac = (3. - 2. * u) * u * u * (n - 1)
    k = min(int(frac), n - 2) if n > 1 else 0
    return k, frac - k


class SegmentTrack:
    """Runs planned segments on the actuator-order PD law. Proprioception only (encoders, rates, the plan)."""

    def __init__(self, segments, kp, kd, limit, stall_thresh=STALL_ARM_RAD, stall_ticks=STALL_TICKS):
        self.segments = [(str(n), float(s), np.asarray(a, float), np.asarray(f, float)) for n, s, a, f in segments]
        self.kp, self.kd, self.limit = np.asarray(kp, float), np.asarray(kd, float), np.asarray(limit, float)
        self.k = 0
        self.t = 0.
        self.stall_thresh, self.stall_ticks = float(stall_thresh), int(stall_ticks)
        self.stall_streak = 0
        self.stall = None
        self.done = False
        self.names = []
        self.arm_base = None
        self.arm_ticks = 0

    def step(self, sensed, rates, order):
        """One tick. sensed, rates: joint order; order: actuator index -> joint index map. Returns (cmd, stalled)."""
        if self.done:
            return np.zeros(len(self.kp)), False
        name, seconds, angles, ff = self.segments[self.k]
        if not self.names or self.names[-1] != name:
            self.names.append(name)
        self.t += DT
        u = min(1., self.t / seconds) if seconds > 0 else 1.
        n = len(angles)
        k, s = _smooth_index(u, n)
        target = angles[k] + s * (angles[k + 1] - angles[k]) if n > 1 else angles[0]
        f = ff[k] + s * (ff[k + 1] - ff[k]) if n > 1 else ff[0]
        sen = np.asarray(sensed, float)[order]
        qd = np.asarray(rates, float)[order]
        cmd = np.clip(f + self.kp*(target - sen) - self.kd*qd, -self.limit, self.limit)
        stalled = False
        if name == 'insert':
            # stall detector on the right arm: lag of the sensed arm behind the plan, over its baseline (bench TRIG rule).
            # The legs are not driven by the plan (navigation's stand holds them), so the legs are not used here.
            self.arm_ticks += 1
            lag = float(np.abs(target[ARM] - sen[ARM]).max())
            if self.arm_ticks <= BASE_TICKS:
                self.arm_base = lag if self.arm_base is None else self.arm_base + (lag - self.arm_base) / self.arm_ticks
            over = lag - (self.arm_base or 0.) if self.arm_ticks > BASE_TICKS else 0.
            self.stall_streak = self.stall_streak + 1 if over > self.stall_thresh else 0
            if self.stall_streak >= self.stall_ticks:
                self.stall = dict(segment=name, u=round(u, 4), arm_lag_rad=round(lag, 5), arm_base_rad=round(self.arm_base or 0., 5))
                self.done = True
                stalled = True
        if not stalled and self.t >= seconds:
            self.k += 1
            self.t = 0.
            if self.k >= len(self.segments):
                self.done = True
        return cmd, stalled
