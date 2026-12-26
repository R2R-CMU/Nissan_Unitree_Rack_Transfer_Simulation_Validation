"""DEVELOPMENT, default off (TRIM_INSERT_CONT=<path npz> or 'hold'): continuation after the transit test (S0-15).

Take-over: the first tick at which legs_quiet holds (see below) after the transit leg has ended with ok; the foot
distance is checked from the leg encoders. From that tick the legs are the BalanceHold torques (standhold.py,
controller 'lqr'), with the difference between the applied torque at take-over and the balance torque at take-over
decaying with (1 - w), so the first output equals the torque applied on the previous tick and the feedback is kept.
The waist and right arm follow the joint path file (PD about the path, with its derivative), unless the run is
hold-only. The run ends after the hold. Falls (IMU tilt above TILT_FAIL_RAD) and a missed rest gate end the run
with a FAILED reason.
Path file (npz): t (N,), q (N, 8), joint_names: the 8 names of PATH_JOINTS in any order (mapped by name).
"""
import hashlib
import json
import os
import time

import numpy as np
import mujoco as mj
from scipy.spatial.transform import Rotation as Rot

from . import standlqr as LQ
from .standlqr import ankle_rel, pelvis_estimate
from .tablelaw import TakeoverSupervisor
from . import pressure_point as PP

PATH_JOINTS = ('right_shoulder_pitch_joint', 'right_shoulder_roll_joint', 'right_shoulder_yaw_joint', 'right_elbow_joint',
               'right_wrist_roll_joint', 'right_wrist_pitch_joint', 'right_wrist_yaw_joint', 'waist_yaw_joint')   # planner order
BLEND_S = float(os.environ.get('TRIM_INSERT_BLEND_S', '0.5'))   # blend from the applied torque at take-over to the balance torque (s); S0-16a2 sets 0.05 by env, default unchanged
INS_LAW_BLEND_S = 1.5  # insert mode: the arm hold law starts at the last applied leg torque and blends over this time (S0-16)
INS_LAW_SWITCH_S = 2.0 # the arm hold law is switched in this long after the arm start (simulated time: the switch is repeatable)
INS_LAW_BUILD_TIMEOUT_S = 30.0  # the switch waits at most this long (wall clock) for the build; then FAILED
ARM_START_SMOOTH_S = 1.0    # insert mode: arm-start torque offset decays to zero over this time (smoothstep)
ARM_START_TOL_RAD = 0.15   # insert mode: measured arm vs path row 0 at the arm start; beyond this the run fails
INSERT_LABEL = dict(own='own state, diagnostic; not a placed part', truth='truth fed, diagnostic')   # by the source of W and pelvis (state_mode): policy side or harness; neither is ever counted as a placed part
NONFINITE_TICKS = 20   # non-finite sensors: last finite value for this many ticks, then the run ends (S0-15 point 4)
# Lag rules (A and B) are OFF (coordinator 2026-12-23): the linear expected-lag curve is not usable early in the move. Only the
# foot monitor trips until a measured curve exists from the short test.
MONITOR_RULE_A = False
MONITOR_RULE_B = False
MONITOR_LAG_DEG = 1.5   # rule A threshold (used only when MONITOR_RULE_A)
MONITOR_LAG_FALL_S = 0.5   # ... or the lag still grows after the expected lag has been falling this long
MONITOR_FOOT_DEG = 1.5  # S0-15 point 2 (coordinator): foot tilt second trigger at 1.5 deg for 50 ms; the first trigger is the pressure point
PP_EVAL_S = 0.005          # pressure point evaluated every 5 ms (a forward pass per call); the 30 ms freeze still holds at this rate
# foot-pose difference (ankle-to-ankle vector, IMU frame) against its switch value
MONITOR_FOOT_S = 0.05   # ... sustained for this long
HOLD_S = 1.0           # hold of the last path posture before the end (path runs, s)
# legs_quiet: closeout.windowed_quiet (dev/dock-one-controller bff4ac62d) without its camera term, by coordinator decision
# (2026-12-23): same 0.3 s window, same leg-rate and gyro limits; the foot test is the encoder foot-distance check.
REST_WIN_S = 0.3
REST_LEG_MEAN = 0.25   # mean L2 norm of the 12 leg joint rates over the window (rad/s)
REST_GYRO_MEAN = 0.15  # mean L2 norm of the pelvis gyro over the window (rad/s)
FOOT_DRIFT_M = 0.003   # the two ankle bodies move less than 3 mm relative to each other over the window
DEADLINE_S = 3.0       # no legs_quiet within this time after the transit leg ended: FAILED
TILT_FAIL_RAD = 0.26   # tilt of the pelvis z axis away from its reference attitude above this ends the run (15 deg; coordinator)


def load_path(fn):
    """Read and check the path file. Columns are mapped by joint name to PATH_JOINTS. Raises ValueError on a missing,
    extra or repeated name, a wrong shape, non-increasing time or non-finite values."""
    z = np.load(fn)
    names = [str(x) for x in z['joint_names']]
    if sorted(names) != sorted(PATH_JOINTS) or len(set(names)) != len(names):
        raise ValueError('path joint_names must be the 8 path joints (each once), got %s' % (names,))
    t = np.asarray(z['t'], float)
    q_file = np.asarray(z['q'], float)
    if q_file.ndim != 2 or q_file.shape != (len(t), len(names)) or len(t) < 2:
        raise ValueError('path q must be (N, 8) with N = len(t) >= 2')
    q = q_file[:, [names.index(n) for n in PATH_JOINTS]]
    if np.any(np.diff(t) <= 0):
        raise ValueError('path t must be strictly increasing')
    if not (np.all(np.isfinite(t)) and np.all(np.isfinite(q))):
        raise ValueError('path contains non-finite values')
    return t, q


def arm_gains(m, arm, names=PATH_JOINTS):
    """kp, kd, force limit of the path joints. The carry's arm arrays are indexed by ACTUATOR id (motion._Arm: kp (nu),
    limit = jnt_actfrcrange of each actuator's joint); mapping is by actuator name."""
    act = np.array([int(m.actuator(n).id) for n in names])
    return np.asarray(arm.kp, float)[act], np.asarray(arm.kd, float)[act], np.asarray(arm.limit, float)[act]


def leg_limits(m, leg_ids):
    """Torque limit of each leg actuator: the range of its joint (the actuator forcerange is zero in this model)."""
    return np.array([m.jnt_actfrcrange[int(m.actuator_trnid[int(i), 0]), 1] for i in leg_ids], float)


def feet_fn(m, ankle_bodies=('left_ankle_roll_link', 'right_ankle_roll_link')):
    """Foot distance from the leg encoders and the IMU attitude: the ankle body positions with the pelvis at the IMU
    attitude (so a sway of the pelvis does not count as foot motion). Returns f(joints43, imu_quat) -> 3-vector."""
    d = mj.MjData(m)
    lid, rid = m.body(ankle_bodies[0]).id, m.body(ankle_bodies[1]).id

    def f(joints, quat):
        d.qpos[:] = 0.0
        d.qpos[3:7] = np.asarray(quat, float) / np.linalg.norm(quat)
        d.qpos[7:50] = np.asarray(joints, float)
        mj.mj_kinematics(m, d)
        return d.xpos[lid] - d.xpos[rid]
    return f


def _z_axis(quat):
    w, x, y, z = np.asarray(quat, float) / np.linalg.norm(quat)
    return np.array([2 * (x * z + w * y), 2 * (y * z - w * x), 1 - 2 * (x * x + y * y)])


def tilt_rad(imu_quat, ref_quat):
    """Angle between the pelvis z axis now and at the reference attitude (MuJoCo wxyz). The reference is the attitude at
    the end of the transit's last lat_hold, so the 6 deg roll of the later target does not count as a fall."""
    c = float(np.dot(_z_axis(imu_quat), _z_axis(ref_quat)))
    return float(np.arccos(np.clip(c, -1.0, 1.0)))


def legs_quiet(leg_mean, gyro_mean, foot_drift):
    """True when the window means are under their limits and the foot distance moved less than FOOT_DRIFT_M.
    None (window not full) is not quiet."""
    return (leg_mean is not None and gyro_mean is not None and foot_drift is not None
            and leg_mean < REST_LEG_MEAN and gyro_mean < REST_GYRO_MEAN and foot_drift < FOOT_DRIFT_M)


def path_ref(t, q, s):
    """Reference posture and rate at s seconds after take-over. Holds the last posture after the path end."""
    qd_all = np.gradient(q, t, axis=0)
    if s >= t[-1]:
        return q[-1].copy(), np.zeros(q.shape[1])
    s = max(s, t[0])
    qr = np.array([np.interp(s, t, q[:, j]) for j in range(q.shape[1])])
    qd = np.array([np.interp(s, t, qd_all[:, j]) for j in range(q.shape[1])])
    return qr, qd


def blend_weight(s):
    """Smoothstep from 0 to 1 over BLEND_S (zero slope at both ends)."""
    u = min(max(s / BLEND_S, 0.0), 1.0)
    return 10 * u ** 3 - 15 * u ** 4 + 6 * u ** 5


def _sha(fn):
    return hashlib.sha256(open(fn, 'rb').read()).hexdigest()


def left_arm(law):
    """Whether this law object counts the real left arm (TRIM_LEFT_ARM_TERM), None without a law. Asked of the law, not of the setting: the plain TableLaw does not read it."""
    on = getattr(law, 'left_on', None)
    return None if on is None else bool(on)


def balance_record(cont):
    """Balance record of the end log. After an H take-over the balance object is _HoldTorque (no BalanceHold attributes): its record
    is the H record (S0-16a3 H6b; before this, the end log raised AttributeError and the run ended in state 'error')."""
    from . import standhold as SH
    if isinstance(cont.bal, _HoldTorque):
        return dict(h_law=True, h_built_at=cont.h_built_at, h_retake_t=cont.h_retake_t, h_retake_wall_s=cont.h_retake_wall,
                    h_build_wall_s=getattr(cont, 'h_build_wall', None), timing_mark=cont.h_timing_mark, left_arm_term=left_arm(getattr(cont.bal, 'law', None)), hold_law_left_arm_term=left_arm(getattr(cont, 'ins_law', None)))
    return SH.summary(cont.bal)


def own_pelvis(ff, joints, imu_quat):
    """Pelvis pose from the leg encoders, the policy's IMU attitude and the planted soles (no simulator truth).
    Origin: the ankle midpoint at the gate, held fixed by the planted feet (the pelvis moves opposite to the ankle midpoint seen
    from the pelvis); floor at z = 0 under the lowest sole point. Returns (position, quaternion wxyz)."""
    d = ff.d
    q = np.asarray(imu_quat, float); q = q / np.linalg.norm(q)
    d.qpos[:] = 0.0
    d.qpos[3:7] = q
    d.qpos[7:50] = np.asarray(joints, float)
    mj.mj_kinematics(ff.m, d)
    mid = 0.5 * (d.xpos[ff.m.body('left_ankle_roll_link').id] + d.xpos[ff.m.body('right_ankle_roll_link').id])
    zlow = min(float(ff._foot_points(b)[:, 2].min()) for b in ff.bids)
    return np.array([-float(mid[0]), -float(mid[1]), -zlow]), q


class _HoldTorque:
    """S0-16 take-over with the H law (two equal rows): replaces the balance law object (switch_in, torque, gyro)."""
    def __init__(self, law):
        self.law = law; self.gyro = np.zeros(3)

    def switch_in(self, t, joints, imu_quat):
        self.law.start(t, joints, imu_quat)

    def torque(self, t, joints, rates, imu_quat, legs_motor_ids):
        return np.asarray(self.law.step(t, joints, rates, imu_quat, self.gyro), float)[:12]


H_MOVE_DEG = 3.0    # H is rebuilt when a joint or the stand attitude has moved more than this from the H pose (S0-16a3; H6b: protects the gains only)
H_AVG_S = 0.2       # the H pose is the mean of the stand samples over this time
H_BUILD_S = 0.5      # H is usable exactly this long (simulated time) after its last pose sample; fixed, independent of the wall time (repeatability)
H_AGE_S = 1.0        # H older than this is rebuilt (movement limits are the real protection)
H_WAIT_S = 4.0       # the take-over waits at most this long for H; then FAILED, no balance-law fallback
H_MOVE_MM = 8.0      # rebuild when the ankle midpoint (pelvis position from planted feet) moved more than this (H6b)

class Continuation:
    """State machine: 'wait' -> 'cont' -> 'done'. Call update() once per control tick."""

    def __init__(self, path_file, m, leg_ids, make_balance, arm_gain, arm_lim, leg_lim, feet, log=print,
                 hold_s=HOLD_S, log_file=None, move=None, insert=None):
        # path_file None: hold-only run (legs only; the arm stays with the carry's own hold). Ends hold_s after take-over.
        self.hold_only = path_file is None and move is None and insert is None
        self.hold_s = float(hold_s)
        # move (S0-15 run 2, TRIM_INSERT_CONT=move): hold law first, then the table law from move['switch_t'] (once), arm held
        # at the take-over joints with gravity and part-weight feedforward. dict keys: table_factory, switch_t, expect_disp,
        # part_kg, wrist_id, arm_dofs, model. Without it the class is exactly the run 1 class.
        self.move = move
        # insert (S0-15 run 3, TRIM_INSERT_CONT=insert): hold law for the legs (pelvis reference constant, no table law); the
        # arm module plays after the take-over at insert['arm_delay_s'] (>= 2 s). insert dict: module (ArmInsertion), arm_delay_s,
        # cap_s, seated_hold_s, truth (callable t -> (W, pelvis_pos, pelvis_quat) or None; DIAGNOSTIC truth, labelled).
        if insert is not None and (move is not None or path_file is not None):
            raise ValueError('insert mode is exclusive with move and with a path file')
        if insert is not None and float(insert.get('arm_delay_s', 0.0)) < 2.0 - 1e-9:
            raise ValueError('insert mode: the arm starts at least 2 s after the take-over')
        self.insert = insert
        # S0-16 take-over gate (coordinator item 1): insert runs take over only with both feet flat (encoders and IMU only)
        self.takeover_h = insert is not None and insert.get('h_build') is not None   # S0-16a3: take over into H, no balance law
        self.h_buf = []; self.h_law = None; self.h_pose = None; self.h_pending = None; self.h_wait_t0 = None
        self.tick_hook = None      # run B (TRIM_RUN_B): optional callable(t, joints, leg_done, state, sensors); None = nothing runs
        self.sensor_feed = None    # set by the caller each tick when tick_hook is set: copies of gyro, accel, joints, depth (+ times)
        self.hook_error = None     # first exception of the hook, kept on the object (read by the driver; the tick is not affected)
        self.run_b_law_error = None       # run B: first error of the take-over law
        self.h_built_at = -1e9; self.h_timing_mark = ''; self.h_retake_t = None; self.h_retake_wall = None
        self.gate = None                  # created at the first take-over attempt (FootFlat(self.m)); insert runs only
        self._gate_on = insert is not None
        self.gate_t0 = None; self.flat_t0 = None; self.gate_met = None
        self.ins_state = 'hold' if insert is not None else None      # hold | arm
        self.ins_build = None; self.ins_law = None; self.ins_pool = None; self.ins_last_legs = None   # arm hold law (S0-16)
        self.ins_t_arm = None; self.ins_t_seat = None; self.ins_req = False; self.ins_last_arm = None
        self.ins_next_t = None; self.ins_offset = None; self.ins_cmd = None; self.ins_log_i = 0; self.ins_state_now = None
        self.m = m
        self.move_state = 'hold' if move is not None else None     # hold | table | switched | refused
        self.move_reason = ''
        self.move_log = []
        self.sup = None
        self.arm_q_ref = None
        self.arm_off = None
        self.prev_arm = None
        self.arm_t_sw = None
        self.arm_last = None
        self.feet_sw = None           # sole directions (world) at the switch, monitor reference
        self.foot_t0 = None
        self.excess_t0 = None
        self.exp_prev = None
        self.exp_fall_t0 = None
        self.lag_hist = []
        self.monitor_last = None
        self._pp = PP.PressureEstimator(m) if move is not None else None   # S0-15 point 1: wrench pressure point (policy inputs)
        self._pp_trig = PP.EdgeTrigger()
        self._pp_next = None
        self.pp_last = None
        self._d2 = mj.MjData(m) if move is not None else None
        self.foot_ids = [m.body(b).id for b in ('left_ankle_roll_link', 'right_ankle_roll_link')] if move is not None else None
        self.lag_curve = None
        self.frozen_at = None         # table time at which the reference was frozen by the monitor
        self.freeze_reason = ''
        self.last_finite = None       # (t, joints, rates, gyro, imu) at the last tick with finite inputs
        self.fb_bal = None
        self.fb_frozen = None
        self.anchor = None            # (ankles, attitude) at the take-over tick: the reference of the pelvis check
        self._d = mj.MjData(m) if move is not None else None
        self.qadr_legs = np.array([m.joint(n).qposadr[0] for n in LQ.LEG_NAMES]) if move is not None else None
        if path_file is None:
            self.t_path, self.q_path = np.array([0.0, 1.0]), np.zeros((2, len(PATH_JOINTS)))
        else:
            self.t_path, self.q_path = load_path(path_file)
        self.path_file = path_file
        self.arm_ids = np.array([int(m.actuator(n).id) for n in PATH_JOINTS])
        self.arm_q = np.array([int(m.joint(n).qposadr[0]) - 7 for n in PATH_JOINTS])
        self.arm_act = np.array([int(m.actuator(n).id) for n in PATH_JOINTS])   # index into the 43-command vector   # index into obs.joints (43)
        self.leg_ids = np.asarray(leg_ids, int)
        self.make_balance = make_balance       # (t, joints, imu_quat) -> BalanceHold-like object (not yet switched in)
        self.arm_kp, self.arm_kd = arm_gain
        self.arm_lim = np.asarray(arm_lim, float)
        self.leg_lim = np.asarray(leg_lim, float)
        self.feet = feet
        self.log = log
        self.log_file = log_file
        self.state = 'wait'
        self.t_leg = None
        self.t0 = None
        self.bal = None
        self.prev0 = None            # applied leg torque at take-over (fixed)
        self.bal0 = None             # balance torque at take-over (fixed)
        self.first_step = None
        self.hist = []              # (t, leg L2, gyro L2, foot vector) over the window
        self.imu_ref = None         # pelvis attitude at the end of the last lat_hold (tilt reference)
        self.rows = []
        self.reason = ''
        self.last_in = None         # last tick with finite sensor values
        self.nf = 0                 # consecutive ticks with non-finite values

    def _h_pose(self, t):
        """Stand pose sampled up to t: mean of the samples of the last H_AVG_S (joints, attitude)."""
        sel = [b for b in self.h_buf if float(t) - b[0] <= H_AVG_S + 1e-9] or self.h_buf[-1:]
        if not sel:
            raise RuntimeError('no stand samples')
        J = np.mean([b[1] for b in sel], axis=0)
        Q = np.array([b[2] for b in sel]); Q = Q * np.sign(Q @ Q[0])[:, None]; q = Q.mean(axis=0)
        return J, q / np.linalg.norm(q), len(sel)

    def _h_mid(self, J, q):
        """Mid point of the two ankles in the pelvis frame (pelvis at the origin, attitude q, joints J): planted feet fix it."""
        if getattr(self, '_fkd', None) is None:
            import mujoco as mj
            self._fkd = mj.MjData(self.m)
            self._fk_ids = (self.m.body('left_ankle_roll_link').id, self.m.body('right_ankle_roll_link').id)
        import mujoco as mj
        d = self._fkd
        d.qpos[:] = 0.0; d.qpos[3:7] = q; d.qpos[7:50] = J
        mj.mj_kinematics(self.m, d)
        return 0.5 * (d.xpos[self._fk_ids[0]] + d.xpos[self._fk_ids[1]])

    def _h_moved(self, J, q):
        if self.h_pose is None:
            return True
        hJ, hq, hmid = self.h_pose
        if float(np.degrees(np.max(np.abs(J - hJ)))) > H_MOVE_DEG:
            return True
        if float(np.degrees(2.0 * np.arccos(min(1.0, abs(float(np.dot(q, hq))))))) > H_MOVE_DEG:
            return True
        return float(np.linalg.norm(self._h_mid(J, q) - hmid)) > H_MOVE_MM * 1e-3

    def _state(self, t, joints, imu_quat):
        """The only reader of the insert state (W, pelvis position, pelvis quaternion) in this module. 'own': the policy side
        (insert['state'], labelled by insert['state_src']); 'truth': the harness channel (DIAGNOSTIC, labelled)."""
        ins = self.insert
        if ins.get('state_mode') == 'own':
            out = ins['state'](t, joints, imu_quat)     # first: the source label is read after the W source is set
            self.state_src = ins['state_src']()
            return out
        self.state_src = 'engine truth (DIAGNOSTIC)'
        return ins['truth'](t) if ins.get('truth') is not None else None

    def _h_request(self, t, J, q, n):
        """Build H from the stand pose sampled at t (synchronous in one thread; the robot uses it from t + H_BUILD_S, simulated)."""
        import time as _time
        tr = self._state(t, J, q)
        if tr is None:
            raise RuntimeError('no pelvis and in-hand state for the H law')
        if self.insert.get('state_mode') == 'own':      # evaluation record: the values the policy used at the H sample
            _W, _p, _q = tr
            self.log(f'own state at the H sample {t:.3f} s (source: {self.state_src}): pelvis xyz {np.round(np.asarray(_p, float), 4).tolist()} m, '
                     f'W xyz {np.round(1e3 * np.asarray(_W, float)[:3, 3], 2).tolist()} mm, W rotation '
                     f'{float(np.degrees(Rot.from_matrix(np.asarray(_W, float)[:3, :3]).magnitude())):.2f} deg, attitude quat {np.round(np.asarray(_q, float), 5).tolist()}')
        w0 = _time.perf_counter()
        self.h_law = self.insert['h_build'](J, q, np.array(tr[1], float), np.array(tr[0], float))
        wall = _time.perf_counter() - w0
        delay = H_BUILD_S
        self.h_pose = (J.copy(), q.copy(), self._h_mid(J, q)); self.h_pending = float(t) + delay
        self.h_built_at = float(t); self.h_build_wall = wall
        mark = f'; COMPUTING TIME EXCEEDED (wall {wall:.3f} s > {H_BUILD_S} s: this run does not count for timing)' if wall > H_BUILD_S else ''
        self.log(f'insert H law built from the stand pose sampled at {t:.3f} s ({n} samples over {H_AVG_S} s, two equal rows); '
                 f'build wall time {wall:.3f} s; usable from {self.h_pending:.3f} s (H_BUILD_S {H_BUILD_S} s fixed){mark}; '
                 f'pelvis and W from {self.state_src}')
        if mark:
            self.h_timing_mark = mark.strip('; ')

    def _h_gate(self, t, joints, imu_quat):
        """Returns (ready, reason). Ready when H is usable and the pose at the take-over is within the rebuild limits of the H pose."""
        if self.h_wait_t0 is None:
            self.h_wait_t0 = float(t)
        if float(t) - self.h_wait_t0 > H_WAIT_S + 1e-9:
            last = getattr(self, 'h_refusal', None)
            return False, ('FAILED: insert H law not ready within %.1f s of the stand gate (no balance-law fallback)' % H_WAIT_S + ('; last take-over refusal: %s' % last if last else ''))
        J, q, n = self._h_pose(t)
        if self.h_pending is None and (self._h_moved(J, q) or float(t) - self.h_built_at > H_AGE_S + 1e-9):
            self._h_request(t, J, q, n)
        if self.h_pending is not None:
            if float(t) < self.h_pending - 1e-9:
                return False, ''
            if self._h_moved(J, q) or float(t) - self.h_built_at > H_AGE_S + 1e-9:            # moved (or too old) while building: rebuild from the pose now
                self._h_request(t, J, q, n)
                return False, ''
            self.h_pending = None
        return True, ''

    def _feet_gate(self, t, joints, imu_quat, rates=None, gyro=None):
        """Returns (open, reason). Open once both feet have been flat for FOOT_HOLD_S; FAILED after the wait (no arm start)."""
        from .foot_flat import HOLD_S as FOOT_HOLD_S, WAIT_S as FOOT_WAIT_S
        if self.gate_t0 is None:
            self.gate_t0 = float(t)
        ok, met = self.gate.flat(joints, imu_quat)
        self.gate_met = met
        if ok:
            if self.flat_t0 is None:
                self.flat_t0 = float(t)
            if float(t) - self.flat_t0 >= FOOT_HOLD_S - 1e-9:
                leg_rate = float(np.linalg.norm(np.asarray(rates, float)[:12])) if rates is not None else float('nan')
                self.log(f'insert feet-flat gate open at {t:.3f} s (flat {FOOT_HOLD_S} s; tilt L {met["tilt_left_deg"]:.2f} R {met["tilt_right_deg"]:.2f} deg, between {met["between_deg"]:.2f} deg, dz {met["dz_mm"]:.2f} mm; leg rate norm {leg_rate:.3f} rad/s logged, not limited; encoders and IMU only)')
                if not getattr(self, 'wrist_req_done', False):
                    self.wrist_req_done = True
                    self.wrist_request = True      # S0-16a4 v2: one wrist frame at the feet gate (carry asks the engine once)
                return True, ''
            return False, ''
        self.flat_t0 = None
        if float(t) - self.gate_t0 > FOOT_WAIT_S + 1e-9:
            return False, ('FAILED: insert feet not flat within %.1f s of the quiet legs (tilt L %.2f R %.2f deg, between %.2f deg, dz %.2f mm) at %.3f s; the arm did not start'
                           % (FOOT_WAIT_S, met['tilt_left_deg'], met['tilt_right_deg'], met['between_deg'], met['dz_mm'], t))
        return False, ''

    def _quiet(self, t, joints, rates, gyro, imu_quat):
        leg = float(np.linalg.norm(np.asarray(rates, float)[:12]))
        g = float(np.linalg.norm(np.asarray(gyro, float)))
        self.hist.append((float(t), leg, g, np.asarray(self.feet(joints, imu_quat), float)))
        self.hist = [h for h in self.hist if t - h[0] <= REST_WIN_S + 1e-9]
        if t - self.hist[0][0] < REST_WIN_S * 0.95:
            return False
        leg_mean = float(np.mean([h[1] for h in self.hist]))
        gyro_mean = float(np.mean([h[2] for h in self.hist]))
        drift = float(max(np.linalg.norm(h[3] - self.hist[-1][3]) for h in self.hist))
        return legs_quiet(leg_mean, gyro_mean, drift)

    def update(self, t, joints, rates, gyro, imu_quat, leg_done, applied_legs, applied_arm=None):
        """Return (leg torques (12) or None, arm torques (8) or None, reason) for this tick. None = unchanged.
        leg_done: the final transit leg has ended with ok (set by the caller)."""
        if self.tick_hook is not None:
            try:       # observes only: a copy of the inputs, and an exception never reaches the control tick
                feed = None if self.sensor_feed is None else dict(self.sensor_feed)
                self.tick_hook(float(t), np.array(joints, float, copy=True), bool(leg_done), self.state, feed)
            except Exception as exc:
                if self.hook_error is None:
                    self.hook_error = '%s: %s' % (type(exc).__name__, exc)
        if self.state == 'done':
            return None, None, self.reason
        finite = all(np.all(np.isfinite(np.asarray(v, float))) for v in (joints, rates, gyro, imu_quat))
        if finite:
            self.last_in = tuple(np.asarray(v, float).copy() for v in (joints, rates, gyro, imu_quat))
            self.nf = 0
        else:
            self.nf += 1
            if self.last_in is None or self.nf > NONFINITE_TICKS:
                self._finish('FAILED: non-finite sensor values (joints, rates, gyro or IMU) for more than %d ticks at %.3f s' % (NONFINITE_TICKS, t))
                keep = None if applied_legs is None or not np.all(np.isfinite(np.asarray(applied_legs, float))) else applied_legs
                return keep, (None if applied_arm is None or not np.all(np.isfinite(np.asarray(applied_arm, float))) else applied_arm), self.reason
            joints, rates, gyro, imu_quat = self.last_in      # at most NONFINITE_TICKS ticks: the last finite values
        if self.state == 'wait':
            if not leg_done:
                if self.t_leg is not None and self.insert is not None and self.insert.get('run_b') is not None:
                    # run B only: a further leg came after the signal. Everything measured for the gate starts again after that leg.
                    if getattr(self, 'wrist_req_done', False):      # the gate had opened: picture and rest record belong to the earlier stand
                        self._finish('FAILED: run B: one more leg at %.3f s, after the feet gate; the measurements are from the stand before it' % t)
                        return None, None, self.reason
                    self.log(f'run B: the end of the walk is taken back at {t:.3f} s (one more leg)')
                    self.t_leg = self.gate_t0 = self.flat_t0 = None
                    self.h_buf = []
                return None, None, ''
            if self.t_leg is None:
                self.t_leg = float(t)
                self.imu_ref = np.asarray(imu_quat, float).copy()
                self.bal = self.make_balance(t, joints, imu_quat)
                self.bal.gyro = np.asarray(gyro, float)
            if tilt_rad(imu_quat, self.imu_ref) > TILT_FAIL_RAD:
                self._finish('FAILED: pelvis tilt above %.2f rad from the reference at %.3f s (fall)' % (TILT_FAIL_RAD, t))
                return None, None, self.reason
            # S0-16 (coordinator, 23 Dec): with the feet gate the take-over needs only the feet (no joint-rate or pelvis-speed limit; logged)
            if not self._gate_on and not self._quiet(t, joints, rates, gyro, imu_quat):
                self.flat_t0 = None
                if float(t) - self.t_leg > DEADLINE_S:
                    self._finish('FAILED: legs_quiet not met within %.1f s of the transit leg end' % DEADLINE_S)
                    return None, None, self.reason
                return None, None, ''
            if self.takeover_h:
                self.h_buf.append((float(t), np.array(joints, float), np.array(imu_quat, float)))
                self.h_buf = [b for b in self.h_buf if float(t) - b[0] <= H_AVG_S + 0.05]
            if self._gate_on:
                if self.gate is None:
                    from .foot_flat import FootFlat
                    self.gate = FootFlat(self.m)
                ok, why = self._feet_gate(t, joints, imu_quat, rates, gyro)
                if why:
                    self._finish(why)
                    return None, None, self.reason
                if not ok:
                    return None, None, ''
            if self.takeover_h:
                if self.h_retake_t is None:                 # H6b: H gate, then the correction (once; a rebuild after it is not allowed)
                    try:
                        ready, why = self._h_gate(t, joints, imu_quat)
                    except Exception as e:                 # a failed build ends the run (no balance-law fallback)
                        self._finish('FAILED: insert H law build: %s' % e)
                        return None, None, self.reason
                    if why:
                        self._finish(why)
                        return None, None, self.reason
                    if not ready:
                        return None, None, ''
                    # H6b: free-body correction for the current pose, at this tick (no delay); refused: wait for the next tick
                    tr = self._state(t, joints, imu_quat)
                    if tr is None:
                        self._finish('FAILED: insert H retake: no pelvis and W state')
                        return None, None, self.reason
                    w0 = time.perf_counter()
                    self.log(f'H retake at {t:.3f} s: W source {self.state_src}; state read at the retake (logging only)')
                    try:
                        u_ok = self.h_law.retake(joints, imu_quat, np.array(tr[1], float), np.array(tr[0], float))
                    except Exception as e:
                        self._finish('FAILED: insert H retake: %s' % e)
                        return None, None, self.reason
                    wall = time.perf_counter() - w0
                    if u_ok is None:
                        self.h_refusal = self.h_law.linear_status['refused']; self.h_refusal_n = getattr(self, 'h_refusal_n', 0) + 1
                        if self.h_refusal_n == 1:                                  # one line at the start of a refusal (the end line comes at the take-over)
                            self.log(f'insert H take-over refused at {t:.3f} s: {self.h_refusal}; waiting for the next tick')
                        return None, None, ''
                    if getattr(self, 'h_refusal_n', 0):
                        self.log(f'insert H take-over accepted at {t:.3f} s after {self.h_refusal_n} refused tick(s) (last reason: {self.h_refusal})')
                    self.h_retake_t = float(t); self.h_retake_wall = wall
                    self.log(f'insert H take-over correction (free-body, six equations, current pose) at {t:.3f} s; wall {wall:.4f} s; '
                             f'residual {self.h_law.linear_status["residual_N"]:.1e} N {self.h_law.linear_status["residual_Nm"]:.1e} N m; '
                             f'pressure points {self.h_law.linear_status["edge_mm"][0]:.1f} / {self.h_law.linear_status["edge_mm"][1]:.1f} mm from the edge' + ('; COMPUTING TIME EXCEEDED' if wall > 0.01 else ''))
                self.bal = _HoldTorque(self.h_law)
            self.bal.switch_in(t, joints, imu_quat)
            self.state = 'cont'
            self.t0 = float(t)
            self.prev0 = np.asarray(applied_legs, float).copy()
            if self.move is not None:
                q = np.asarray(joints, float)
                R0 = Rot.from_quat([imu_quat[1], imu_quat[2], imu_quat[3], imu_quat[0]])
                self.anchor = (ankle_rel(self.m, self.qadr_legs, q[self.qadr_legs - 7]), R0)
            self.bal.gyro = np.asarray(gyro, float)
            self.log(f'insert-cont take-over at {t:.3f} s; first leg torque equals applied previous tick')
            self.first_step = dict(t=round(float(t), 4), applied=[round(float(x), 3) for x in self.prev0])
        s = float(t) - self.t0
        if tilt_rad(imu_quat, self.imu_ref) > TILT_FAIL_RAD:
            self._finish('FAILED: pelvis tilt above %.2f rad from the reference at %.3f s (fall)' % (TILT_FAIL_RAD, t))
            return None, None, self.reason
        self.bal.gyro = np.asarray(gyro, float)
        if self.insert is not None and self.insert.get('run_b') is not None:
            tau_bal = self._run_b_takeover_torque(t, joints, rates, imu_quat)
        else:
            tau_bal = np.asarray(self.bal.torque(t, joints, rates, imu_quat, self.leg_ids), float)   # called once per tick
        if self.bal0 is None:            # the balance torque of the first continuation tick (w = 0): legs equal prev0 there
            self.bal0 = tau_bal.copy()
            self.first_step['balance'] = [round(float(x), 3) for x in self.bal0]
        w = blend_weight(s)
        # the feedback stays intact: the difference at take-over decays, it is not a scaled torque
        legs = np.clip(tau_bal + (1 - w) * (self.prev0 - self.bal0), -self.leg_lim, self.leg_lim)
        if self.insert is not None:
            return self._insert_step(t, joints, rates, gyro, imu_quat, legs, applied_arm)
        if self.move is not None:
            legs, arm = self._move_step(t, joints, rates, gyro, imu_quat, applied_legs, applied_arm, legs)
            qr = self.arm_q_ref
            if self.move_state == 'failed':
                self._finish(self.move_reason)
                return None, None, self.reason
        elif self.hold_only:
            arm = None
            qr = np.zeros(len(PATH_JOINTS))
        else:
            qr, qd = path_ref(self.t_path, self.q_path, s)
            q = np.asarray(joints, float)[self.arm_q]
            qdot = np.asarray(rates, float)[self.arm_q]
            arm = np.clip(self.arm_kp * (qr - q) + self.arm_kd * (qd - qdot), -self.arm_lim, self.arm_lim)
        self.rows.append(dict(t=round(float(t), 4), s=round(s, 4), w=round(w, 4), legs=[round(float(x), 3) for x in legs],
                              arm_ref=None if qr is None else [round(float(x), 4) for x in qr], arm_tau=None if arm is None else [round(float(x), 3) for x in arm]))
        end = self.hold_s if (self.hold_only or self.move is not None) else self.t_path[-1] + self.hold_s
        if s >= end:
            self._finish('insert continuation complete (hold %.1f s)' % self.hold_s +
                         ('; reference frozen: %s' % self.freeze_reason if self.freeze_reason else '') +
                         ('; ' + self.move_reason if self.move_reason else ''))
        return legs, arm, self.reason if self.state == 'done' else ''

    def _insert_step(self, t, joints, rates, gyro, imu_quat, legs, applied_arm=None):
        out = self._insert_step_inner(t, joints, rates, gyro, imu_quat, legs, applied_arm)
        if out[0] is not None:
            self.ins_last_legs = np.asarray(out[0], float).copy()     # the applied leg torque of this tick (u_prev of the law)
        return out

    def _run_b_takeover_torque(self, t, joints, rates, imu_quat):
        """Torque of the take-over law; all nan when it is not usable (error, wrong shape, not finite), and the driver then refuses by name.
        Checked here, in front of the limits: they would turn inf into the largest torque."""
        try:
            tau = np.asarray(self.bal.torque(t, joints, rates, imu_quat, self.leg_ids), float)
            if tau.shape != (12,) or not np.all(np.isfinite(tau)):
                raise ValueError('not 12 finite values')
            return tau
        except Exception as e:
            if self.run_b_law_error is None:
                self.run_b_law_error = '%s: %s' % (type(e).__name__, e)
                self.log(f'run B: take-over law not usable at {t:.3f} s: {self.run_b_law_error}')
            return np.full(12, np.nan)

    def _run_b_step(self, t, joints, rates, gyro, imu_quat, legs, applied_arm=None):
        """Run B (insert['run_b'], a run_b_live.RunBLive): one tick of the live driver. legs: torque of the take-over law at this tick. The
        driver never returns switched-off legs; it ends the run itself, after its hold."""
        live = self.insert['run_b']
        before = self.prev0 if self.ins_last_legs is None else self.ins_last_legs
        legs, arm, end = live.step(t, joints, rates, gyro, imu_quat, legs, before, applied_arm, self.hook_error)
        legs = np.clip(legs, -self.leg_lim, self.leg_lim)
        self.rows.append(dict(t=round(float(t), 4), s=round(float(t) - self.t0, 4), legs=[round(float(x), 3) for x in legs],
                              arm_ref=None if live.track is None else [round(float(x), 5) for x in live.track.q],
                              arm_tau=None if arm is None else [round(float(x), 3) for x in arm], module_state=live.conn.state))
        if live.wrist_request:
            live.wrist_request, self.wrist_request = False, True      # the carry asks the engine for one wrist picture
        if end:
            self._finish(end)
        return legs, arm, end

    def _insert_step_inner(self, t, joints, rates, gyro, imu_quat, legs, applied_arm=None):
        if self.insert.get('run_b') is not None:
            return self._run_b_step(t, joints, rates, gyro, imu_quat, legs, applied_arm)
        # S0-16 contact guard place (coordinator item 2): a callable(t, joints, imu_quat) -> None | 'stop' | 'back_off' during the arm phase.
        # Until ContactGuard (a8c96bf12c08cc239) is merged, 'stop' and 'back_off' end the run FAILED; None changes nothing.
        if self.insert.get('path_provider') is not None and t - self.t0 >= self.hold_s - 1e-9:
            self._finish('insert: constant path (present pose), %.1f s hold complete: NO insertion (DIAGNOSTIC)' % self.hold_s)
            return legs, None, self.reason
        guard = self.insert.get('contact_guard') if self.insert is not None else None
        if guard is not None and self.ins_state == 'arm':
            act = guard(t, joints, imu_quat)
            if act in ('stop', 'back_off'):
                self._finish('FAILED: contact guard requested %s at %.3f s (no recovery in S0-16)' % (act, t))
                return None, None, self.reason
        """Insert mode (S0-15 run 3): legs from the hold law until the arm hold law is switched in (S0-16); the arm module plays its path from the arm start.
        The module is called at its own 100 Hz (its per-call limits assume DT 0.01); between calls its last command is held.
        W and the pelvis pose come from self._state (TRIM_INSERT_STATE own or truth; truth is DIAGNOSTIC, labelled in the log and the end reason).
        No blend: the module starts from the measured arm (its own position control holds it) with gravity and part feedforward
        active from the first tick. Ends seated_hold_s after 'seated'."""
        ins = self.insert; mod = ins['module']; t = float(t)
        s = t - self.t0
        # S0-16 arm hold law: the table is built in a thread from the take-over (the hold law stays on while it builds)
        if ins.get('require_retarget') and getattr(mod, 'retarget_fn', None) is None:
            # S0-16: the path needs the stop-to-entry route; without a retarget function the run is refused at its start
            self._finish('FAILED: insert refused at take-over: no retarget function (the stop-to-entry route is required)')
            return None, None, self.reason
        if ins.get('law_build') is not None and self.ins_build is None and ins.get('path_provider') is None:
            tr0 = self._state(t, joints, imu_quat)
            if tr0 is None:
                self._finish('FAILED: insert arm hold law needs the pelvis pose at %.3f s (state not supplied)' % t)
                return None, None, self.reason
            import concurrent.futures
            self.ins_pool = concurrent.futures.ThreadPoolExecutor(max_workers=1)
            self.ins_build = self.ins_pool.submit(ins['law_build'], np.array(joints, float, copy=True), np.array(imu_quat, float, copy=True),
                                                  np.array(tr0[1], float, copy=True), np.array(tr0[0], float, copy=True))
            self.log(f'insert arm hold law: table build started at take-over {t:.3f} s (hold law active; pelvis xyz from {self.state_src})')
        if self.ins_state == 'hold':
            if s < ins['arm_delay_s'] - 1e-9:
                return legs, None, ''
            truth = self._state(t, joints, imu_quat)
            if truth is None:
                self._finish('FAILED: insert mode needs the pelvis and W state at %.3f s (engine-truth pose in truth mode, policy state in own mode)' % t)
                return None, None, self.reason
            q0 = np.asarray(joints, float)[self.arm_q]
            # S0-16 path provider (e.g. 'constant'): the path is built from the present pose at the arm start; a refusal ends FAILED before the arm moves
            prov = ins.get('path_provider')
            if prov is not None and not mod.path_ready:
                from .insert_arm import ArmPathRefused
                try:
                    mod.prepare(prov, truth[1], truth[2], q0, truth[0])
                except ArmPathRefused as exc:
                    self._finish('FAILED: insert path provider refused at %.3f s: %s' % (t, exc))
                    return None, None, self.reason
                except Exception as exc:
                    self._finish('FAILED: insert path provider raised at %.3f s: %s' % (t, exc))
                    return None, None, self.reason
                self.log(f'insert path from {mod.path_source} at {t:.3f} s (built from the present pose; the arm has not moved)')
                if ins.get('law_build') is not None and self.ins_build is None:
                    import concurrent.futures
                    self.ins_pool = concurrent.futures.ThreadPoolExecutor(max_workers=1)
                    self.ins_build = self.ins_pool.submit(ins['law_build'], np.array(joints, float, copy=True), np.array(imu_quat, float, copy=True),
                                                          np.array(truth[1], float, copy=True), np.array(truth[0], float, copy=True))
                    self.log(f'insert arm hold law: table build started at the arm start {t:.3f} s (path from the provider)')
            gap = float(np.max(np.abs(q0 - np.asarray(mod.q[0], float))))
            self.log(f'insert arm start check at {t:.3f} s: |measured - path row 0| max {gap:.4f} rad (limit {ARM_START_TOL_RAD})')
            if gap > ARM_START_TOL_RAD:
                self._finish('FAILED: insert arm: path start differs from the measured arm by %.3f rad at %.3f s' % (gap, t))
                return None, None, self.reason
            # S0-16 rest check: the pelvis at the arm start is the path's start pose (2 mm, 0.2 deg); otherwise the run stops here
            _Wt, p_t, q_t = truth
            dp = float(np.linalg.norm(np.asarray(p_t, float) - np.asarray(mod.base_pos[0], float)))
            qa = np.asarray(q_t, float); qa = qa / np.linalg.norm(qa)
            qb = np.asarray(mod.base_quat[0], float); qb = qb / np.linalg.norm(qb)
            dang = float(np.degrees(2.0 * np.arccos(min(1.0, abs(float(np.dot(qa, qb)))))))
            self.log(f'insert rest check at {t:.3f} s: pelvis vs path start {dp * 1e3:.2f} mm, {dang:.3f} deg (limits 2 mm, 0.2 deg)'
                     + (' [own state: the constant path is built from the same estimate at this tick, so this check is not independent]' if (ins.get('state_mode') == 'own' and prov is not None) else ''))
            if dp > 0.002 or dang > 0.2:
                self._finish('FAILED: insert rest pose differs from the path start by %.2f mm and %.3f deg at %.3f s (limits 2 mm, 0.2 deg)' % (dp * 1e3, dang, t))
                return None, None, self.reason
            try:
                mod.start(t)
            except Exception as exc:
                self._finish('FAILED: insert arm module could not start at %.3f s: %s' % (t, exc))
                return None, None, self.reason
            mod.q_prev = q0.copy()     # the first command starts from the measured arm; no blend (S0-15 point 3)
            self.ins_t_arm = t; self.ins_next_t = t; self.ins_state = 'arm'
            self.ins_mod_t = t; self.ins_mod_pt = 0.0      # path time at the last module call (for the continuous t_ref)
            self.log(f'insert arm starts at {t:.3f} s (take-over + {s:.2f} s); correction: {ins.get("correction", "retarget")}; pelvis and W from {self.state_src}')
        # S0-16: the law is switched in INS_LAW_SWITCH_S after the arm start (simulated time). The switch waits for the build at most
        # INS_LAW_BUILD_TIMEOUT_S (wall clock); a build that is not ready or fails ends the run with FAILED.
        if self.ins_build is not None and self.ins_law is None and self.ins_state == 'arm' and t - self.ins_t_arm >= INS_LAW_SWITCH_S - 1e-9:
            import concurrent.futures
            try:
                law = self.ins_build.result(timeout=INS_LAW_BUILD_TIMEOUT_S)
                law.start(t, np.array(joints, float, copy=True), np.array(imu_quat, float, copy=True),
                          u_prev=self.ins_last_legs, blend_s=INS_LAW_BLEND_S)
            except concurrent.futures.TimeoutError:
                self._finish('FAILED: insert arm hold law build not ready within %.0f s (wall clock) at %.3f s' % (INS_LAW_BUILD_TIMEOUT_S, t))
                return None, None, self.reason
            except Exception as exc:
                self._finish('FAILED: insert arm hold law could not start: %s' % exc)
                return None, None, self.reason
            self.ins_law = law
            self.log(f'insert arm hold law switched in at {t:.3f} s (take-over + {s:.2f} s; module path time {self.ins_mod_pt:.2f} s, u_prev from the last tick)')
        if self.ins_law is not None:
            # t_ref: path time from the last module call, advanced at the module's own speed (+1 lead/enter/lower, -1 retreat, 0 waiting or stopped)
            speed = {'lead': 1.0, 'enter': 1.0, 'lower': 1.0, 'retreat': -1.0}.get(mod.state, 0.0)
            pt = max(0.0, self.ins_mod_pt + (t - self.ins_mod_t) * speed)
            try:
                legs = np.asarray(self.ins_law.step(t, np.asarray(joints, float), np.asarray(rates, float), np.asarray(imu_quat, float),
                                                    np.asarray(gyro, float), t_ref=self.ins_law.t0 + pt), float)
            except Exception as exc:
                self._finish('FAILED: insert arm hold law: %s' % exc)
                return None, None, self.reason
        if self.ins_t_seat is None and t - self.ins_t_arm > ins['cap_s']:
            self._finish('FAILED: insert arm: no seated state within %.1f s of the arm start (module state %s)' % (ins['cap_s'], mod.state))
            return None, None, self.reason
        truth = self._state(t, joints, imu_quat)
        if truth is None:
            self._finish('FAILED: insert mode: pelvis and W state missing at %.3f s' % t)
            return None, None, self.reason
        W, p, qu = truth
        q = np.asarray(joints, float)[self.arm_q]
        qd = np.asarray(rates, float)[self.arm_q]
        if t >= self.ins_next_t - 1e-9:
            try:
                out = mod.step(t, q, qd, imu_quat, (p, qu))
            except Exception as exc:
                self._finish('FAILED: insert arm module raised at %.3f s: %s' % (t, exc))
                return None, None, self.reason
            self.ins_next_t += 0.01
            self.ins_mod_t = t; self.ins_mod_pt = float(mod.path_idx) / 100.0
            for entry in mod.log[self.ins_log_i:]:
                self.log(f'insert arm {entry}')
            self.ins_log_i = len(mod.log)
            if 'q_cmd' in out:
                self.ins_cmd = (np.asarray(out['q_cmd'], float), np.asarray(out['tau_ff'], float))
                st = out.get('state')
                if st == 'stop' and not self.ins_req:
                    self.ins_req = True
                    if ins.get('state_mode') == 'own':
                        self._finish('FAILED: insert at_stop: not available in own mode (the seat decision comes with run B)')
                        return None, None, self.reason
                    try:
                        res = mod.at_stop(W, (p, qu))
                    except Exception as exc:
                        self._finish('FAILED: insert arm at_stop raised at %.3f s: %s' % (t, exc))
                        return None, None, self.reason
                    self.log(f'insert at_stop at {t:.3f} s (W and pelvis from {self.state_src}): {res}')
                if st == 'seated' and self.ins_t_seat is None:
                    self.ins_t_seat = t
                    self.log(f'insert seated at {t:.3f} s')
                self.ins_state_now = st
            elif self.ins_cmd is None:
                return legs, None, ''
        if self.ins_cmd is None:
            return legs, None, ''
        q_cmd, tau_ff = self.ins_cmd
        arm_new = tau_ff + self.arm_kp * (q_cmd - q) - self.arm_kd * qd
        if self.ins_offset is None:
            # S0-15 point 1: the first module torque is offset to the torque applied one tick before (the carry's hold), and the
            # offset goes to zero over ARM_START_SMOOTH_S on a smoothstep (zero speed at both ends). Continuous by construction.
            aa = None if applied_arm is None else np.asarray(applied_arm, float)
            # the carry passes the 8 arm torques already (arm_ids); a 43-vector is indexed by arm_act
            prev = np.zeros(len(PATH_JOINTS)) if aa is None else (aa if aa.shape[0] == len(PATH_JOINTS) else aa[self.arm_act])
            self.ins_offset = prev - arm_new
            self.log(f'insert arm start offset (N m): {np.round(self.ins_offset, 3).tolist()}')
        u = min(max((t - self.ins_t_arm) / ARM_START_SMOOTH_S, 0.0), 1.0)
        arm = np.clip(arm_new + (1.0 - (3 * u * u - 2 * u ** 3)) * self.ins_offset, -self.arm_lim, self.arm_lim)
        self.rows.append(dict(t=round(t, 4), s=round(s, 4), legs=[round(float(x), 3) for x in legs],
                              arm_ref=[round(float(x), 4) for x in q_cmd], arm_tau=[round(float(x), 3) for x in arm],
                              module_state=self.ins_state_now))
        if self.ins_t_seat is not None and t - self.ins_t_seat >= ins['seated_hold_s'] - 1e-9:
            if ins.get('path_provider') is not None:
                self._finish('insert: constant path (present pose), %.1f s hold complete: NO insertion (DIAGNOSTIC)' % ins['seated_hold_s'])
            else:
                self._finish('insert: seated, %.1f s hold complete (%s)' % (ins['seated_hold_s'], 'own state, diagnostic' if ins.get('state_mode') == 'own' else 'truth fed, diagnostic'))
            return legs, arm, self.reason
        if self.ins_state_now == 'retreated':
            self._finish('FAILED: insert arm retreated without seating at %.3f s (%s)' % (t, mod.stop_reason))
            return None, None, self.reason
        return legs, arm, ''

    def pelvis_gap(self, t, joints, imu_quat, extra_disp=None):
        """Estimated pelvis displacement from the take-over tick (anchor, encoders and IMU) against expect_disp, metres.
        Computed BEFORE the table law's start() (which re-anchors). extra_disp: planted error for tests."""
        ank0, R0 = self.anchor
        q = np.asarray(joints, float)
        R_now = Rot.from_quat([imu_quat[1], imu_quat[2], imu_quat[3], imu_quat[0]])
        r_now = ankle_rel(self.m, self.qadr_legs, q[self.qadr_legs - 7])
        pos, _ = pelvis_estimate(ank0, R0, R_now, r_now)
        pos = np.asarray(pos, float) + (0.0 if extra_disp is None else np.asarray(extra_disp, float))
        return float(np.linalg.norm(pos - np.asarray(self.move['expect_disp'], float))), pos

    def foot_axes_world(self, joints, imu_quat):
        """World direction of each sole (the z axis of the two ankle-roll bodies): forward kinematics on the leg encoders with
        the pelvis at the identity, rotated by the IMU attitude. Encoders and IMU only; no flat-foot assumption."""
        d = self._d2
        d.qpos[:] = self.m.qpos0
        d.qpos[0:3] = 0.0
        d.qpos[3:7] = [1.0, 0.0, 0.0, 0.0]
        d.qpos[7:50] = np.asarray(joints, float)
        mj.mj_kinematics(self.m, d)
        R = Rot.from_quat([imu_quat[1], imu_quat[2], imu_quat[3], imu_quat[0]])
        return [R.apply(d.xmat[bid].reshape(3, 3)[:, 2]) for bid in self.foot_ids]

    def _monitor(self, t, joints, imu_quat, applied_legs=None):
        """Sensors-only monitor. Trips (and freezes the table reference at its present time) when
        (A) the measured attitude lag exceeds the table's expected lag by more than MONITOR_LAG_DEG for 50 ms, or
        (B) the measured lag still grows after the expected lag has been falling for MONITOR_LAG_FALL_S, or
        (C) either foot's sole has turned more than MONITOR_FOOT_DEG from its switch direction for MONITOR_FOOT_S.
        Returns the table time to use from now on."""
        tl = self.sup.law
        lag = float(np.degrees(np.linalg.norm(tl.lastz[3:6]))) if tl.lastz is not None else 0.0
        tau = (float(t) if self.frozen_at is None else self.frozen_at) - self.arm_t_sw
        expected = float(np.interp(tau, self.lag_curve[0], self.lag_curve[1]))
        self.lag_hist.append((float(t), lag))
        self.lag_hist = [h for h in self.lag_hist if float(t) - h[0] <= 0.5]
        prev_exp = self.exp_prev if self.exp_prev is not None else expected
        self.exp_prev = expected
        self.exp_fall_t0 = (self.exp_fall_t0 if expected < prev_exp - 1e-12 and self.exp_fall_t0 is not None else
                            (float(t) if expected < prev_exp - 1e-12 else None))
        ref = [h for h in self.lag_hist if float(t) - h[0] >= 0.1]
        grows = bool(ref) and lag > ref[-1][1] + 0.05
        excess = lag - expected
        if MONITOR_RULE_A and excess > MONITOR_LAG_DEG:
            if self.excess_t0 is None:
                self.excess_t0 = float(t)
        else:
            self.excess_t0 = None
        feet = self.foot_axes_world(joints, imu_quat)
        turn = max(float(np.degrees(np.arccos(np.clip(float(np.dot(f, s0)) / (np.linalg.norm(f) * np.linalg.norm(s0) + 1e-12), -1, 1))))
                   for f, s0 in zip(feet, self.feet_sw))
        if turn > MONITOR_FOOT_DEG:
            if self.foot_t0 is None:
                self.foot_t0 = float(t)
        else:
            self.foot_t0 = None
        trip = None
        pp_state = 'ok'
        if self._pp is not None and applied_legs is not None and (self._pp_next is None or float(t) >= self._pp_next - 1e-9):
            self._pp_next = float(t) + PP_EVAL_S
            tau43 = np.zeros(43); tau43[:12] = np.asarray(applied_legs, float)
            feet_pp = self._pp.estimate(joints, imu_quat, tau43)
            self.pp_last = dict(t=round(float(t), 4), margins_mm=[round(1e3 * f['margin'], 2) for f in feet_pp],
                                Fz=[round(f['Fz'], 1) for f in feet_pp])
            pp_state = self._pp_trig.update(float(t), feet_pp)
            if pp_state == 'stop':
                self.move_state = 'failed'
                self.move_reason = ('FAILED: pressure point within %.0f mm of the sole edge for a total of %.1f s after the freeze (%.3f s)'
                                    % (1e3 * PP.MARGIN_M, PP.TRIGGER_S + PP.STOP_S, float(t)))
                self.move_log.append(dict(t=round(float(t), 4), event='pressure_stop', reason=self.move_reason))
        if pp_state == 'freeze' and self.frozen_at is None:
            self.frozen_at = float(t)
            self.freeze_reason = 'pressure point within %.0f mm of the sole edge for %.0f ms' % (1e3 * PP.MARGIN_M, 1e3 * PP.TRIGGER_S)
            self.move_log.append(dict(t=round(float(t), 4), event='freeze_reference', reason=self.freeze_reason, pressure=self.pp_last))
            self.log('insert-move: reference frozen at %.3f s: %s' % (float(t), self.freeze_reason))
        if self.excess_t0 is not None and float(t) - self.excess_t0 >= 0.05 - 1e-9:
            trip = 'attitude lag %.2f deg is %.2f above the expected %.2f deg for 50 ms' % (lag, excess, expected)
        elif MONITOR_RULE_B and self.exp_fall_t0 is not None and float(t) - self.exp_fall_t0 >= MONITOR_LAG_FALL_S - 1e-9 and grows:
            trip = 'attitude lag %.2f deg still growing after the expected lag fell for %.1f s (expected %.2f)' % (lag, MONITOR_LAG_FALL_S, expected)
        elif self.foot_t0 is not None and float(t) - self.foot_t0 >= MONITOR_FOOT_S - 1e-9:
            trip = 'foot sole turned %.2f deg from the switch direction for 50 ms' % turn
        if trip is not None and self.frozen_at is None:
            self.frozen_at = float(t)
            self.freeze_reason = trip
            self.move_log.append(dict(t=round(float(t), 4), event='freeze_reference', reason=trip, lag_deg=round(lag, 3),
                                      expected_deg=round(expected, 3), foot_turn_deg=round(turn, 3)))
            self.log('insert-move: reference frozen at %.3f s: %s' % (float(t), trip))
        self.monitor_last = dict(t=round(float(t), 4), lag_deg=round(lag, 3), expected_deg=round(expected, 3), foot_turn_deg=round(turn, 3))
        return self.frozen_at if self.frozen_at is not None else float(t)

    def _move_step(self, t, joints, rates, gyro, imu_quat, applied_legs, applied_arm, legs_hold):
        """Run 2 and later: hold law until switch_t; the switch to the table law is tried once (gap check before start, then
        start(expect=True)). The table runs under TakeoverSupervisor (law / hold_last / switch). On 'switch' the legs come from a
        hold law rebuilt at the last finite state (inputs frozen there) and the arm is held at its last finite torque. If no
        finite state was ever seen, the move ends FAILED. Monitor (sensors only): see _monitor. Returns (legs, arm)."""
        mv = self.move
        q = np.asarray(joints, float); qd = np.asarray(rates, float); g = np.asarray(gyro, float); qi = np.asarray(imu_quat, float)
        finite = bool(np.all(np.isfinite(q)) and np.all(np.isfinite(qd)) and np.all(np.isfinite(g)) and np.all(np.isfinite(qi)))
        if self.move_state == 'hold' and float(t) >= mv['switch_t'] - 1e-9 and finite:
            gap, _ = self.pelvis_gap(t, joints, imu_quat)
            if gap > 0.002:
                self.move_state = 'refused'
                self.move_reason = 'switch refused: estimated pelvis displacement from take-over differs from the table start by %.2f mm (limit 2 mm)' % (gap * 1000)
            else:
                law = mv['table_law']
                try:
                    law.start(float(t), joints, imu_quat, u_prev=applied_legs, blend_s=0.5, expect=True)
                except RuntimeError as e:
                    self.move_state = 'refused'
                    self.move_reason = 'switch refused: ' + str(e)
                else:
                    self.sup = TakeoverSupervisor(law)
                    self.move_state = 'table'
                    self.arm_q_ref = q[self.arm_q].copy()                      # measured joints at the switch
                    self.prev_arm = None if applied_arm is None else np.asarray(applied_arm, float).copy()
                    self.arm_t_sw = float(t)
                    self.feet_sw = self.foot_axes_world(q, qi)
                    self.lag_curve = (np.asarray(mv['lag_t'], float), np.asarray(mv['lag_deg'], float))
                    self.move_log.append(dict(t=round(float(t), 4), event='switch', gap_mm=round(gap * 1000, 3), table_sha256=mv['table_sha256']))
                    self.log(f'insert-move: switched to the table law at {t:.3f} s (pelvis gap {gap * 1000:.2f} mm)')
            if self.move_reason:
                self.move_log.append(dict(t=round(float(t), 4), event='refused', reason=self.move_reason))
                self.log('insert-move: ' + self.move_reason)
        if finite and self.move_state in ('table', 'switched'):
            self.last_finite = (float(t), q.copy(), qd.copy(), g.copy(), qi.copy())
        if self.move_state == 'table':
            t_law = float(t) if self.frozen_at is None else self.frozen_at
            if finite and self.feet_sw is not None:
                t_law = self._monitor(t, q, qi, applied_legs)
            mode, tau, reason = self.sup.tick(t, joints, rates, imu_quat, gyro, t_ref=t_law)
            if mode in ('law', 'hold_last'):
                legs = np.clip(np.asarray(tau, float), -self.leg_lim, self.leg_lim)
                if mode == 'hold_last':
                    self.move_log.append(dict(t=round(float(t), 4), event='hold_last', reason=reason))
            elif mode == 'switch':
                if self.last_finite is None:
                    self.move_state = 'failed'
                    self.move_reason = 'FAILED: table law inputs not finite before any finite state: ' + str(reason)
                    self.move_log.append(dict(t=round(float(t), 4), event='failed', reason=reason))
                    return legs_hold, self.arm_last
                t_lf, q_lf, qd_lf, g_lf, qi_lf = self.last_finite
                self.fb_bal = self.make_balance(t_lf, q_lf, qi_lf)
                self.fb_bal.switch_in(t_lf, q_lf, qi_lf)
                self.fb_bal.gyro = g_lf
                self.fb_frozen = (t_lf, q_lf, qd_lf, qi_lf)
                self.move_state = 'switched'
                self.move_reason = 'table law switched to the hold law (rebuilt at %.3f s, the last finite state): %s' % (t_lf, reason)
                self.move_log.append(dict(t=round(float(t), 4), event='switch_to_hold', reason=reason, rebuilt_at=round(t_lf, 4)))
                self.log('insert-move: ' + self.move_reason)
                legs = np.asarray(self.fb_bal.torque(t_lf, q_lf, qd_lf, qi_lf, self.leg_ids), float)
                legs = np.clip(legs, -self.leg_lim, self.leg_lim)
            else:
                legs = legs_hold
            if self.move_state == 'table' and finite and self.sup.law.lastz is not None:
                self.move_log.append(dict(t=round(float(t), 4), pelvis_err_mm=[round(float(x) * 1000, 3) for x in self.sup.law.lastz[0:3]],
                                          att_err_deg=[round(float(np.degrees(x)), 4) for x in self.sup.law.lastz[3:6]]))
        elif self.move_state == 'switched':
            t_lf, q_lf, qd_lf, qi_lf = self.fb_frozen
            legs = np.clip(np.asarray(self.fb_bal.torque(t_lf, q_lf, qd_lf, qi_lf, self.leg_ids), float), -self.leg_lim, self.leg_lim)
        else:
            legs = legs_hold
        if self.move_state == 'table' and finite:
            arm_raw = self._arm_hold(joints, rates, imu_quat)
            if self.arm_off is None and self.prev_arm is not None:
                self.arm_off = self.prev_arm - arm_raw              # the arm starts at the previous torque, decays from the switch
            off = 0.0 if self.arm_off is None else self.arm_off * max(0.0, 1.0 - (float(t) - self.arm_t_sw) / 0.5)
            arm = np.clip(arm_raw + off, -self.arm_lim, self.arm_lim)
            self.arm_last = arm
        elif self.move_state in ('table', 'switched'):
            arm = self.arm_last                              # no finite inputs: the arm holds its last finite torque
        else:
            arm = None
        return legs, arm

    def _arm_hold(self, joints, rates, imu_quat):
        """Arm torque: gravity and Coriolis bias at the measured joints and IMU attitude, the part weight as the table's u0
        uses it (point mass at the wrist body, standlqr.part_generalized), plus PD to the switch joints. Encoders and IMU only."""
        mv, m, d = self.move, self.m, self._d
        q = np.asarray(joints, float)
        qpos = np.zeros(m.nq)
        qpos[3:7] = np.asarray(imu_quat, float) / np.linalg.norm(imu_quat)
        qpos[7:50] = q
        bias = np.asarray(LQ._bias(m, qpos, None)[0], float).ravel()
        dofs = mv['arm_dofs']
        part = LQ.part_generalized(m, qpos, np.arange(m.nv), mv['wrist_id'], mv['part_kg'])
        ff = bias[dofs] - part[dofs]          # holding: tau = bias - Q_ext, Q_ext = part weight (as standlqr.feedforward)
        qdot = np.asarray(rates, float)[self.arm_q]
        return ff + self.arm_kp * (self.arm_q_ref - q[self.arm_q]) - self.arm_kd * qdot

    def fail(self, reason):
        """End the continuation with a FAILED reason (navigation done, carry failure, any other exit). No-op after the end."""
        if self.state != 'done':
            self._finish(reason)

    def record_tick(self, **kw):
        """Logging only (base list, TRIM_INSERT_REC != 0): one row per tick of the values the call received and returned."""
        if os.environ.get('TRIM_INSERT_REC', '1') == '0':
            return
        if not hasattr(self, 'rec'):
            self.rec = {}
            self.rec_src_src = []
        h = self.h_law is not None
        row = dict(kw, h_ready=float(h))
        for k, v in row.items():
            if k == 'W_src':
                self.rec_src_src.append(v); continue
            a = np.zeros(0) if v is None else np.array(v, float).ravel()     # a copy: later changes by the caller do not reach the record
            self.rec.setdefault(k, []).append(a)

    def _write_record(self, folder):
        if not getattr(self, 'rec', None):
            return
        out = {}
        for k, rows in self.rec.items():
            w = max((len(r) for r in rows), default=0)
            out[k] = np.array([np.pad(r, (0, w - len(r)), constant_values=np.nan) for r in rows], float) if rows else np.zeros((0, 0))
        out['W_src_label'] = np.array(self.rec_src_src, dtype=str)
        out['constants'] = np.array(json.dumps(dict(
            ki_att=float(os.environ.get('TRIM_INSERT_KI_ATT', '0')), takeover_h=os.environ.get('TRIM_INSERT_TAKEOVER_H'),
            hold_s=os.environ.get('TRIM_INSERT_HOLD_S'), arm_t=os.environ.get('TRIM_INSERT_ARM_T'),
            template=os.environ.get('TRIM_INSERT_CONSTANT_TEMPLATE'), blend_s=os.environ.get('TRIM_INSERT_BLEND_S'))), dtype=str)
        np.savez(os.path.join(folder, 'insert_inputs.npz'), **out)

    earlier = ()           # run B with the grip watch: what was found before, in its order (another refusal, the loss); it stands first in the end text, whatever ends the run later (a fall, no take-over)

    def _finish(self, reason):
        if any(x not in reason for x in self.earlier):
            reason = 'FAILED: run B refused by name: %s; ended by: %s' % ('; then: '.join(self.earlier), reason)
            if self.insert is not None and self.insert.get('run_b') is not None:
                self.insert['run_b'].end_kind = 'error'          # the refusal did not come to its own end, so no rule ended this run
        self.state = 'done'
        self.reason = reason
        if self.log_file:
            try:
                self._write_record(os.path.dirname(os.path.abspath(self.log_file)))
            except Exception as e:      # logging only: never ends the run
                self.log(f'insert_inputs.npz not written: {type(e).__name__}: {e}')
        if self.ins_pool is not None:
            self.ins_pool.shutdown(wait=False)     # the build thread is not waited on at the end
            self.ins_pool = None
        run_b = {}
        if self.log_file and self.insert is not None and self.insert.get('run_b') is not None:
            try:                        # a record that cannot be written must not take the whole log with it
                run_b = dict(run_b=self.insert['run_b'].summary())
                json.dumps(run_b, default=float)
            except Exception as e:
                run_b = dict(run_b=dict(error='record not written: %s: %s' % (type(e).__name__, e)))
        if self.log_file:
            from . import standhold as SH
            os.makedirs(os.path.dirname(os.path.abspath(self.log_file)), exist_ok=True)
            with open(self.log_file, 'w') as f:
                json.dump(dict(reason=reason, path_file=self.path_file, path_sha=_sha(self.path_file) if self.path_file else None,
                               first_step=self.first_step, rows=self.rows, balance=balance_record(self),
                               move=dict(state=self.move_state, reason=self.move_reason, log=self.move_log),
                               **run_b,
                               insert=None if self.insert is None else dict(label=INSERT_LABEL['own' if self.insert.get('state_mode') == 'own' else 'truth'], state_mode=self.insert.get('state_mode'), state_src=(self.state_src if hasattr(self, 'state_src') else None), path_sha=self.insert.get('path_sha'), stop_path=self.insert.get('stop_path'), arm_delay_s=self.insert['arm_delay_s'],
                                                                             cap_s=self.insert['cap_s'], seated_hold_s=self.insert['seated_hold_s'])),
                          f, default=float)
            if run_b:                   # after the log, so that a problem with the pictures cannot cost it
                try:
                    self.insert['run_b'].save_pictures(os.path.dirname(os.path.abspath(self.log_file)))
                except Exception as e:
                    self.log(f'run_b_pictures.npz not written: {type(e).__name__}: {e}')
