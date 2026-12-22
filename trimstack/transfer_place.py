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
# Empirical per-destination insert height for part1/D01: the planner's z_c. The measured window is about 1.118-1.127 m
# (insert study NOTES, z_c sensitivity 20261219p); 1.17 placed 0/20 at L1 under the bench release. No design derivation found.
PLACE_ZC_PART1_D01 = 1.1232
# DEVELOPMENT. The bench-validated release for part1 at D01: the non-place (place=False) per-finger release at
# z_c 1.1232. Exact planner.plan keyword arguments of the bench run that placed 18/20 at L1, hold 0 (insert_bench
# plan_variant, insert branch with push=None; the CLI flags --squeeze 0.3 --raise-order slerp --insert-stop-m -1
# --open-frac 0.5 --insert-depth-mm 0 --retract-reverse --retract-nudge-mm 1 --retract-nudge-dir 0 0 1
# --finger-open 1.0 0.5 1.0; defaults otherwise). place=True is not usable: finger_open is rejected with place, and
# the place release collides (rack or self collision at every z_c tested). Gate pending.
PLACE_SETTINGS = dict(
    push=None, squeeze=0.3, raise_order='slerp', stop_insert=True, place=False, open_order='thumb_last',
    lean_wall=False, release_mode='open', open_frac=0.5, insert_depth_m=0.0, part_roll_deg=0.0, walk_back_m=None,
    stop_m=-1.0, retract_reverse=True, retract_nudge_m=0.001, retract_nudge_dir=(0., 0., 1.),
    hand_part_override_mm=0.0, finger_open=(1.0, 0.5, 1.0), release_order=None)
STALL_ARM_RAD = .02            # proprioception only: right-arm lag over its baseline during the insert (bench TRIG_ARM_RAD)
STALL_TICKS = 20               # sustained for this many 1 ms ticks (bench TRIG_TICKS)
STALL_HOLD_S = 0.5             # hold the stall posture this long before the backout
BACKOUT_M = 0.010              # back out this far along the planned insert after a stall, then complete
ARM = slice(29, 36)            # right arm motors, actuator order (bench ARM)
BASE_TICKS = 50                # the lag baseline is the mean over the first ticks of the insert
DT = .001


def base_estimate(b, lateral_y, heading_rad):
    """Planner base (wxyz quaternion) from the destination fit: pelvis x = -b, y = lateral, yaw = bias-free heading."""
    q = Rotation.from_euler('z', float(heading_rad)).as_quat()          # x, y, z, w
    return np.array([-float(b), float(lateral_y), PLACE_BASE_Z, q[3], q[0], q[1], q[2]], float)


# DEVELOPMENT, default off (TRIM_PLACE_MEASURED_BASE=1). The planner base from measured quantities only: pelvis roll and
# pitch from the integrated IMU attitude, height from the leg encoders with both feet flat on the floor, yaw from the
# destination fit. The height is a forward-kinematics result on the nominal design model (approach.xml, with feet
# bounding boxes): z = PLACE_FOOT_CALIB_M - min_foot_z(pelvis tilt, leg encoders). PLACE_FOOT_CALIB_M is set once on the
# nominal dock posture so that the nominal stand maps to PLACE_BASE_Z (min_foot_z at the nominal posture is -0.8015 m).
import os as _os
MEASURED_BASE = _os.environ.get('TRIM_PLACE_MEASURED_BASE', '0') == '1'
PLACE_FOOT_CALIB_M = PLACE_BASE_Z + (-0.8015)


def _min_foot_z(root, roll, pitch, joints):
    """Lowest foot point (m, pelvis-origin frame of the design model) for a pelvis with the given roll and pitch and the
    given leg encoders. Feet bounding boxes of the two ankle-roll subtrees. Design model only; no simulator state."""
    import mujoco as mj
    from . import vision
    m = vision._kinematics(str(root))
    d = mj.MjData(m)
    d.qpos[:] = 0.
    d.qpos[3:7] = level_quat(roll, pitch)
    d.qpos[7:50] = np.asarray(joints, float)[:43]
    mj.mj_kinematics(m, d)
    feet = {m.body(k + '_ankle_roll_link').id for k in ('left', 'right')}
    zs = []
    for gid in range(m.ngeom):
        b = int(m.geom_bodyid[gid])
        sub = b
        while sub > 0 and sub not in feet:
            sub = int(m.body_parentid[sub])
        if sub not in feet:
            continue
        c = m.geom_aabb[gid]
        R = d.geom_xmat[gid].reshape(3, 3)
        for sx in (-1., 1.):
            for sy in (-1., 1.):
                for sz in (-1., 1.):
                    zs.append((d.geom_xpos[gid] + R @ (c[:3] + c[3:] * np.array([sx, sy, sz])))[2])
    return float(min(zs))


def measured_base_estimate(root, imu_wxyz, joints, b, lateral_y, heading_rad):
    """Planner base (wxyz) from measured quantities only: IMU roll and pitch, leg encoders (height), the destination fit
    (x = -b, y = lateral) and the bias-free heading. Inputs: imu_wxyz, joints (43 encoders), b, lateral_y, heading_rad."""
    roll, pitch = imu_roll_pitch(imu_wxyz)
    z = PLACE_FOOT_CALIB_M - _min_foot_z(root, roll, pitch, joints)
    q = Rotation.from_euler('ZYX', [float(heading_rad), pitch, roll]).as_quat()      # x, y, z, w
    return np.array([-float(b), float(lateral_y), z, q[3], q[0], q[1], q[2]], float)


# DEVELOPMENT, default off (TRIM_PLACE_LEVEL_GATE=1, with TRIM_PLACE_MEASURED_BASE=1). Before planning the insert, wait
# until the IMU pitch and roll are inside the planner's tested band and stable, then take the measured base. Band from
# the planner-only sweep on the recorded part1 hold: pitch -3 to +1 deg planned (fails at +1.5), roll -2.5 and +1.1 planned.
LEVEL_GATE = _os.environ.get('TRIM_PLACE_LEVEL_GATE', '0') == '1'
LEVEL_PITCH_DEG = (-3.0, 1.0)
LEVEL_ROLL_ABS_DEG = 2.0
LEVEL_STABLE_DEG = 0.5          # pitch and roll range over the stability window
LEVEL_WINDOW_S = 1.0
LEVEL_TIMEOUT_S = 10.0
# DEVELOPMENT, default off (TRIM_PLACE_TILT_GATE=1): the level gate becomes "settled, and |pitch| within the tilt bound";
# the insert planner (waist search on) then decides whether the placement can be planned at the measured tilt. The gate
# records which rule passed (band or tilt). The pitch band above is kept for the default. Scoped to the placement gate
# (insert_stand); the carry gate has its own flag (TRIM_CARRY_TILT_GATE) and stays on the band unless set.
TILT_GATE = _os.environ.get('TRIM_PLACE_TILT_GATE', '0') == '1'


# DEVELOPMENT, default off (TRIM_PLACE_SONIC_REF=live): during the placement segments SONIC's arm and waist reference
# follows the posture the segment commands (the engine's reference otherwise stays at the carry target).
SONIC_REF_LIVE = _os.environ.get('TRIM_PLACE_SONIC_REF', '0') == 'live'


def live_ref_update(targetq, order, ref_ids, target):
    """Write the commanded arm/waist posture (actuator order) into SONIC's reference (targetq, indexed by actuator id).
    order: actuator index -> joint index map of the arm (the tracker's order); ref_ids: actuator ids of the arm/waist refs."""
    for j, jid in enumerate(order):
        if int(jid) in ref_ids:
            targetq[int(jid)] = float(target[j])
    return targetq
# DEVELOPMENT, default off (TRIM_PLACE_LEFT_HOLD=1): before the insert is planned, SONIC's left-arm reference ramps from the
# dock posture to the hold posture over LEFT_HOLD_S, and the planner takes the hold left arm (the dock left arm collides
# with the left hip in the planner). The reference then stays at the hold posture for the insert.
LEFT_HOLD = _os.environ.get('TRIM_PLACE_LEFT_HOLD', '0') == '1'
LEFT_HOLD_S = 1.5


def left_hold_ramp(a0, a1, t, t0, dur=LEFT_HOLD_S):
    """Smoothstep from a0 (at t0) to a1 (at t0 + dur), clamped at both ends. Returns the left-arm reference values."""
    a0, a1 = np.asarray(a0, float), np.asarray(a1, float)
    u = min(1., max(0., (float(t) - float(t0)) / float(dur)))
    return a0 + (3. - 2.*u)*u*u*(a1 - a0)


def left_hold_done(t, t0, dur=LEFT_HOLD_S):
    """True once the left-arm ramp has reached the hold posture."""
    return float(t) - float(t0) >= float(dur)


TILT_MAX_DEG = 8.0               # hard safety bound on |pitch| for the tilt gate


class LevelGate:
    """Waits for a settled, in-band pelvis attitude (IMU only). update() returns ('ready', None), ('wait', None) or
    ('timeout', reason). Timeout is a recorded failure, not a silent plan."""

    def __init__(self, t0, tilt=False):
        self.t0 = float(t0)
        self.hist = []                       # (t, pitch_deg, roll_deg)
        self.last = None
        self.tilt = bool(tilt)               # per-gate rule: False = pitch band (default), True = |pitch| tilt bound
        self.rule = 'tilt' if self.tilt else 'band'

    def update(self, t, imu_wxyz):
        roll, pitch = imu_roll_pitch(imu_wxyz)
        pd, rd = np.degrees(pitch), np.degrees(roll)
        self.last = (pd, rd)
        self.hist.append((float(t), pd, rd))
        self.hist = [h for h in self.hist if h[0] >= float(t) - LEVEL_WINDOW_S]
        if float(t) - self.t0 >= LEVEL_TIMEOUT_S:
            return 'timeout', 'not settled within %.0f s (pitch %.2f, roll %.2f deg)' % (LEVEL_TIMEOUT_S, pd, rd)
        if self.tilt:
            if not (abs(pd) <= TILT_MAX_DEG and abs(rd) <= LEVEL_ROLL_ABS_DEG):
                return 'wait', None
        elif not (LEVEL_PITCH_DEG[0] <= pd <= LEVEL_PITCH_DEG[1] and abs(rd) <= LEVEL_ROLL_ABS_DEG):
            return 'wait', None
        if len(self.hist) < 2 or float(t) - self.hist[0][0] < LEVEL_WINDOW_S * 0.9:
            return 'wait', None
        pitches = [h[1] for h in self.hist]
        rolls = [h[2] for h in self.hist]
        if max(pitches) - min(pitches) > LEVEL_STABLE_DEG or max(rolls) - min(rolls) > LEVEL_STABLE_DEG:
            return 'wait', None
        return 'ready', None


def level_quat(roll, pitch):
    """Attitude with yaw zero and the given roll and pitch (wxyz), for the yaw-free rack fit."""
    q = Rotation.from_euler('ZYX', [0., float(pitch), float(roll)]).as_quat()
    return np.array([q[3], q[0], q[1], q[2]], float)


def imu_roll_pitch(imu_wxyz):
    """Roll and pitch (rad) of the integrated IMU attitude (wxyz). Yaw is discarded: the gyro yaw drifts."""
    w, x, y, z = np.asarray(imu_wxyz, float) / np.linalg.norm(imu_wxyz)
    yaw, pitch, roll = Rotation.from_quat([x, y, z, w]).as_euler('ZYX')
    return float(roll), float(pitch)


# DEVELOPMENT, default off (TRIM_PLACE_WAIST_SEARCH=1, or plan_insert(waist_search=True)). The torso sweep
# (torso_align, torso_end) is chosen per base estimate by InsertPlanner.plan_waist_search; the configured pair below is
# tried first, so a base that plans today keeps its plan. Planner-only reach study: development; gate pending.
WAIST_SEARCH = _os.environ.get('TRIM_PLACE_WAIST_SEARCH', '0') == '1'
# DEVELOPMENT, default off (TRIM_PLACE_NUDGE_SEARCH=1, or plan_insert(nudge_search=True)): the retract nudge is chosen
# by computed clearance (InsertPlanner.plan_nudge_search, over the waist search).
NUDGE_SEARCH = _os.environ.get('TRIM_PLACE_NUDGE_SEARCH', '0') == '1'
# DEVELOPMENT, default off (TRIM_PLACE_STAGED_SEARCH=1, or plan_insert(staged_search=True)): engine-mode search with a
# planning time budget (InsertPlanner.plan_staged_search). Takes precedence over the nudge and waist searches.
STAGED_SEARCH = _os.environ.get('TRIM_PLACE_STAGED_SEARCH', '0') == '1'
# DEVELOPMENT, default off (TRIM_PLACE_IK_RESTART=1, or plan_insert(ik_restart=True)): perturbed wrist-IK restarts, used by
# the placement planner's own arm only (never by carry or pick).
IK_RESTART = _os.environ.get('TRIM_PLACE_IK_RESTART', '0') == '1'


def _plan_profile(root, base, T_wrist_part, q_joints, candidate, arm_order, dest_slot, part_id,
                  waist_search, nudge_search, staged_search, ik_restart=None):
    """TRIM_PLACE_PROFILE path (NOTES 39bb). Refuses any explicit search request and any release flag not in effect."""
    from . import insert_plan as _ip
    from .insert_plan import InsertPlanner
    if _os.environ.get('TRIM_PLACE_PROFILE_ACK') != 'grip-unverified-in-sim':
        # fail closed (NOTES 39bb, 39bg): the grip offset is implemented in SegmentTrack but not yet exercised in a sim run
        raise ValueError('TRIM_PLACE_PROFILE=%s needs TRIM_PLACE_PROFILE_ACK=grip-unverified-in-sim (grip offset implemented, not yet exercised in sim)' % PLACE_PROFILE)
    if any(x not in (None, False) for x in (waist_search, nudge_search, staged_search)):
        raise ValueError('TRIM_PLACE_PROFILE=%s is plain search only' % PLACE_PROFILE)
    if not (_ip.SUPPORTED_RELEASE and _ip.RELEASE_SWEPT and _ip.RELEASE_START_DEPTH and _ip.SETDOWN_PRELOAD_ON and _ip.RETRACT_REVERSED):
        raise ValueError('TRIM_PLACE_PROFILE=%s: a release flag is not in effect (insert_plan imported before the profile)' % PLACE_PROFILE)
    zc = PLACE_ZC_PART1_D01 if (dest_slot == 'D01' and part_id == 'part1') else 1.17
    planner = InsertPlanner(root, dest_slot, base, torso_align=np.array([-0.2, 0., 0.]),
                            torso_end=np.array([0.85, 0.30, 0.40]), z_c=zc, part_id=part_id)
    ik = IK_RESTART if ik_restart is None else bool(ik_restart)
    planner.arm.ik_restart = ik
    if not np.array_equal(np.asarray(planner.arm.order), np.asarray(arm_order)):
        raise ValueError('planner actuator order differs from the carry arm')
    q_hold = np.zeros(50)
    q_hold[7:50] = np.asarray(q_joints, float)
    hold_fingers = np.asarray(q_joints, float)[-7:].copy()           # the finger encoders at plan time (policy-available)
    segments = planner.plan(q_hold, np.asarray(T_wrist_part, float), candidate, hold_fingers=hold_fingers, closed_from_hold=True,
                            **dict(PLACE_SETTINGS, squeeze=0.0))
    # grip command (NOTES 39bg): the library closure minus the encoder hold, joint order, converted to motor order as the bench does
    grip_joint = np.asarray(planner.closed_posture(candidate), float) - q_hold[43:50]
    grip_motor = motor_grip_offset(grip_joint, arm_order)
    rep = dict(planner.report)
    rep['place_profile'] = profile_record(ik_restart=ik)
    rep['place_profile']['grip_offset_motor_rad'] = [round(float(v), 5) for v in grip_motor]
    rep['grip_off_motor'] = grip_motor
    return segments, rep


def plan_insert(root, base, T_wrist_part, q_joints, candidate, arm_order, dest_slot='D01', part_id='part1',
                waist_search=None, nudge_search=None, staged_search=None, ik_restart=None):
    """Planner segments [(name, seconds, angles, ff)] with the c80 settings. Raises on any rejection (the caller holds).
    waist_search: None = WAIST_SEARCH (environment, default off); True plans through InsertPlanner.plan_waist_search."""
    from .insert_plan import InsertPlanner
    if PLACE_PROFILE:
        return _plan_profile(root, base, T_wrist_part, q_joints, candidate, arm_order, dest_slot, part_id,
                             waist_search, nudge_search, staged_search, ik_restart)
    # The measured height applies to part1 at D01 only; other destinations and parts keep the previous planner value.
    zc = PLACE_ZC_PART1_D01 if (dest_slot == 'D01' and part_id == 'part1') else 1.17
    planner = InsertPlanner(root, dest_slot, base, torso_align=np.array([-0.2, 0., 0.]),
                            torso_end=np.array([0.85, 0.30, 0.40]), z_c=zc, part_id=part_id)
    planner.arm.ik_restart = IK_RESTART if ik_restart is None else bool(ik_restart)
    # DEVELOPMENT, default off (TRIM_PLACE_MEASURED_FINGERS=1): the hand-rack check uses the measured finger encoders
    # (policy-observable) while the fingers are closed. The commanded closure is unchanged.
    planner.clear_fingers = np.asarray(q_joints, float)[-7:].copy() if MEASURED_FINGERS else None
    if not np.array_equal(np.asarray(planner.arm.order), np.asarray(arm_order)):
        raise ValueError('planner actuator order differs from the carry arm')
    q_hold = np.zeros(50)
    q_hold[7:50] = np.asarray(q_joints, float)                       # joint order, as the planner reads it
    search = WAIST_SEARCH if waist_search is None else bool(waist_search)
    nudge = NUDGE_SEARCH if nudge_search is None else bool(nudge_search)
    staged = STAGED_SEARCH if staged_search is None else bool(staged_search)
    plan = planner.plan_staged_search if staged else (planner.plan_nudge_search if nudge else (planner.plan_waist_search if search else planner.plan))
    segments = plan(q_hold, np.asarray(T_wrist_part, float), candidate, **PLACE_SETTINGS)
    return segments, dict(planner.report)


def _smooth_index(u, n):
    """Pick smoothstep between postures, as the bench runs its segments: returns (index, fraction)."""
    frac = (3. - 2. * u) * u * u * (n - 1)
    k = min(int(frac), n - 2) if n > 1 else 0
    return k, frac - k

# DEVELOPMENT, default off (TRIM_ARM_VEL_REF=1): the PD law damps toward the planned rate, D = kd*(qd_ref - qd), instead of
# toward zero rate, D = -kd*qd. Shared by SegmentTrack (engine) and the bench, so both use the same law.
ARM_VEL_REF = _os.environ.get('TRIM_ARM_VEL_REF', '0') == '1'
MEASURED_FINGERS = _os.environ.get('TRIM_PLACE_MEASURED_FINGERS', '0') == '1'   # DEVELOPMENT, default off

# DEVELOPMENT, default off (TRIM_PLACE_PROFILE=bench-ms, NOTES 39bb): the bench milestone profile on the engine path. Empty =
# off (no change at all). bench-ms = planner.plan with squeeze 0.0, hold_fingers = the joint encoders' finger part of the
# plan posture (plan_joints[-7:], policy-available), closed_from_hold, and the five release flags. Unknown names and
# conflicting individually set flags are refused. The release flags are read at insert_plan import, so they are set here
# before that import; plan_insert refuses if insert_plan was imported earlier without them.
PLACE_PROFILE = _os.environ.get('TRIM_PLACE_PROFILE', '').strip()
PLACE_PROFILES = ('bench-ms',)
PROFILE_RELEASE_FLAGS = ('TRIM_PLACE_SUPPORTED_RELEASE', 'TRIM_RELEASE_SWEPT', 'TRIM_RELEASE_START_DEPTH',
                         'TRIM_SETDOWN_PRELOAD', 'TRIM_RETRACT_REVERSED')
PROFILE_CONFLICT_FLAGS = ('TRIM_PLACE_STAGED_SEARCH', 'TRIM_PLACE_NUDGE_SEARCH', 'TRIM_PLACE_WAIST_SEARCH',
                          'TRIM_PLACE_MEASURED_FINGERS', 'TRIM_RELEASE_ROBUST')
if PLACE_PROFILE:
    if PLACE_PROFILE not in PLACE_PROFILES:
        raise ValueError('unknown TRIM_PLACE_PROFILE %r (known: %s)' % (PLACE_PROFILE, ', '.join(PLACE_PROFILES)))
    for _k in PROFILE_CONFLICT_FLAGS:
        if _os.environ.get(_k, '0') == '1':
            raise ValueError('TRIM_PLACE_PROFILE=%s conflicts with %s=1' % (PLACE_PROFILE, _k))
    for _k in PROFILE_RELEASE_FLAGS:
        if _os.environ.get(_k, '1') != '1':
            raise ValueError('TRIM_PLACE_PROFILE=%s conflicts with %s=%s' % (PLACE_PROFILE, _k, _os.environ[_k]))
        _os.environ[_k] = '1'


def profile_record(ik_restart=None):
    """The resolved placement profile and every flag it depends on (NOTES 39bb, 39bg). None when the profile is off."""
    if not PLACE_PROFILE:
        return None
    from . import insert_plan as _ip
    reest = _os.environ.get('TRIM_PLACE_REESTIMATE', '0') == '1'
    imu_yaw = _os.environ.get('TRIM_DEST_FIT_IMU_YAW', '0') == '1'
    if reest:   # carry._place_begin tests the re-estimate path first
        base_source = 'reestimate: navigation dock fit' + (' with IMU yaw (TRIM_DEST_FIT_IMU_YAW=1)' if imu_yaw else '')
    elif MEASURED_BASE:
        base_source = 'measured: IMU tilt and leg-encoder height (TRIM_PLACE_MEASURED_BASE)'
    else:
        base_source = 'rack-front head-depth fit at place-begin (carry._rack_heading); window yaw is a different measure'
    return dict(name=PLACE_PROFILE, squeeze=0.0, hold_fingers='plan_joints[-7:] (joint encoders)', closed_from_hold=True,
                search='plain', SUPPORTED_RELEASE=bool(_ip.SUPPORTED_RELEASE),
                RELEASE_SWEPT=bool(_ip.RELEASE_SWEPT), RELEASE_START_DEPTH=bool(_ip.RELEASE_START_DEPTH),
                SETDOWN_PRELOAD=bool(_ip.SETDOWN_PRELOAD_ON), RETRACT_REVERSED=bool(_ip.RETRACT_REVERSED),
                STAGED_SEARCH=bool(STAGED_SEARCH), NUDGE_SEARCH=bool(NUDGE_SEARCH), WAIST_SEARCH=bool(WAIST_SEARCH),
                MEASURED_FINGERS=bool(MEASURED_FINGERS), LEFT_HOLD=bool(LEFT_HOLD),
                IK_RESTART=bool(IK_RESTART if ik_restart is None else ik_restart),
                SETDOWN_MARGIN_GATE=bool(_ip.SETDOWN_MARGIN_GATE), REACH_PAIR_ORDER=bool(_ip.REACH_PAIR_ORDER),
                RELEASE_ROBUST=bool(_ip.RELEASE_ROBUST), MEASURED_BASE=bool(MEASURED_BASE), REESTIMATE=reest,
                base_source=base_source, in_hand_source='in-hand estimate (policy)',
                grip_command='closed stages: library closure minus encoder hold (policy values), ramped out over release',
                execution_differences=['stall response: engine holds 0.5 s and backs out 10 mm on arm lag; bench optional detector uses leg error, 0.3 s hold, returns over 2.0 s',
                                       'base compensation (bench --base-comp) not implemented on the engine path',
                                       'wrist correction (bench --correct) and milestone re-estimate not implemented on the profile path'])


def planned_rate(angles, u, seconds):
    """Planned joint rate (rad/s, actuator order) of the smoothstep track at fraction u of a segment of `seconds`.
    Exact derivative of the interpolation in _smooth_index: d/dt = (A[k+1]-A[k]) * (n-1) * 6u(1-u) / seconds.
    Zero for a single posture, zero duration, and at the segment ends (u = 0 or 1)."""
    A = np.asarray(angles, float)
    n = len(A)
    if n < 2 or seconds <= 0:
        return np.zeros(A.shape[-1])
    k, _ = _smooth_index(u, n)
    return (A[k + 1] - A[k]) * (n - 1) * 6. * u * (1. - u) / seconds


def pd_damping(kd, qd, qd_ref):
    """The derivative term of the arm law: -kd*qd (rate to zero), or kd*(qd_ref - qd) when ARM_VEL_REF is on."""
    kd = np.asarray(kd, float)
    if ARM_VEL_REF:
        return kd * (np.asarray(qd_ref, float) - np.asarray(qd, float))
    return -kd * np.asarray(qd, float)


GRIP_CMD_STAGES = ('squeeze', 'raise trim', 'align at mouth', 'reestimate transition', 'insert', 'set-down', 'stall hold', 'stall backout',
                   'stall_hold', 'backout', 'hold', 'reestimate hold')   # engine names (stall_hold, backout) as well as the bench names
GRIP_RELEASE_RAMP_S = 0.3


def grip_command_weight(name, t_in_stage):
    """Weight of the grip-command offset in a stage (NOTES 39bg; same rule as insert_bench.grip_command_weight, parity tested):
    1 in the closed stages, linear ramp to 0 over the release, 0 otherwise."""
    if name in GRIP_CMD_STAGES or name.startswith('static hold') or name == 'engage dwell':
        return 1.
    if name == 'release':
        return float(max(0., 1. - float(t_in_stage) / GRIP_RELEASE_RAMP_S))
    return 0.


def motor_grip_offset(grip_joint, order):
    """Joint-order finger offset to motor order (same rule as insert_bench.motor_grip_offset, parity tested)."""
    g = np.asarray(grip_joint, float).ravel()
    idx = np.asarray(order, int)[-7:] - 36
    if g.shape != (7,) or np.any(idx < 0) or np.any(idx > 6) or sorted(idx.tolist()) != list(range(7)):
        raise ValueError('grip offset needs 7 joint values and finger order indices 36..42')
    return g[idx]


class SegmentTrack:
    """Runs planned segments on the actuator-order PD law. Proprioception only (encoders, rates, the plan).

    On a stall during 'insert' the track holds the stall posture (STALL_HOLD_S), then backs out BACKOUT_M along the
    planned insert (the insert knots replayed in reverse over the same fraction of the insert time), then completes.
    insert_len_m is the planned hand travel of the insert; without it the track holds and completes (no backout)."""

    def __init__(self, segments, kp, kd, limit, stall_thresh=STALL_ARM_RAD, stall_ticks=STALL_TICKS, insert_len_m=None):
        self.segments = [(str(n), float(s), np.asarray(a, float), np.asarray(f, float)) for n, s, a, f in segments]
        self.kp, self.kd, self.limit = np.asarray(kp, float), np.asarray(kd, float), np.asarray(limit, float)
        self.insert_len_m = None if not insert_len_m else float(insert_len_m)
        self.k = 0
        self.t = 0.
        self.grip_off = None      # NOTES 39bg: 7-vector finger grip offset (motor order), set by carry under the profile only
        self.last_target = None   # the posture the tracker commands this tick (actuator order); TRIM_PLACE_SONIC_REF=live reads it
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
        pre_grip = np.array(target, float, copy=True)     # the planned target before the grip command (the stall response replays it)
        if self.grip_off is not None:
            # NOTES 39bg: the bench's grip command (insert_bench.py:945-948) on the finger command, weight by stage and time in it
            target = np.array(target, float, copy=True)
            target[-7:] += grip_command_weight(name, self.t) * np.asarray(self.grip_off, float)
        self.last_target = np.asarray(target, float).copy()
        sen = np.asarray(sensed, float)[order]
        qd = np.asarray(rates, float)[order]
        qd_ref = planned_rate(angles, u, seconds)
        cmd = np.clip(f + self.kp*(target - sen) + pd_damping(self.kd, qd, qd_ref), -self.limit, self.limit)
        stalled = False
        if name == 'insert' and self.stall is None:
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
                self._backout(k, s, pre_grip, angles, ff, seconds, f)
                stalled = True
                return cmd, stalled
        if not stalled and self.t >= seconds:
            self.k += 1
            self.t = 0.
            if self.k >= len(self.segments):
                self.done = True
        return cmd, stalled

    def _backout(self, k, s, target, angles, ff, seconds, f_hold):
        """Stall response: hold the stall posture, then replay the insert knots in reverse over BACKOUT_M of hand travel.
        The insert is linear in hand space, so BACKOUT_M / insert_len_m is the fraction of the insert knots (and time) to undo.
        Without insert_len_m only the hold is applied and the track completes."""
        target = np.asarray(target, float)
        hold = np.repeat(target[None, :], 2, axis=0)
        f_hold = np.asarray(f_hold, float)                    # the stall tick's feedforward (gravity and part load)
        segs = [('stall_hold', STALL_HOLD_S, hold, np.repeat(f_hold[None, :], 2, axis=0))]
        self.stall['backout_m'] = 0.0
        A, F = np.asarray(angles, float), np.asarray(ff, float)
        n = len(A)
        if self.insert_len_m and n > 1:
            frac = min(1., BACKOUT_M / self.insert_len_m)
            pos = k + s                                       # stall position in knot units
            back = max(0., pos - frac * (n - 1))
            m = max(2, int(np.ceil(abs(pos - back))) + 1)
            idx = np.linspace(pos, back, m)
            grid = np.arange(n)
            ang = np.array([np.interp(idx, grid, A[:, j]) for j in range(A.shape[1])]).T
            fff = np.array([np.interp(idx, grid, F[:, j]) for j in range(F.shape[1])]).T
            segs.append(('backout', max(seconds * frac, 0.05), ang, fff))
            self.stall['backout_m'] = round(float((pos - back) / (n - 1) * self.insert_len_m), 5)
            self.stall['backout_knots'] = [round(float(pos), 3), round(float(back), 3)]
        self.segments = segs
        self.k, self.t = 0, 0.
