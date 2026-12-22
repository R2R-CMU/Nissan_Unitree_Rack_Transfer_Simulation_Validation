"""DEVELOPMENT BENCH, warm-started from a recorded hold. Not a pipeline trial. Simulation only.

The bench loads the engine's stocked scene (g1_free.xml, stick solver, impratio 50), puts the robot at the D01
insertion dock with the arm, hand and waist encoders of the recorded S15 hold, and places the part at the recorded
truth wrist-to-part transform (bench initialisation only). The planner never sees truth: it receives the nominal
dock, the nominal design and the in-hand pose with a configurable error (a stand-in for the wrist estimate).
Segments run under the Pick PD law with gravity feedforward from the planner. Contacts, part pose and grip effort
are recorded per segment. After the final walk the part free-settles for 1.0 s and is scored with place_eval.score.
Run:  python -m trimstack.insert_bench --err-mm 0 0 0 --dy -0.02 --dz 0 --out DIR
"""
import argparse, json, sys
import os as _os_bench
from pathlib import Path
import numpy as np, mujoco as mj
from scipy.spatial.transform import Rotation
from .engine import scene_for, model
from .job import ROOT
from .motion import Unreachable, _layout
from .insert_plan import InsertPlanner, _quat_wxyz, mj_quat_to_mat, LIMP_RAMP_S
from .support_detect import SupportDetector
from . import part_loss
from . import stand_servo
from . import bench_snapshot as _bench_snapshot   # evaluator-only snapshot (default off, env TRIM_SNAPSHOT_AT)
# DEVELOPMENT flag (TRIM_SUPPORT_RESIDUAL=1): the support detector measures torque minus the planned feedforward
SUPPORT_RESIDUAL = _os_bench.environ.get('TRIM_SUPPORT_RESIDUAL', '0') == '1'
# DEVELOPMENT (NOTES 39w A): log the normal force of every hand-rack contact at every tick of every stage (evaluation only).
CONTACT_FORCE = _os_bench.environ.get('TRIM_BENCH_CONTACT_FORCE', '0') == '1'
from .place_eval import score
from .transfer_place import imu_roll_pitch, planned_rate, pd_damping

class _Unset:
    """Stands in for a workstation path that was not configured. Any use fails with the variable name."""
    def __init__(self, name):
        self.name = name
    def _fail(self):
        raise SystemExit('%s must be set to a path (no workstation default path)' % self.name)
    def __fspath__(self):
        self._fail()
    def __str__(self):
        self._fail()
    def read_text(self, *a, **k):
        self._fail()
    def __truediv__(self, other):
        self._fail()


def _configured(name):
    import os
    return Path(os.environ[name]) if os.environ.get(name) else _Unset(name)


HOLD_RUN = _configured('TRIM_HOLD_RUN')            # recorded hold run (config.json, trajectory.npz); required for use
CANDIDATE_LIB = _configured('TRIM_CANDIDATE_LIB')  # grasp candidate library json (part1); required for use
DT = .001
DOCK_BASE = np.array([-0.51, 0.0725, 0.78420218, 1., 0., 0., 0.])   # D01 insertion dock (nominal)
BENCH_PART = 'part_S15'
RACK_BODIES = ('target_cart', 'source_cart')
GRIP_MIN_N_M = .06       # check grip threshold (Pick: 'no opposed finger load')
FREE_SETTLE_S = 1.0
SETTLE_S = .5
# lower-to-contact trigger (policy signal only): right-arm PD tracking error rises above its early baseline
TRIG_ARM_RAD = .02       # rise over the baseline (rad) on any right-arm motor
TRIG_TICKS = 20         # sustained for this many 1 ms ticks
TRIG_BASE_TICKS = 50    # baseline = mean arm error over the first ticks of the segment
STALL_LEG_RAD = .008    # DEVELOPMENT stall detector (proprioception only): leg tracking error threshold (rad)
STALL_TICKS = 20        # sustained for this many 1 ms ticks
ARM = slice(29, 36)     # right arm motors in actuator (motor) order
REF_ROT = np.array([[1., 0., 0.], [0., 0., -1.], [0., 1., 0.]])   # ROT_X_90 (insertion orientation)
STOP_REPLAN = True       # re-measure at the stop and shift the lower/release reference onto the slot line
REPLAN_MAX = 2          # re-measure after each raise (the replanned raise slips the part too)
BASE_COMP_STAGES = ('insert', 'lower', 'release')     # base-motion compensation applies here (TRIM_PLACE_BASE_COMP)
# DEVELOPMENT (NOTES 39ae): the supported set-down press and the reversed retract are arm motion against the rack, so the
# correction must stay on through them (the default ramps out at any stage not listed; set-down and retract were missing)
BASE_COMP_STAGES_SUPPORTED = BASE_COMP_STAGES + ('set-down', 'retract')
BASE_COMP_RAMP_S = 0.15                              # the offset ramps in over this time at the start of each segment
# DEVELOPMENT (NOTES 39ae, --milestone only): the closed datum is the MEASURED hold posture, so the finger PD error there is
# zero and the fingers would carry no grip force. The policy commanded the library closure and stalled on the part; the bench
# adds the library-minus-measured closure to the finger command during the closed stages, and ramps it out over the release.
GRIP_CMD_STAGES = ('squeeze', 'raise trim', 'align at mouth', 'reestimate transition', 'insert', 'set-down', 'stall hold', 'stall backout', 'hold', 'stand ramp', 'stand hold',
                   'reestimate hold', 'replan refused hold', 'settle hold', 'planning hold', 'bridge')      # 'reestimate hold' (NOTES 39ae amend. 8): a closed stage, the grip is held through the hold; 'replan refused hold' (NOTES 39be part 3): the same closed grip while a refused replan holds
from .reestimate import (REESTIMATE_HOLD_S, BUDGET_MM, BUDGET_DEG, WristSensor, calibration_for, estimate_from_sample,
                         error_vs_truth, within_budget, registration_record,
                         safe_registration_record)
GRIP_RELEASE_RAMP_S = 0.3
# DEVELOPMENT (NOTES 39ae amendment 3, default off, --milestone-slow-raise): the raise trim lasts 3.3 s instead of 1.65 s.
# The index pad reaches its friction limit later and the in-hand creep is about half at matched hand angles.
MILESTONE_SLOW_RAISE_S = 3.3
# DEVELOPMENT (NOTES 39bl, --standoff-raise METRES, default off): raise at a stand-off, then step in with the part held.
# The raise joint samples are the present-stand plan's, executed from a base METRES further back. The walk command is the
# nominal distance plus the stand skill's stop margin (MissionSkill.walk_to stops within 0.04 m). The present insert stand
# is the executed base at the -0.06 range offset.
STANDOFF_PRESENT_DR = -0.06        # --offset-range-m of the present insert stand (x = -0.45 m); the stand-off start adds METRES
STANDOFF_WALK_STOP_M = .02         # walk_hold stops .02 m short of its distance (FORWARD_LEAD, navigation.py walk_hold)
STANDOFF_SERVO_AVG = 5             # samples averaged in a settled pose read (0.5 s at 10 Hz; 39bo amendment 4)
STANDOFF_LAT_STOP_M = .04          # walk_to stops within 0.04 m of its goal (MissionSkill._twist)
STANDOFF_WALK_SPEED = .28          # MISSION_WALK_SPEED (navigation.py): the stand skill's walking speed, 0.28 m/s
STANDOFF_HOLD_S = 3.0
STANDOFF_CHUNK_S = .1
# DEVELOPMENT (NOTES 39br task B, default off): the raise is planned from the present-stand base recorded in run
# milestone-standoff2-live-9312 (its plan_base_used), not from the measured base; the executed base is the start offset.
RAISE_PLAN_BASE_REF = [-0.45, 0.0725, 0.78567367, 0.99954546, 0.00130672, -0.03011928, 0.00003938]
RAISE_GUARD_LIMIT_MM = 15.0        # the raise part-rack limit (unchanged)
PLANTED_BASE = None                # DEVELOPMENT (NOTES 39bu, --planted-base VARIANT, default off): planted-foot estimate feeds the base comp
POLICY_LOG = False                 # DEVELOPMENT (NOTES 39bt step A, --policy-log, default off): the policy's own readings per rack tick
STANDOFF_WALK_TIMEOUT_S = 12.0      # above the skill's own move timeout and its settle (6 s, navigation.py)
STANDOFF_DIST_MAX_M = .5          # query range (39bq amendment 1: widened from .3 so a 0.30 m start reads true) of the truth part-rack minimum distance (m)
STANDOFF_LOG_TICKS = 10            # per-tick evaluation log every 10 ms (joints, targets, legs, feet, odometry)
STANDOFF_STAGES = ('step-in', 'step hold', 'stop hold')   # closed-grip stages of the stand-off path (grip command as the raise)
# DEVELOPMENT (NOTES 39bq, --char-cmd, default off): the eight characterisation commands run in place of the step-in. Each
# step is a navigation primitive or a timed body twist (vx, vy, wz m/s, m/s, rad/s; duration s). 'walk' distances are the
# walk_hold distance (the stop margin is added as in the step-in); its heading is the start heading plus the offset (rad).
CHAR_COMMANDS = {     # NOTES 39bq amendment 1 (replaces the first list)
    'B1-turn-0p60': [('turn', 0.60)],
    'B2-fwd-turn': [('timed', 0.28, 0., 0.3, 1.0)],
    'B3-back-turn': [('timed', -0.28, 0., 0.3, 1.0)],
    'B4-sidewalk': [('timed', 0., 0.20, 0., 1.0)],
    'B5-stepback-walkin': [('back', 0.10), ('walk', 0.10, 0.)],
    'B6-turn-walk-turn': [('turn', 0.35), ('walk', 0.20, 0.35), ('turn', -0.35)],
    'B7-long-approach': [('walk', 0.25, 0.)],
    'B8-turn-0p20': [('turn', 0.20)],
    # 39bq amendment 4 (held set-up runs): the same commands with heading-held steps where a step moves the base
    'H2-fwd-turn': [('timed', 0.28, 0., 0.3, 1.0)],
    'H4-sidewalk': [('timed', 0., 0.20, 0., 1.0)],
    'H5-stepback-walkin': [('backh', 0.10), ('walk', 0.10, 0.)],
    'H6-turn-walk-turn': [('turn', 0.35), ('walk', 0.20, 0.35), ('turn', -0.35)],
    'H7-long-approach': [('walk', 0.25, 0.)],
    'H8-held-fwd': [('fwdh', 0.25)],
}
CHAR_SETUP_BACK_M = .25   # 39bq amendment 4: set-up back step; setup 'held' uses 'backh' (heading hold to the stand start heading)   # 39bq amendment 3: labelled set-up step back after a raise at M = 0.075 (the raise plan fails at M >= 0.12)
CHAR_AT = ('raise', 'pre')      # 'raise': command after the stand-off raise; 'pre': control, from the stand before the raise
CHAR_STEP_TIMEOUT_S = 8.       # outer limit over a timed twist's duration (above the skill's own settle)
CHAR_TURN_TIMEOUT_S = lambda angle: 5. + abs(float(angle)) / .25    # above the skill's move and settle limits
# DEVELOPMENT (--stand-servo, NOTES 39bo, default off): the servo's target is the present insert stand (x -0.45, y 0.0725, yaw 0).
STANDOFF_SERVO_TARGET = (float(DOCK_BASE[0]) - STANDOFF_PRESENT_DR, float(DOCK_BASE[1]), 0.)
STANDOFF_SERVO_SOURCES = {'oracle-noise-A': ('oracle', (.005, .005, np.radians(.5))),     # 39bo amendment 4 (bias drawn per run)
                          'oracle-noise-B': ('oracle', (.010, .010, np.radians(1.0))),
                          'oracle-noise-1x': ('oracle', (.030, .060, np.radians(8.))),     # first registration (run as registered)
                          'oracle-noise-2x': ('oracle', (.060, .120, np.radians(16.))),
                          'leg-odometry': ('odometry', None),
                          'headcam-stub': ('stub', None)}


def motor_grip_offset(grip_joint, order):
    """Joint-order finger offset (qpos 43..49: thumb 0-2, middle 3-4, index 5-6, the planner's order) to the motor order of
    the last 7 actuators (Bench.order: motor slot 36+k reads joint order[36+k]-36)."""
    g = np.asarray(grip_joint, float).ravel()
    idx = np.asarray(order, int)[-7:] - 36
    if g.shape != (7,) or np.any(idx < 0) or np.any(idx > 6) or sorted(idx.tolist()) != list(range(7)):
        raise ValueError('grip offset needs 7 joint values and finger order indices 36..42')
    return g[idx]


def grip_command_weight(name, t_in_stage):
    """Weight (0..1) of the grip-command offset in stage `name`, t_in_stage seconds into it. 1 in the closed stages, linear
    ramp to 0 over GRIP_RELEASE_RAMP_S inside 'release', 0 otherwise (the settle keeps the library closure as its command)."""
    if name in GRIP_CMD_STAGES or name.startswith('static hold') or name == 'engage dwell' or name in STANDOFF_STAGES:
        return 1.      # the static holds (NOTES 39ae amendment 4) are closed stages: the same grip command as the raise
    if name == 'release':
        return float(max(0., 1. - float(t_in_stage) / GRIP_RELEASE_RAMP_S))
    return 0.
# DEVELOPMENT (NOTES 39ae amendment 4, --static-holds, default off; diagnostic and evaluation only): the raise trim is split at
# the samples where the NET hand rotation from the hold pose reaches each angle in STATIC_HOLD_DEG; the hand is held still
# for STATIC_HOLD_S at the start, at each split and at the align pose. The pads are summarised over the last
# STATIC_HOLD_SUMMARY_S of each hold. The split moves follow the planned path (same posture samples, same smoothstep law).
STATIC_HOLD_S = 1.5
STATIC_HOLD_DEG = (45., 90.)
STATIC_HOLD_SUMMARY_S = 1.0
STATIC_HOLD_PLAN = []    # the holds of the last run: stage name, sample index, net and path rotation (deg), written to the run JSON
RAISE_PATH = {}          # the raise trim's net and path-integrated hand rotation (deg), written to the run JSON (evaluation only)
PAD_FINGERS = ('thumb', 'index', 'middle')
# DEVELOPMENT (NOTES 39ae amendment 6, --diag-rigid-base, default off): DIAGNOSTIC INSTRUMENT; NOT A RESULT; NOT POLICY. A stiff
# weld of the pelvis to the world, engaged after the gate's plan; the target ramps from the pose at engagement to the plan base
# over DIAG_RAMP_S, then a labelled dwell (arm still) before the first planned segment. The part and the hand are not constrained.
DIAG_LABEL = 'diagnostic instrument; not a result; not policy'
DIAG_ON = False                    # set by main from --diag-rigid-base only
DIAG_RAMP_S = 1.0
DIAG_ENGAGE_S = 1.5
DIAG_SOLREF = '0.002 1'
DIAG_SOLIMP = '0.9999 0.99999 0.0001 0.5 2'
# placement score and gate pass fields: withheld from the result when the instrument is on (diag_guard)
DIAG_SCORE_KEYS = ('placed', 'failed', 'correct_opening', 'inside', 'no_overhang', 'stable', 'released',
                   'right_orientation', 'settled_in', 'partner_side_clear')
CORR_STAGES = ('align at mouth', 'insert', 'lower', 'release', 'settle', 'retract', 'push posture', 'push approach',
                 'push', 'retract after push', 'walk posture')   # closed-loop wrist correction (encoders + FK only)
PUSH_TRACE_TICKS = 100   # evaluator-only trace of the part during the push, every 100 ms
PUSH_CAP_RAD = .5        # post-release push: arm tracking error rise (rad, policy signal) that stops the push early.
                         # The default records the rise without stopping; set from the first run's arm_err_excess_max.
CORR_EVERY = 20          # ticks between corrections (20 ms)
CORR_MODE = 'pi'          # 'p' proportional (default) or 'pi'
CORR_KP = 1.0            # proportional gain on the least-squares step (mode 'p')
CORR_KI = .2             # integral gain on the damped least-squares step
CORR_STEP_RAD = .05      # clamp per step, per arm joint
CORR_LIMIT_RAD = .15     # clamp on the accumulated offset, per arm joint
CORR_LAMBDA = .05        # damping of the least-squares solve
PRE_PUSH_MM = 3.        # stability gate before any push: part displacement over the settle
PRE_PUSH_DEG = 3.       # and tilt over the settle
PAD_OVER_M = .005        # pre-push gate: trailing support pad at or beyond the mouth by +5 mm, i.e. over the floor
PRE_PUSH_TILT_DEG = 25.  # pre-push gate: loose bound on the long-axis elevation and the roll (tail drops exceed it)
TAIL_BAND_M = .060       # trailing band (from the trailing end) used to find the trailing support pad
GATE_FLOOR_MM = 3.      # resting: lowest part vertex within this of the slot floor


def hold_seed(run=None):
    """Engine seed of a recorded hold run (its config.json). The seed selects the pick, so it is the grasp setup."""
    return int(json.loads((Path(run or HOLD_RUN) / 'config.json').read_text())['seed'])


def hold_frames(m, run=None):
    """Recorded hold end: (encoder posture, truth wrist-to-part transform, wrist pose in the bench frame).
    run: hold run directory (default HOLD_RUN, seed 0). Used only to initialise the bench and for evaluation."""
    z = np.load(Path(run or HOLD_RUN) / 'trajectory.npz', allow_pickle=True)
    qf = np.asarray(z['final_qpos'], float)
    d = mj.MjData(m)
    d.qpos[:] = qf
    mj.mj_kinematics(m, d)
    Tw = np.eye(4); Tw[:3, :3] = d.xmat[m.body('right_wrist_yaw_link').id].reshape(3, 3)
    Tw[:3, 3] = d.xpos[m.body('right_wrist_yaw_link').id]
    Tp = np.eye(4); Tp[:3, :3] = d.xmat[m.body(BENCH_PART).id].reshape(3, 3)
    Tp[:3, 3] = d.xpos[m.body(BENCH_PART).id]
    return qf[:50].copy(), np.linalg.inv(Tw) @ Tp, Tw


def hold_truth(m, run=None):
    """Recorded hold end: truth wrist-to-part transform and the encoder posture. Used only to initialise the bench."""
    q, T, _ = hold_frames(m, run)
    return q, T


def tilt_base(base, dz_m, pitch_deg, roll_deg):
    """Base 7-vector with a height change and a world-frame tilt (ZYX, zero yaw) composed onto its attitude."""
    b = np.array(base, float)
    rot = Rotation.from_euler('ZYX', [0., float(pitch_deg), float(roll_deg)], degrees=True) \
        * Rotation.from_quat([b[4], b[5], b[6], b[3]])
    x, y, z, w = rot.as_quat()
    return np.array([b[0], b[1], b[2] + float(dz_m), w, x, y, z])


def base_pose_offset(ey, yaw_deg, dz_mm=0., pitch_deg=0., roll_deg=0., dr_m=0.):
    """Executed dock base with a docking error: ey (m, along bench y) and yaw (deg about z) from DOCK_BASE.
    dz_mm (height), pitch_deg and roll_deg (world-frame tilt, gravity-referenced): DEVELOPMENT planner-base tilt and height
    (zero by default, which reproduces the previous base exactly)."""
    b = np.array(DOCK_BASE, float)
    p = b[:3] + np.array([0., float(ey), float(dz_mm) * 1e-3])
    if dr_m:
        p[0] -= float(dr_m)      # range offset: the pelvis moves back by dr (range = -x of the base)
    from scipy.spatial.transform import Rotation as _R
    # same convention as the measured base (ZYX: yaw, pitch, roll) applied to the dock quaternion
    rot = _R.from_euler('ZYX', [float(yaw_deg), float(pitch_deg), float(roll_deg)], degrees=True) \
        * _R.from_quat([b[4], b[5], b[6], b[3]])
    x, y, z, w = rot.as_quat()
    return np.array([p[0], p[1], p[2], w, x, y, z])


def part_vertices(m):
    """Visual vertices of the part in its body frame (the free-joint frame), from the part_S15_skin mesh."""
    g = m.geom(BENCH_PART + '_skin').id
    mid = m.geom_dataid[g]
    adr, n = m.mesh_vertadr[mid], m.mesh_vertnum[mid]
    v = m.mesh_vert[adr:adr + n].astype(float)
    return v @ mj_quat_to_mat(m.geom_quat[g]).T + m.geom_pos[g]


def classify(m, g):
    name = m.body(m.geom_bodyid[g]).name
    if name == 'world':
        return 'floor'
    if name == BENCH_PART:
        return 'part'
    if name in RACK_BODIES:
        return 'rack'
    if name.startswith('right_hand_'):
        return 'hand'
    if name.startswith('part_S'):
        return 'other_part'
    return 'robot'


def _smooth(u):
    """The bench's time law (Bench.run): smoothstep."""
    return u * u * (3. - 2. * u)


def _inv_smooth(s):
    """Time fraction u in [0, 1] with _smooth(u) = s (closed form of the cubic; exact at 0 and 1)."""
    return float(0.5 - np.sin(np.arcsin(1. - 2. * float(np.clip(s, 0., 1.))) / 3.))


def _at_u(angles, ff, u):
    """Posture and feed-forward at time fraction u of a segment, by the same rule as Bench.run."""
    n = len(angles)
    if n == 1:
        return np.asarray(angles[0], float), np.asarray(ff[0], float)
    s = _smooth(u) * (n - 1)
    k = min(int(s), n - 2)
    w = s - k
    return angles[k] + w * (angles[k + 1] - angles[k]), ff[k] + w * (ff[k + 1] - ff[k])


def _sub_move(angles, ff, u1, u2, m):
    """m samples of the planned move between time fractions u1 and u2, placed on the bench's own smoothstep grid, so that
    the sub-move replays the planned path between those fractions."""
    qa, fa = [], []
    for i in range(m):
        q, f = _at_u(angles, ff, u1 + (u2 - u1) * _inv_smooth(i / (m - 1.)))
        qa.append(q)
        fa.append(f)
    return np.array(qa, float), np.array(fa, float)


def _rot_angle_deg(Ra, Rb):
    return float(np.degrees(np.arccos(np.clip((np.trace(Ra.T @ Rb) - 1.) / 2., -1., 1.))))


def raise_path_angles(bench, angles):
    """Net and path-integrated hand rotation (deg) at each motor-order sample, from the planner FK (evaluation only).
    net = angle from the first pose; path = sum of the sample-to-sample rotation angles."""
    R = [bench.wrist_fk(np.asarray(a, float))[1] for a in angles]
    net = np.array([_rot_angle_deg(R[0], Rk) for Rk in R])
    path = np.zeros(len(R))
    for k in range(1, len(R)):
        path[k] = path[k - 1] + _rot_angle_deg(R[k - 1], R[k])
    return net, path


def raise_path_record(bench, segs):
    """Record the planned raise trim's net (hold to align) and path-integrated rotation into RAISE_PATH (evaluation only)."""
    idx = [i for i, s in enumerate(segs) if s[0] == 'raise trim']
    if len(idx) != 1:
        return None
    _, sec, ang, _ = segs[idx[0]]
    net, path = raise_path_angles(bench, ang)
    RAISE_PATH.clear()
    RAISE_PATH.update(seconds=round(float(sec), 4), samples=len(ang), net_deg=round(float(net[-1]), 2),
                      path_deg=round(float(path[-1]), 2), net_max_deg=round(float(net.max()), 2))
    return RAISE_PATH


def static_hold_split(bench, segs, deg=STATIC_HOLD_DEG, hold_s=STATIC_HOLD_S):
    """DEVELOPMENT (NOTES 39ae amendment 4): split the raise trim at the first samples whose net hand rotation reaches each
    angle in deg, and insert a still hold (hold_s) at the start, at each split and at the align pose. Returns the new segment
    list; the record goes to STATIC_HOLD_PLAN."""
    idx = [i for i, s in enumerate(segs) if s[0] == 'raise trim']
    if len(idx) != 1:
        raise ValueError('static holds need exactly one raise trim segment')
    r = idx[0]
    _, sec, ang, ff = segs[r]
    ang, ff = np.asarray(ang, float), np.asarray(ff, float)
    n = len(ang)
    net, path = raise_path_angles(bench, ang)
    cuts = []
    for d in deg:
        hit = np.nonzero(net >= d)[0]
        if hit.size == 0:
            raise ValueError('the raise never reaches %g deg of net hand rotation' % d)
        cuts.append(int(hit[0]))
    bounds = [0] + cuts + [n - 1]
    if any(b <= a for a, b in zip(bounds, bounds[1:])) or cuts[0] <= 0:
        raise ValueError('static hold samples are not increasing: %s' % (bounds,))
    names = ['static hold start'] + ['static hold %d' % int(round(d)) for d in deg] + ['static hold align']
    out = []
    STATIC_HOLD_PLAN.clear()
    us =[_inv_smooth(k / (n - 1.)) for k in bounds]
    for j, k in enumerate(bounds):
        out.append((names[j], float(hold_s), np.tile(ang[k], (2, 1)), np.tile(ff[k], (2, 1))))
        STATIC_HOLD_PLAN.append(dict(name=names[j], sample=int(k), u=round(float(us[j]), 4),
                                     net_deg=round(float(net[k]), 2), path_deg=round(float(path[k]), 2)))
        if j < len(bounds) - 1:
            # oversampled 4x: the bench interpolates linearly between the samples, so the sub-move samples are kept dense
            qa, fa = _sub_move(ang, ff, us[j], us[j + 1], max(3, 4 * (bounds[j + 1] - k) + 1))
            out.append(('raise trim', float(sec) * (us[j + 1] - us[j]), qa, fa))
    return list(segs[:r]) + out + list(segs[r + 1:])


def pad_finger(oname):
    """Finger of a part contact from the other geom's name (pad_thumb, pad_index, pad_middle), else None."""
    s = str(oname or '')
    for fg in PAD_FINGERS:
        if ('pad_' + fg) in s:
            return fg
    return None


def contact_bin(oname, oclass):
    """DEVELOPMENT (NOTES 39ae amendment 5): summary bin of a part contact. The thumb has no named pad geom, so its contact
    arrives under the body name right_hand_thumb_2_link (the pad_thumb geom sits on that body); it goes to 'thumb'. The
    proximal thumb links (right_hand_thumb_0/1_link) go to 'thumb_link'. Index and middle pads are the named pad geoms
    (pad_index, pad_middle) and stay in 'index' and 'middle' only; the link contacts of those fingers (right_hand_index_*,
    right_hand_middle_*) are kept in 'index_link' and 'middle_link' so they cannot inflate the pad reading. Any other hand
    contact is 'other'. Returns None for a non-hand, non-pad contact."""
    s = str(oname or '')
    fg = pad_finger(s)
    if fg is not None:
        return fg
    if s == 'right_hand_thumb_2_link':
        return 'thumb'
    if s.startswith('right_hand_thumb_'):
        return 'thumb_link'
    for fg in ('index', 'middle'):
        if s.startswith('right_hand_%s_' % fg):
            return fg + '_link'
    if oclass == 'hand':
        return 'other'
    return None


def summarise_hold(rows, seconds, slip0, slip1, disp=None, p0=None):
    """DEVELOPMENT (NOTES 39ae amendment 4, evaluation only): per finger pad over the last STATIC_HOLD_SUMMARY_S of a still hold.
    rows: (t, pad_detail) per tick, pad_detail entries [geom, class, N, T, mu, pos, normal]. Per tick and finger: the total
    normal force of its pad contacts (N) and the largest T/N over its contacts.
    Slip (NOTES 39ae amendment 6): slip_run_ref_change_mm is the old difference of two distances from the RUN reference
    (slip1 - slip0, whole hold; not a displacement). The in-hand displacement fields use disp = [(t, xyz)] of the in-hand
    translation after each tick and p0 = the translation before the first tick (the hold's own start):
    slip_hold_disp_mm = |p(end) - p0|; slip_last1s_creep_mm = |p(end) - p(end - 1 s)|; slip_last1s_max_mm = max over the
    last 1 s of |p(t) - p(end - 1 s)|."""
    win = [(t, pads) for t, pads in rows if t >= float(seconds) - STATIC_HOLD_SUMMARY_S - 1e-9]
    out = dict(window_s=STATIC_HOLD_SUMMARY_S, ticks=len(win), slip_run_ref_change_mm=None,
               slip_hold_disp_mm=None, slip_last1s_creep_mm=None, slip_last1s_max_mm=None)
    if slip0 is not None and slip1 is not None:
        out['slip_run_ref_change_mm'] = round(float(slip1 - slip0), 2)
    if disp and p0 is not None:
        P = np.asarray([np.asarray(x, float) for _, x in disp], float)
        T = np.asarray([t for t, _ in disp], float)
        p_end = P[-1]
        ok = T >= float(seconds) - STATIC_HOLD_SUMMARY_S - 1e-9
        i1 = int(np.argmax(ok)) if ok.any() else len(T) - 1
        out['slip_hold_disp_mm'] = round(1e3 * float(np.linalg.norm(p_end - np.asarray(p0, float))), 3)
        out['slip_last1s_creep_mm'] = round(1e3 * float(np.linalg.norm(p_end - P[i1])), 3)
        out['slip_last1s_max_mm'] = round(1e3 * float(np.linalg.norm(P[i1:] - P[i1], axis=1).max()), 3)
    for fg in PAD_FINGERS + ('thumb_link', 'index_link', 'middle_link', 'other'):
        ns, ratios = [], []
        for _, pads in win:
            sel = [p for p in pads if contact_bin(p[0], p[1]) == fg]
            ns.append(sum(float(p[2]) for p in sel))
            ratios.append(max([float(p[3]) / float(p[2]) for p in sel if float(p[2]) > 1e-6] or [0.]))
        if not ns:
            continue
        ns, ratios = np.asarray(ns), np.asarray(ratios)
        out[fg] = dict(N_min=round(float(ns.min()), 3), N_mean=round(float(ns.mean()), 3), N_end=round(float(ns[-1]), 3),
                       TN_max=round(float(ratios.max()), 3), frac_ticks_N_below_0p5=round(float((ns < 0.5).mean()), 3))
    return out


def with_base_weld(xml):
    """DEVELOPMENT (NOTES 39ae amendment 6): add the inactive pelvis-to-world weld to a scene XML. Refused if the XML already has
    an equality block (the weld is then not added rather than merged)."""
    if '<equality' in xml:
        raise ValueError('scene already has an equality block; the diagnostic weld is not added')
    if xml.count('</mujoco>') != 1:
        raise ValueError('scene XML has no single </mujoco> close; the diagnostic weld is not added')
    weld = ('<equality><weld name="diag_base_weld" body1="pelvis" active="false" solref="%s" solimp="%s"/></equality>'
            % (DIAG_SOLREF, DIAG_SOLIMP))
    return xml.replace('</mujoco>', weld + '</mujoco>')


def _quat_angle_deg(qa_wxyz, qb_wxyz):
    """Rotation magnitude (deg) between two wxyz quaternions."""
    ra = Rotation.from_quat([qa_wxyz[1], qa_wxyz[2], qa_wxyz[3], qa_wxyz[0]])
    rb = Rotation.from_quat([qb_wxyz[1], qb_wxyz[2], qb_wxyz[3], qb_wxyz[0]])
    return float(np.degrees((ra.inv() * rb).magnitude()))


def wrist_reference_fields(P, qe, planned_arm, order, base_plan=None):
    """DEVELOPMENT (39ae amend. 7, evaluation only: nothing executed or planned depends on it).

    Wrist tracking at a stage end through the planner FK. qe: the executed full joint vector (sim base, sim arm).
    planned_arm: the planned arm and hand in motor order. P.base is the bench planner's base, which main() builds at the
    nominal base; it is not the base the executed plan was made from (the gate's measured base, base_plan).
    arm_mm, arm_rot_deg: executed minus planned arm joints at the same base (base-independent).
    world_mm: executed wrist minus the planned wrist at P.base (the nominal reference; kept for earlier notes).
    world_plan_mm: the same against base_plan, the base the executed plan was made from (the comparison that matters).
    base_term_mm: distance between the planned wrist at base_plan and at P.base (planned arm). Not additive with world_mm."""
    qe = np.asarray(qe, float)
    qp = qe.copy(); qp[:7] = P.base
    qp[7:50][order] = np.asarray(planned_arm, float)
    qa = qp.copy(); qa[7:50][order] = qe[7:50][order]
    (pp, Rp), (pa, Ra), (pn, _Rn) = P._fk(qp), P._fk(qa), P._fk(qe)
    out = dict(arm_mm=round(1e3 * float(np.linalg.norm(pa - pp)), 2),
               world_mm=round(1e3 * float(np.linalg.norm(pn - pp)), 2),
               arm_rot_deg=round(float(np.degrees(np.arccos(np.clip((np.trace(Ra.T @ Rp) - 1) / 2, -1, 1)))), 2))
    if base_plan is not None:
        qb = qp.copy(); qb[:7] = np.asarray(base_plan, float)
        pb = P._fk(qb)[0]
        out['world_plan_mm'] = round(1e3 * float(np.linalg.norm(pn - pb)), 2)
        out['base_term_mm'] = round(1e3 * float(np.linalg.norm(pb - pp)), 2)
    return out


class Bench:
    def __init__(self, planner, q_hold, T_truth, base=None):
        self.P = planner
        self.plan_base = None      # DEVELOPMENT (39ae amend. 7): base the executed plan was made from (set in segs_for)
        self.base = np.asarray(DOCK_BASE if base is None else base, float)   # executed dock base (docking error)
        xml = scene_for('S15', 'standard', True, ROOT)
        if RACK_NONCOLLIDE:
            xml = rack_exclude_xml(xml, model(xml))     # DIAGNOSTIC (amend. 4): robot and held-part pairs with the rack, this run only
        self.m = model(with_base_weld(xml) if DIAG_ON else xml)      # the weld exists only with --diag-rigid-base
        self.m.opt.impratio = 50.      # stick solver profile (engine solver='stick')
        self.d = mj.MjData(self.m)
        self.kp, self.kd, self.limit = planner.arm.kp, planner.arm.kd, planner.arm.limit
        self.corr_on = False
        # DEVELOPMENT, default off (TRIM_BENCH_PIN_BASE=1): labelled bench simplification. The pelvis (free joint) is held at
        # its reset pose every tick, with zero base velocity. It stands for a perfect stand; the legs still carry the load and
        # the arm, hand and part are not touched. The real stand's drift is not modelled here.
        self.pin_base = _os_bench.environ.get('TRIM_BENCH_PIN_BASE', '0') == '1'   # '1' = soft pelvis fixture
        self.pin_pose = None
        self.live_ref = False      # DEVELOPMENT (--sonic-ref live): SONIC arm/waist reference follows the commanded posture
        self.ref_planned = False   # DEVELOPMENT (NOTES 39bw, --base-comp-ref-planned): reference without the correction
        self.rehearsal = False     # DEVELOPMENT (NOTES 39by, --base-comp-rehearsal, default off)
        self.last_planned = None   # DEVELOPMENT diagnostic: commanded posture of the current tick (actuator order)
        self.stab_trace = []       # evaluator only: CoM and foot-contact support box every 0.1 s (truth)
        self.tilt_trace = None     # DEVELOPMENT: [t, stage, pitch, roll, yaw (IMU), odo x, odo y] rows (--tilt-trace)
        self.planted = None        # DEVELOPMENT (39bu): planted_base.PlantedBase, sensed encoders and IMU only
        self.guard_on = False      # DEVELOPMENT (NOTES 39bv amend. 2, --base-comp-guard): guard evaluation on in the hold
        self.base_comp = None      # DEVELOPMENT (--base-comp): base_comp.BaseComp; needs the stand's sensors (see run)
        self.comp_applied = 0.     # the offset actually added to the targets this tick (ramped), for the shift record
        self.comp_on, self.comp_t0, self.comp_off_t = False, None, None
        self.limp = False
        self.limp_seen = False
        self.shift = None           # stop replan: (dy, dyaw, pivot) applied to the wrist reference after the insert
        self.off = np.zeros(43)     # accumulated arm target offset (motor order), from the integral term
        self.order = np.array([self.m.jnt_qposadr[self.m.actuator_trnid[a, 0]] - 7 for a in range(self.m.nu)])
        if not np.array_equal(self.order, planner.arm.order):
            raise RuntimeError('actuator order differs from the planner model')
        self._left_init()           # DEVELOPMENT (REPLAN_NOTES item A): left-arm indices and body classes (no physics effect)
        self.settle_rec = None      # DEVELOPMENT (REPLAN_NOTES item B): record of the settle replan, set by make_settle_replan
        self.raise_pose0 = None     # DEVELOPMENT (REPLAN_NOTES item B): planted pose at the first tick of 'raise trim'
        self.q_hold, self.T_truth = q_hold, T_truth
        self.verts = part_vertices(self.m)
        self.part_adr = self.m.jnt_qposadr[self.m.joint(BENCH_PART + '_free').id]
        self.log = []
        self.warn0 = 0
        self.ref = None
        self.hp_flag = []           # per tick: 1 when a part-hand contact exists (trace only)
        self.hp_evid = []          # DEVELOPMENT (NOTES 39bj): per tick (t, stage, part-hand flag, part-rack flag) for the part-loss record
        self.hp_force = None        # per tick: [body, Fx, Fy, Fz] of hand-on-part force (N), trace only; None = off
        self.pad_log = None         # DEVELOPMENT (--pad-log, NOTES 39ae amendment 3): per tick, every contact with the part (evaluation only); None = off
        self.rack_log = None        # per tick (evaluation only): part-rack contacts, hand pose, arm error; None = off
        self.stand = None           # DEVELOPMENT (--stand): SONIC leg controller (insert_stand.StandLegs), None = legs on the PD hold
        self.warm = None            # DEVELOPMENT (--stand, warm start): dict(base=7-vector, joint_qpos=43) settled loaded stance
        self.grip_off = None        # DEVELOPMENT (--milestone): 7-vector finger command offset (grip_command_weight), None = off
        self.comp_stages = BASE_COMP_STAGES   # base-comp stages (run_variant widens them for --milestone)
        self.diag = None            # DEVELOPMENT (39ae amend. 6, --diag-rigid-base): instrument state; None = off
        self.loss_mon = None        # DEVELOPMENT (--standoff-raise): part_loss.LiveLossMonitor, None = off
        self.standoff = None        # DEVELOPMENT (--standoff-raise): record dict (evaluation and abort state), None = off
        self.standoff_log = None    # DEVELOPMENT (--standoff-raise): per-10 ms evaluation rows, None = off
        self.standoff_abort = None  # DEVELOPMENT (--standoff-raise): first abort (monitor or stage), None = none
        self.servo = None           # DEVELOPMENT (--stand-servo, NOTES 39bo): dict(kind, source) for the closed-loop step, None = off
        self.char = None            # DEVELOPMENT (--char-cmd, NOTES 39bq): dict(name, at) for the characterisation command, None = off
        self.geom_pairs = None      # DEVELOPMENT (--standoff-raise): (part geom ids, rack geom ids) for the minimum distance

    def diag_engage(self, target7):
        """DEVELOPMENT (39ae amend. 6): diagnostic instrument, not a result, not policy. Engage the pelvis weld at the current pelvis
        pose (no snap); the target ramps to target7 ([x, y, z, qw, qx, qy, qz]) over DIAG_RAMP_S. Evaluation only."""
        eq = self.m.eq('diag_base_weld').id
        p_now = self.d.qpos[:7].copy()
        tgt = np.asarray(target7, float)
        self.diag = dict(eq=eq, p_start=p_now, target=tgt, t0=float(self.d.time), series=[], stage={},
                         jump_mm=round(1e3 * float(np.linalg.norm(p_now[:3] - tgt[:3])), 3),
                         jump_deg=round(_quat_angle_deg(p_now[3:7], tgt[3:7]), 3), recapture_t=None, label=DIAG_LABEL)
        self.d.eq_active[eq] = 1
        self._diag_set_pose(self._diag_pose(0.))
        global DIAG_LAST
        DIAG_LAST = self.diag          # read by main for the result (evaluation only)

    def _diag_pose(self, u):
        """Pelvis pose u of the way from the engagement pose to the target (position lerp, rotation slerp; wxyz)."""
        ps, pt = self.diag['p_start'], self.diag['target']
        R0 = Rotation.from_quat([ps[4], ps[5], ps[6], ps[3]])
        R1 = Rotation.from_quat([pt[4], pt[5], pt[6], pt[3]])
        R = R0 * Rotation.from_rotvec(float(u) * (R0.inv() * R1).as_rotvec())
        qx = R.as_quat()
        return np.r_[(1 - u) * ps[:3] + u * pt[:3], qx[3], qx[0], qx[1], qx[2]]

    def _diag_set_pose(self, pose7):
        """Write the weld's relative pose: the world relative to the pelvis (relpos = -R^T p, relquat = conj(q))."""
        q = np.asarray(pose7[3:7], float)
        q = q / np.linalg.norm(q)
        Rm = Rotation.from_quat([q[1], q[2], q[3], q[0]]).as_matrix()
        eq = self.diag['eq']
        self.m.eq_data[eq, 3:6] = -Rm.T @ np.asarray(pose7[:3], float)
        self.m.eq_data[eq, 6:10] = [q[0], -q[1], -q[2], -q[3]]

    def _diag_ramp(self):
        u = min(1., (float(self.d.time) - self.diag['t0']) / DIAG_RAMP_S)
        self._diag_set_pose(self._diag_pose(u))

    def _diag_tick(self, name):
        """Pelvis error against the plan pose after each tick (evaluation only): per-stage maxima and a 10-tick series."""
        d, tgt = self.d, self.diag['target']
        e_mm = 1e3 * float(np.linalg.norm(d.qpos[:3] - tgt[:3]))
        e_deg = _quat_angle_deg(d.qpos[3:7], tgt[3:7])
        st = self.diag['stage'].setdefault(name, dict(max_pos_mm=0., max_ang_deg=0., ticks=0))
        st['ticks'] += 1
        st['max_pos_mm'] = round(max(st['max_pos_mm'], e_mm), 4)
        st['max_ang_deg'] = round(max(st['max_ang_deg'], e_deg), 4)
        if st['ticks'] % 10 == 1:
            self.diag['series'].append([round(float(d.time), 3), name, round(e_mm, 4), round(e_deg, 4)])

    def reset(self):
        d, m = self.d, self.m
        mj.mj_resetData(m, d)
        d.qpos[:7] = self.base
        d.qpos[7:50] = self.q_hold[7:50]
        if self.warm is not None:
            # Warm start: the executed base (docking error kept) tilted to the recorded settled pitch and roll, the recorded
            # height change, and the 12 leg joints from a settled loaded stand. The waist and arms stay on the hold posture
            # (the part is held through the waist, so a waist change would move the part).
            d.qpos[:7] = tilt_base(self.base, self.warm['dz_m'], self.warm['pitch_deg'], self.warm['roll_deg'])
            for a in range(12):
                j = int(self.order[a])
                d.qpos[7 + j] = self.warm['joint_qpos'][j]
        mj.mj_kinematics(m, d)
        self.pin_pose = d.qpos[:7].copy()
        wrist = np.eye(4)
        wrist[:3, :3] = d.xmat[m.body('right_wrist_yaw_link').id].reshape(3, 3)
        wrist[:3, 3] = d.xpos[m.body('right_wrist_yaw_link').id]
        T = wrist @ self.T_truth
        a = self.part_adr
        d.qpos[a:a + 3] = T[:3, 3]
        d.qpos[a + 3:a + 7] = _quat_wxyz(T[:3, :3])
        if START_STATE is not None:
            # DEVELOPMENT (--start-state): the engine state at the start (base, joints and part); it overrides the warm legs
            d.qpos[:] = START_STATE
            d.qvel[:] = 0.
            if self.warm is not None:
                # the stand legs are the warm settled stand (the engine's walking-phase legs fall at once without a stand)
                for a_ in range(12):
                    j_ = int(self.order[a_])
                    d.qpos[7 + j_] = self.warm['joint_qpos'][j_]
        mj.mj_forward(m, d)
        self.warn0 = int(sum(d.warning[i].number for i in range(len(d.warning))))

    def hand_part_force(self):
        """Hand-on-part contact force (N, world frame, acting on the part), summed per hand body.
        MuJoCo: the contact normal points geom1 -> geom2 and the contact-frame force acts on geom2. Evaluation only."""
        d, m = self.d, self.m
        out = {}
        f6 = np.zeros(6)
        for i in range(d.ncon):
            c = d.contact[i]
            if c.dist > 0:
                continue
            k1, k2 = classify(m, c.geom1), classify(m, c.geom2)
            if {k1, k2} != {'part', 'hand'}:
                continue
            mj.mj_contactForce(m, d, i, f6)
            fw = np.asarray(c.frame, float).reshape(3, 3).T @ f6[:3]
            pf = fw if k2 == 'part' else -fw
            hg = c.geom2 if k2 == 'hand' else c.geom1
            body = m.body(m.geom_bodyid[hg]).name
            out[body] = out.get(body, np.zeros(3)) + pf
        return [[b] + np.round(v, 4).tolist() for b, v in out.items()]

    def pad_detail(self):
        """DEVELOPMENT (NOTES 39ae amendment 3), evaluation only: every active contact with the part this tick.
        Per contact: [geom name, class of the other geom, normal force (N, contact frame f6[0]), tangential force (N, hypot of
        f6[1], f6[2]), contact friction mu (c.friction[0]), contact position in the part frame (m), contact normal (world)].
        The normal is the contact-frame x axis, flipped so that it points into the part."""
        d, m = self.d, self.m
        bid = m.body(BENCH_PART).id
        xp, xm = d.xpos[bid], d.xmat[bid].reshape(3, 3)
        out = []
        f6 = np.zeros(6)
        for i in range(d.ncon):
            c = d.contact[i]
            if c.dist > 0:
                continue
            k1, k2 = classify(m, c.geom1), classify(m, c.geom2)
            if 'part' not in (k1, k2):
                continue
            mj.mj_contactForce(m, d, i, f6)
            other = c.geom2 if k1 == 'part' else c.geom1
            oname = m.geom(other).name or m.body(m.geom_bodyid[other]).name
            oclass = classify(m, other)
            nrm = np.asarray(c.frame, float).reshape(3, 3)[0]
            nrm = nrm if k2 == 'part' else -nrm      # normal into the part (force direction on it)
            pos_p = xm.T @ (np.asarray(c.pos, float) - xp)
            out.append([oname, oclass, round(abs(float(f6[0])), 4), round(float(np.hypot(f6[1], f6[2])), 4),
                        round(float(c.friction[0]), 4), np.round(pos_p, 5).tolist(), np.round(nrm, 5).tolist()])
        return out

    def grip_effort(self, target):
        sensed = self.d.qpos[7:50][self.order]
        err = np.abs(sensed - target)
        eff = np.minimum(err[-7:] * self.kp[-7:], self.limit[-7:])
        return float(min(eff[:3].max(), eff[3:].max()))

    def contacts(self):
        """Contact pairs that involve the part, the hand or the robot with the rack (dist <= 0)."""
        out = dict(part_rack=0, hand_rack=0, part_robot=0, part_other=0, robot_rack=0, part_hand=0, pairs=set())
        for c in self.d.contact:
            if c.dist > 0:
                continue
            k1, k2 = classify(self.m, c.geom1), classify(self.m, c.geom2)
            kinds = {k1, k2}
            if kinds == {'part', 'hand'}:
                out['part_hand'] += 1
            if kinds == {'part', 'rack'}:
                out['part_rack'] += 1
            elif kinds == {'hand', 'rack'}:
                out['hand_rack'] += 1
            elif kinds == {'part', 'hand'} or ('part' in kinds and 'robot' in kinds):
                out['part_robot'] += 1      # hand and robot contact with the part both count as touching
            elif 'part' in kinds and 'other_part' in kinds:
                out['part_other'] += 1
            elif 'robot' in kinds and 'rack' in kinds:
                out['robot_rack'] += 1
            else:
                continue
            out['pairs'].add(tuple(sorted([self.name(c.geom1), self.name(c.geom2)])))
        return out

    def hand_rack_force(self):
        """DEVELOPMENT (TRIM_BENCH_CONTACT_FORCE, evaluation only; never read by the policy or the detector): largest normal
        contact force (N) per hand body against the rack at the current tick, from the contacts of the last mj_step."""
        out = {}
        f6 = np.zeros(6)
        for i, c in enumerate(self.d.contact):
            if c.dist > 0:
                continue
            k1, k2 = classify(self.m, c.geom1), classify(self.m, c.geom2)
            if {k1, k2} != {'hand', 'rack'}:
                continue
            mj.mj_contactForce(self.m, self.d, i, f6)
            hg = c.geom1 if k1 == 'hand' else c.geom2
            body = self.m.body(self.m.geom_bodyid[hg]).name
            out[body] = max(out.get(body, 0.), round(abs(float(f6[0])), 3))
        return out

    def part_rack_force(self):
        """DEVELOPMENT (TRIM_BENCH_CONTACT_FORCE, evaluation only): the total part-on-rack contact force acting on the part
        (world frame, N, sum over contacts) and its normal-force magnitude. Never read by the policy or the detector."""
        f6 = np.zeros(6)
        total = np.zeros(3)
        normal = 0.
        for i, c in enumerate(self.d.contact):
            if c.dist > 0:
                continue
            k1, k2 = classify(self.m, c.geom1), classify(self.m, c.geom2)
            if {k1, k2} != {'part', 'rack'}:
                continue
            mj.mj_contactForce(self.m, self.d, i, f6)
            fw = np.asarray(c.frame, float).reshape(3, 3).T @ f6[:3]
            pf = fw if k2 == 'part' else -fw
            total += pf
            normal += abs(float(f6[0]))
        return [round(float(v), 3) for v in total] + [round(normal, 3)]

    def rack_tick(self, name, err_arm, effort_arm, err_torso=0., err_legs=0.):
        """Evaluation-only record of this tick: part-rack contact pairs (names, world and part-frame position, normal force),
        the right wrist pose, the arm tracking error (planned command minus sensed, max over the 7 arm joints) and the
        arm actuator force. Never read by the policy."""
        d, m = self.d, self.m
        pa = self.part_adr
        quat = d.qpos[pa + 3:pa + 7].copy()
        Rp = np.zeros(9); mj.mju_quat2Mat(Rp, quat); Rp = Rp.reshape(3, 3)
        origin = d.qpos[pa:pa + 3].copy()
        cons = []
        f6 = np.zeros(6)
        for i in range(d.ncon):
            c = d.contact[i]
            if c.dist > 0:
                continue
            k1, k2 = classify(m, c.geom1), classify(m, c.geom2)
            if {k1, k2} != {'part', 'rack'}:
                continue
            mj.mj_contactForce(m, d, i, f6)
            cons.append(dict(geoms=[self.name(c.geom1), self.name(c.geom2)],
                             body_part_side=BENCH_PART,
                             pos_mm=np.round(1e3 * np.asarray(c.pos, float), 2).tolist(),
                             pos_part_frame_mm=np.round(1e3 * (Rp.T @ (np.asarray(c.pos, float) - origin)), 2).tolist(),
                             dist_mm=round(1e3 * float(c.dist), 3),
                             normal_force_N=round(float(f6[0]), 3)))
        # evaluation only: hand-to-rack contacts this tick (body names, distance), for the first-contact analysis
        hand_cons = []
        for i in range(d.ncon):
            c = d.contact[i]
            if c.dist > 0:
                continue
            k1, k2 = classify(m, c.geom1), classify(m, c.geom2)
            if {k1, k2} == {'hand', 'rack'} or {k1, k2} == {'robot', 'rack'}:
                hand_cons.append([m.body(m.geom_bodyid[c.geom1]).name, m.body(m.geom_bodyid[c.geom2]).name,
                                  round(1e3 * float(c.dist), 3)])
        hand = self.P.arm.hand
        return dict(t=round(float(d.time), 4), stage=name, hand_pos_mm=np.round(1e3 * d.xpos[hand], 2).tolist(),
                    hand_rack_cons=hand_cons, part_quat=np.round(quat, 5).tolist(),
                    hand_quat=np.round(d.xquat[hand], 5).tolist(), part_pos_mm=np.round(1e3 * origin, 2).tolist(),
                    err_arm_max_rad=round(float(err_arm), 5), arm_force_max_N=round(float(effort_arm), 3),
                    err_torso_max_rad=round(float(err_torso), 5), err_legs_max_rad=round(float(err_legs), 5),
                    pelvis_pos_mm=np.round(1e3 * d.xpos[self.m.body('pelvis').id], 2).tolist(),
                    pelvis_rpy_deg=np.round(Rotation.from_matrix(d.xmat[self.m.body('pelvis').id].reshape(3, 3)).as_euler('xyz', degrees=True), 3).tolist(),
                    pelvis_gyro=np.round(d.sensordata[self.m.sensor('imu-pelvis-angular-velocity').adr[0]:][:3], 4).tolist(),
                    pelvis_acc=np.round(d.sensordata[self.m.sensor('imu-pelvis-linear-acceleration').adr[0]:][:3], 3).tolist(),
                    torso_qpos=np.round(d.qpos[19:22], 4).tolist(),
                    part_rack=cons)

    def stop_replan(self, bench_q, T_est):
        """At the stop: re-measure the in-hand pose (stand-in, T_est) and set the wrist reference shift so the part
        origin goes to the slot line (y = y_c + COM offset) with yaw 0. Planner-side inputs: T_est, the nominal line."""
        p_w, R_w = self.wrist_fk(bench_q)
        Tw = np.eye(4); Tw[:3, :3], Tw[:3, 3] = R_w, p_w
        Tp = Tw @ T_est
        o = Tp[:3, 3]
        line_y = self.P.y_c + float(self.P.com[2])
        R_part = Tp[:3, :3]
        yaw = np.arctan2(R_part[1, 0], R_part[0, 0]) - np.arctan2(REF_ROT[1, 0], REF_ROT[0, 0])
        self.shift = (line_y - o[1], -yaw, o)
        return dict(origin_meas=np.round(o, 4).tolist(), dy_mm=round(1e3 * (line_y - o[1]), 2),
                    yaw_deg=round(float(np.degrees(-yaw)), 3))

    def in_hand_slip(self):
        """Part slip relative to the wrist (truth, evaluator only): mm vs the first in-hand pose of the run."""
        rel = self.in_hand()
        if self.ref is None:
            self.ref = rel
        return 1e3 * np.linalg.norm(rel[:3, 3] - self.ref[:3, 3])

    def in_hand(self):
        """Part pose in the wrist frame from the bench state (evaluator-side diagnostic only)."""
        m, d = self.m, self.d
        w = m.body('right_wrist_yaw_link').id
        b = m.body(BENCH_PART).id
        Tw = np.eye(4); Tw[:3, :3] = d.xmat[w].reshape(3, 3); Tw[:3, 3] = d.xpos[w]
        Tp = np.eye(4); Tp[:3, :3] = d.xmat[b].reshape(3, 3); Tp[:3, 3] = d.xpos[b]
        return np.linalg.inv(Tw) @ Tp

    def name(self, g):
        return self.m.geom(g).name or self.m.body(self.m.geom_bodyid[g]).name

    def _pelvis_fixture(self, d):
        """DEVELOPMENT (TRIM_BENCH_PIN_BASE): labelled bench stand stand-in. A spring-damper fixture on the pelvis body only
        (external wrench via xfrc_applied, no state is written), holding its reset pose. The legs, waist and arm are not
        touched. (An earlier per-tick teleport of the base, removed, broke the arm tracking by about 1 rad.)"""
        bid = self.m.body('pelvis').id
        M = float(self.m.body_subtreemass[bid])
        I = float(np.mean(self.m.body_inertia[bid]))
        kp_p, kp_r = 2e4, 2e3
        kd_p, kd_r = 2 * .7 * np.sqrt(kp_p * M), 2 * .7 * np.sqrt(kp_r * I)
        R_cur = d.xmat[bid].reshape(3, 3)
        R_pin = Rotation.from_quat([self.pin_pose[4], self.pin_pose[5], self.pin_pose[6], self.pin_pose[3]]).as_matrix()
        err_p = self.pin_pose[:3] - d.xpos[bid]
        vel_p = d.cvel[bid][3:6]                                   # world-aligned linear velocity of the body
        rv = Rotation.from_matrix(R_pin @ R_cur.T).as_rotvec()     # world-frame rotation error
        w = R_cur @ d.qvel[3:6]                                    # world angular velocity
        d.xfrc_applied[bid, :3] = kp_p * err_p - kd_p * vel_p
        d.xfrc_applied[bid, 3:6] = kp_r * rv - kd_r * w

    def _q_motor(self, motor_angles):
        """Full qpos (first 50) with the bench's current base and the given motor-order posture (planner model)."""
        q = self.d.qpos[:50].copy()
        q[7:50][self.order] = motor_angles
        return q

    def wrist_fk(self, motor_angles):
        """Planner FK of the hand body (same as the planned wrist) for a motor-order arm posture."""
        q = self.d.qpos[:50].copy()
        q[7:50][self.order] = motor_angles
        return self.P._fk(q)

    def correct(self, target, sensed, rec):
        """Closed-loop wrist correction on the arm target: damped least squares on the planned-vs-measured wrist
        pose, integrated into self.off. Encoders and design FK only (no truth)."""
        p_s, R_s = self.wrist_fk(sensed)
        p_t, R_t = self.wrist_fk(target)
        if self.shift is not None:      # the reference wrist pose moves so the part origin lands on the slot line
            dy, dyaw, pivot = self.shift
            Rz = Rotation.from_euler('z', dyaw).as_matrix()
            p_t = pivot + Rz @ (p_t - pivot) + np.array([0., dy, 0.])
            R_t = Rz @ R_t
        e_p = p_t - p_s
        e_r = Rotation.from_matrix(R_t @ R_s.T).as_rotvec()
        e = np.concatenate([e_p, e_r])
        J = np.zeros((6, 7))
        for j, k in enumerate(range(29, 36)):
            dq = np.zeros(43); dq[k] = 1e-4
            p2, R2 = self.wrist_fk(sensed + dq)
            J[:3, j] = (p2 - p_s) / 1e-4
            J[3:, j] = Rotation.from_matrix(R2 @ R_s.T).as_rotvec() / 1e-4
        step = J.T @ np.linalg.solve(J @ J.T + CORR_LAMBDA ** 2 * np.eye(6), e)
        if CORR_MODE == 'pi':      # integral: accumulates the error (windup under motion lag; kept as an option)
            new = self.off[29:36] + CORR_KI * step
        else:                      # 'p': the offset follows the current error, rate-limited per update
            new = CORR_KP * step
        change = np.clip(new - self.off[29:36], -CORR_STEP_RAD, CORR_STEP_RAD)
        self.off[29:36] = np.clip(self.off[29:36] + change, -CORR_LIMIT_RAD, CORR_LIMIT_RAD)
        rec.setdefault('drift', []).append(dict(wrist_mm=round(1e3 * float(np.linalg.norm(e_p)), 2),
                                             wrist_deg=round(float(np.degrees(np.linalg.norm(e_r))), 3),
                                             off_max_rad=round(float(np.abs(self.off).max()), 4)))

    def push_state(self, t):
        """Evaluator-only trace of the part during the push (truth): trailing-end x, lean roll, yaw, y-span, and the
        largest x of any vertex under the floor top (an obstacle at the mouth edge shows here)."""
        a = self.part_adr
        R = mj_quat_to_mat(self.d.qpos[a + 3:a + 7])
        W = self.verts @ R.T + self.d.qpos[a:a + 3]
        euler = Rotation.from_matrix(R @ REF_ROT.T).as_euler('xyz', degrees=True)
        below = W[W[:, 2] < self.P.floor_z - 1e-3]
        return dict(t=t, x_end_mm=round(1e3 * float(W[:, 0].min()), 2), roll_deg=round(float(euler[0]), 2),
                    yaw_deg=round(float(euler[2]), 2), y_span_mm=round(1e3 * float(np.ptp(W[:, 1])), 2),
                    below_n=int(len(below)),
                    below_x_max_mm=None if not len(below) else round(1e3 * float(below[:, 0].max()), 2),
                    z_min_over_floor_mm=round(1e3 * float(W[:, 2].min() - self.P.floor_z), 2))

    def measured_part(self, err_mm):
        """Stand-in for the post-release part estimate: the bench truth pose plus err_mm (world frame, mm). The planner
        receives only this pose. Labelled in the output."""
        a = self.part_adr
        T = np.eye(4)
        T[:3, :3] = mj_quat_to_mat(self.d.qpos[a + 3:a + 7])
        T[:3, 3] = self.d.qpos[a:a + 3] + np.asarray(err_mm, float) * 1e-3
        return T

    def stab_row(self, name):
        """Evaluator only (truth): robot CoM (xy, pelvis subtree) and the box of all contacts on the ankle roll links (xy, any contact, not only the floor)."""
        d, m = self.d, self.m
        com = np.asarray(d.subtree_com[1], float)     # pelvis subtree: the robot (the world and rack bodies excluded, the part is a free body)
        feet = []
        per_foot = {'L': [], 'R': []}     # DEVELOPMENT (NOTES 39bj): contact points per ankle-roll side, world mm, for step versus roll
        for i in range(d.ncon):
            c = d.contact[i]
            b1 = m.body(m.geom_bodyid[c.geom1]).name
            b2 = m.body(m.geom_bodyid[c.geom2]).name
            if 'ankle_roll' in b1 or 'ankle_roll' in b2:
                feet.append(np.asarray(c.pos, float)[:2])
                for body, side in ((b1, 'L' if 'left' in b1 else ('R' if 'right' in b1 else None)),
                                    (b2, 'L' if 'left' in b2 else ('R' if 'right' in b2 else None))):
                    if 'ankle_roll' in body and side is not None:     # the foot's own ankle-roll body decides its side
                        per_foot[side].append([round(1e3 * float(v), 2) for v in c.pos])
        box = None
        if feet:
            f = np.asarray(feet)
            box = [round(float(v), 4) for v in (f[:, 0].min(), f[:, 0].max(), f[:, 1].min(), f[:, 1].max())]
        # Evaluator only: planned versus executed. The planned wrist is FK of the commanded posture (planned, actuator order)
        # at the current base; the planned part is that wrist @ the planner's wrist-to-part transform (truth at hold).
        wrist_id = m.body('right_wrist_yaw_link').id
        tw = np.eye(4); tw[:3, :3] = d.xmat[wrist_id].reshape(3, 3); tw[:3, 3] = d.xpos[wrist_id]
        tp = np.eye(4); tp[:3, :3] = d.xmat[m.body(BENCH_PART).id].reshape(3, 3); tp[:3, 3] = d.xpos[m.body(BENCH_PART).id]
        scratch = mj.MjData(m)
        scratch.qpos[:] = d.qpos
        if self.last_planned is not None:
            scratch.qpos[7 + np.asarray(self.order, int)] = self.last_planned
        mj.mj_kinematics(m, scratch)
        twp = np.eye(4); twp[:3, :3] = scratch.xmat[wrist_id].reshape(3, 3); twp[:3, 3] = scratch.xpos[wrist_id]
        planned_part = twp @ self.T_truth
        dw = (tw[:3, 3] - twp[:3, 3]) * 1e3
        dp = (tp[:3, 3] - planned_part[:3, 3]) * 1e3
        # part orientation against gravity: tilt of the part's z axis from vertical, planned (commanded posture) and actual
        tilt_plan = float(np.degrees(np.arccos(np.clip(planned_part[2, 2], -1, 1))))
        tilt_act = float(np.degrees(np.arccos(np.clip(tp[2, 2], -1, 1))))
        return [round(float(d.time), 3), name, round(float(com[0]), 4), round(float(com[1]), 4), len(feet), box,
                [round(float(v), 2) for v in dw], [round(float(v), 2) for v in dp], round(tilt_plan, 2), round(tilt_act, 2),
                per_foot]

    def _standoff_tick(self, name, target_cmd, sensed):
        """DEVELOPMENT (--standoff-raise), evaluation and policy-side log every STANDOFF_LOG_TICKS ticks: joints (sensed and
        commanded, legs included), the SONIC leg targets and the leg torques, per-foot ankle contacts (world mm), the
        policy-side leg odometry and IMU attitude, the truth base and part, and the minimum part-rack distance (truth)."""
        d, m = self.d, self.m
        rec = dict(t=round(float(d.time), 4), stage=name, q=np.round(np.asarray(sensed, float), 5).tolist(),
                   tq=np.round(np.asarray(target_cmd, float), 5).tolist(),
                   base=np.round(d.qpos[:7], 5).tolist(),
                   part=np.round(d.qpos[self.part_adr:self.part_adr + 7], 5).tolist())
        feet = {'L': [], 'R': []}
        for i in range(d.ncon):
            c = d.contact[i]
            b1, b2 = m.body(m.geom_bodyid[c.geom1]).name, m.body(m.geom_bodyid[c.geom2]).name
            for body in (b1, b2):
                if 'ankle_roll' in body:
                    side = 'L' if 'left' in body else ('R' if 'right' in body else None)
                    if side is not None:
                        feet[side].append([round(1e3 * float(v), 2) for v in c.pos] + [round(1e3 * float(c.dist), 3)])
        rec['feet'] = feet
        if self.geom_pairs is not None:
            pg, rg = self.geom_pairs
            dmin = min((float(mj.mj_geomDistance(m, d, g1, g2, STANDOFF_DIST_MAX_M, np.zeros(6))) for g1 in pg for g2 in rg),
                       default=STANDOFF_DIST_MAX_M)
            rec['dmin_part_rack_mm'] = round(1e3 * dmin, 2)
            st = self.standoff
            if 1e3 * dmin < st['dmin_part_rack_mm']['mm']:
                st['dmin_part_rack_mm'] = dict(mm=round(1e3 * dmin, 3), t=round(float(d.time), 4), stage=name)
        if self.stand is not None:
            legs = self.stand
            sk = legs.nav.skill
            rec['leg_tq_sonic'] = np.round(np.asarray(sk.job.targetq, float)[legs.ids], 5).tolist()
            rec['odo'] = [round(float(sk.p[0]), 5), round(float(sk.p[1]), 5), round(float(sk.yaw_u), 5),
                          round(float(sk.height), 5), None if sk.stance is None else int(sk.stance)]
            rec['imu_q'] = np.round(np.asarray(legs.imu, float), 6).tolist()
            rec['nav_stage'] = str(legs.nav.stage)
            rec['skill_mode'] = str(sk.mode)
            rec['legs_hold'] = legs.hold_tq is not None
        self.standoff_log.append(rec)

    def walk_in(self, distance, angles, ff, times, poses):
        """DEVELOPMENT (--standoff-raise, NOTES 39bl): step in by `distance` (m) with the part held. The navigation skill walks
        the nominal distance plus the walk_to stop margin (the stop rule is the skill's own); the arms and fingers hold the last
        raised posture on the bench PD law, as the raise did; the legs are the stand's. Ends on the skill's own result ('done');
        on a failed or timed-out walk, or a monitor abort, the legs switch to the static hold (stop-and-hold)."""
        legs = self.stand
        rec = self.standoff
        if legs is None:
            raise RuntimeError('walk_in needs the stand (--stand gate)')
        sk = legs.nav.skill
        hold_a = np.repeat(np.asarray([angles[-1]], float), 2, 0)
        hold_f = np.repeat(np.asarray([ff[-1]], float), 2, 0)
        t0 = float(self.d.time)
        base0 = self.d.qpos[:7].copy()
        odo0 = np.asarray(sk.p, float).copy()
        yaw0 = float(getattr(legs, 'yaw_start', sk.yaw_u))   # heading the stand started with (policy-side), not the raise's yaw
        w = dict(t0=round(t0, 4), nominal_m=float(distance), command_m=float(distance + STANDOFF_WALK_STOP_M),
                 heading_rad=round(yaw0, 5), speed_m_s=STANDOFF_WALK_SPEED,
                 base_start=np.round(base0, 5).tolist(), odo_start=np.round(odo0, 5).tolist())
        rec['walk'] = w
        if self.standoff_abort is not None or legs.abort is not None:
            w.update(status='not started (abort before the step)', stop='zero twist, legs keep the stand')
            _stop_skill(sk)
            return
        # heading-held forward walk of the mission skill (yaw correction to the heading at the step start, policy-side IMU)
        sk.walk_hold(distance + STANDOFF_WALK_STOP_M, yaw0, speed=STANDOFF_WALK_SPEED)
        status = 'walking'
        while True:
            if self.standoff_abort is not None:
                status = 'monitor abort'
                break
            if sk.mode == 'failed' or legs.nav.stage != 'stand_test' or legs.abort is not None:
                status = 'failed'
                break
            if sk.mode == 'done':
                status = 'done'
                break
            if float(self.d.time) - t0 > STANDOFF_WALK_TIMEOUT_S:
                status = 'timeout'
                break
            self.run('step-in', STANDOFF_CHUNK_S, hold_a, hold_f, times, poses)
        mode_end = str(sk.mode)                  # captured before any stop (the stop sets 'done')
        if status != 'done':
            _stop_skill(sk)                      # stop: zero twist; the legs keep balancing on the SONIC stand (no static hold)
        w.update(stop=('zero twist, legs keep the stand' if status != 'done' else None), status=status, t1=round(float(self.d.time), 4), skill_mode=mode_end,
                 skill_result=None if sk.result is None else {k: (float(v) if isinstance(v, (int, float, np.floating)) else v)
                                                              for k, v in sk.result.items()},
                 nav_abort=legs.abort, base_end=np.round(self.d.qpos[:7], 5).tolist(),
                 odo_end=np.round(np.asarray(sk.p, float), 5).tolist(),
                 odo_disp_m=np.round(np.asarray(sk.p, float) - odo0, 5).tolist(),
                 truth_disp_m=np.round(self.d.qpos[:2] - base0[:2], 5).tolist())

    def char_in(self, angles, ff, times, poses):
        """DEVELOPMENT (--char-cmd, NOTES 39bq): run one characterisation command (CHAR_COMMANDS) on the stand. Steps run in
        order; each is one navigation primitive or timed twist, followed by the skill's own settle. The arms and fingers hold
        the last raised sample (the step-in convention). Truth fields are labels only; no step reads them."""
        legs = self.stand
        rec = self.standoff
        if legs is None:
            raise RuntimeError('char_in needs the stand (--stand gate)')
        name = self.char['name']
        setup_kind = 'backh' if self.char.get('setup') == 'held' else 'back'
        setup = [(setup_kind, CHAR_SETUP_BACK_M)] if self.char['at'] == 'raise' else []   # labelled set-up, not a characterised command
        spec = setup + CHAR_COMMANDS[name]
        sk = legs.nav.skill
        hold_a = np.repeat(np.asarray([angles[-1]], float), 2, 0)
        hold_f = np.repeat(np.asarray([ff[-1]], float), 2, 0)
        yaw0 = float(sk.yaw_u)                              # heading at the command start (odometry frame, policy side)
        t0 = float(self.d.time)
        w = dict(t0=round(t0, 4), mode='char', command=name, at=self.char['at'], setup=self.char.get('setup', 'unheld'), setup_steps=len(setup), steps_spec=[list(s) for s in spec],
                 heading0_rad=round(yaw0, 5), base_start=np.round(self.d.qpos[:7], 5).tolist(), steps=[], status=None)
        rec['walk'] = w
        if self.standoff_abort is not None or legs.abort is not None:
            w.update(status='not started (abort before the command)', stop='zero twist, legs keep the stand')
            _stop_skill(sk)
            return

        def chunk():
            self.run('step-in', STANDOFF_CHUNK_S, hold_a, hold_f, times, poses)

        def prim(start, timeout_s):
            sk.result = None                                 # no stale result from an earlier step (39bq review)
            start()
            t_start = float(self.d.time)
            while True:
                if self.standoff_abort is not None or legs.abort is not None:
                    return 'monitor abort'
                if legs.nav.stage != 'stand_test':
                    return 'navigation stage ' + str(legs.nav.stage)
                if sk.mode == 'failed':
                    return 'failed'
                if sk.mode == 'done':
                    return 'done'
                if float(self.d.time) - t_start > timeout_s:
                    return 'timeout'
                chunk()

        status = 'done'
        mode_end = None
        for step in spec:
            kind = step[0]
            if kind == 'turn':
                res = prim(lambda s=step: sk.turn_in_place(s[1]), CHAR_TURN_TIMEOUT_S(step[1]))
            elif kind == 'timed':
                res = prim(lambda s=step: sk.timed_twist(s[1], s[2], s[3], s[4]), float(step[4]) + CHAR_STEP_TIMEOUT_S)
            elif kind == 'walk':
                # held set-up: the walk heading is the stand start heading plus the offset (the same reference as backh); unheld: post-raise heading
                walk_ref = legs.yaw_start if self.char.get('setup') == 'held' else yaw0
                res = prim(lambda s=step, r=walk_ref: sk.walk_hold(s[1] + STANDOFF_WALK_STOP_M, r + s[2], speed=STANDOFF_WALK_SPEED),
                           STANDOFF_WALK_TIMEOUT_S)
            elif kind == 'back':
                res = prim(lambda s=step: sk.step_back(s[1] + STANDOFF_WALK_STOP_M), 10.)
            elif kind in ('backh', 'fwdh'):
                # held straight step: body speed +-STANDOFF_WALK_SPEED, wz from the heading hold to the stand start heading
                sgn = -1. if kind == 'backh' else 1.
                res = prim(lambda s=step, g=sgn: sk.timed_twist(g * STANDOFF_WALK_SPEED, 0., 0., float(s[1]) / STANDOFF_WALK_SPEED,
                                                              heading=legs.yaw_start), float(step[1]) / STANDOFF_WALK_SPEED + CHAR_STEP_TIMEOUT_S)
            else:
                raise ValueError('unknown characterisation step %r' % (kind,))
            w['steps'].append(dict(step=list(step), t_end=round(float(self.d.time), 4), result=res,
                                   skill_reason=None if sk.result is None else str(sk.result.get('reason')),
                                   skill_fwd_m=None if sk.result is None else round(float(sk.result.get('forward_m', 0.)), 5),
                                   skill_lat_m=None if sk.result is None else round(float(sk.result.get('lateral_m', 0.)), 5),
                                   skill_yaw_rad=None if sk.result is None else round(float(sk.result.get('yaw_rad', 0.)), 5)))
            mode_end = str(sk.mode)                          # captured before any stop (the stop sets 'done')
            if res != 'done':
                _stop_skill(sk)
                status = res
                break
        if status == 'done':
            w.update(status='done', stop=None)
        else:
            w.update(status='failed: ' + status, stop='zero twist, legs keep the stand')
            _stop_skill(sk)
        w.update(t1=round(float(self.d.time), 4), skill_mode=mode_end, nav_abort=legs.abort,
                 base_end=np.round(self.d.qpos[:7], 5).tolist(), odo_end=np.round(np.asarray(sk.p, float), 5).tolist())

    def servo_in(self, angles, ff, times, poses):
        """DEVELOPMENT (--stand-servo, NOTES 39bo): the stand-off step as a closed-loop correction on the insert stand. Each
        move is one navigation primitive (turn, sideways, forward last; step back if overshot); each is followed by a 1 s
        settle and a fresh pose read from the pose source; the clearance bound is checked before every move; after the last
        move a 6 s heading hold turns back any yaw error above the engine's turn tolerance (policy-side IMU heading). The
        legs keep the SONIC stand throughout (zero twist on a stop; no static joint hold). Truth fields are labels only."""
        legs = self.stand
        rec = self.standoff
        if legs is None:
            raise RuntimeError('servo_in needs the stand (--stand gate)')
        sk = legs.nav.skill
        kind_src, half = STANDOFF_SERVO_SOURCES[self.servo['name']]
        M = float(rec['M'])
        if kind_src == 'oracle':
            src = stand_servo.OracleNoisePose(half, self.servo['seed'], bias=self.servo['name'] in ('oracle-noise-A', 'oracle-noise-B'))
        elif kind_src == 'odometry':
            src = stand_servo.LegOdometryPose(sk, (STANDOFF_SERVO_TARGET[0] - M, STANDOFF_SERVO_TARGET[1]), lambda: sk.yaw_u)
        else:
            src = stand_servo.HeadCamStub()
        pol = stand_servo.ServoPolicy(*STANDOFF_SERVO_TARGET[:3])
        hold_a = np.repeat(np.asarray([angles[-1]], float), 2, 0)
        hold_f = np.repeat(np.asarray([ff[-1]], float), 2, 0)
        yaw_ref = float(legs.yaw_start)
        t0 = float(self.d.time)
        w = dict(t0=round(t0, 4), mode='servo', source=self.servo['name'], privileged=bool(kind_src == 'oracle'),
                 target=[round(v, 5) for v in STANDOFF_SERVO_TARGET], heading_ref_rad=round(yaw_ref, 5), moves=[], trace=[],
                 budget=stand_servo.BUDGET, nominal_m=M, base_start=np.round(self.d.qpos[:7], 5).tolist())
        rec['walk'] = w
        if self.standoff_abort is not None or legs.abort is not None:
            w.update(status='servo refused: abort before the servo', stop='zero twist, legs keep the stand')
            _stop_skill(sk)
            return

        def chunk(name, sec):
            self.run(name, sec, hold_a, hold_f, times, poses)
            if isinstance(src, stand_servo.OracleNoisePose):
                src.tick(float(self.d.time), self.d.qpos[:7])
            if round(float(self.d.time) * 1000) % 100 == 0:
                q = self.d.qpos[:7]
                w['trace'].append([round(float(self.d.time), 3), round(float(q[0]), 5), round(float(q[1]), 5),
                                   round(float(_yaw_deg_of(q[3:7])), 3)])

        def aborted():
            return self.standoff_abort is not None or legs.abort is not None or legs.nav.stage != 'stand_test'

        def settle(sec=1.0, name='step-in'):
            for _ in range(int(round(sec / STANDOFF_CHUNK_S))):
                if aborted():
                    return
                chunk(name, STANDOFF_CHUNK_S)

        def prim(start, timeout_s, pose_stop=None):
            start()
            t_start = float(self.d.time)
            while True:
                if self.standoff_abort is not None or legs.abort is not None:
                    return 'monitor abort'
                if legs.nav.stage != 'stand_test':
                    return 'navigation stage ' + str(legs.nav.stage)
                if sk.mode == 'failed':
                    return 'failed'
                if sk.mode == 'done':
                    return 'done'
                if float(self.d.time) - t_start > timeout_s:
                    return 'timeout'
                if pose_stop is not None:
                    # NOTES 39bo amendment 3: the walk also stops on a fresh pose, not on odometry alone
                    pp = src.pose(float(self.d.time))
                    if pp.ok and pose_stop(pp):
                        _stop_skill(sk)
                        return 'pose stop'
                chunk('step-in', STANDOFF_CHUNK_S)

        used = 0
        status = None
        settle(1.0)
        while status is None:
            if aborted():
                status = 'monitor abort' if (self.standoff_abort is not None or legs.abort is not None) else 'navigation stage'
                break
            p = src.pose(float(self.d.time), average=STANDOFF_SERVO_AVG)      # settled reads average the latest samples
            kind, amt = pol.decide(p)
            mv = dict(t=round(float(self.d.time), 3), kind=kind, amount=None if amt is None else round(float(amt), 5),
                      pose_est=None if not p.ok else [round(p.x, 5), round(p.y, 5), round(p.yaw, 5)],
                      age_s=None if not p.ok else round(p.age, 3), used_before=used)
            w['moves'].append(mv)
            if kind == 'refuse':
                status = 'pose refused: ' + str(amt)
                break
            if kind == 'done':
                status = 'within tolerance'
                break
            if used >= stand_servo.BUDGET:
                status = 'budget'
                break
            ok, left = stand_servo.clearance_guard(p, kind, amt, pol.tx)
            mv['clearance_left_mm'] = round(float(left), 2)
            if not ok:
                mv['refused'] = 'clearance'
                status = 'clearance refusal'
                break
            if kind == 'turn':
                res = prim(lambda: sk.turn_in_place(amt), 6.)
            elif kind == 'lateral':
                res = prim(lambda: sk.walk_to(0., amt + float(np.sign(amt)) * STANDOFF_LAT_STOP_M), 10.,
                           pose_stop=lambda pp: float(np.sign(amt)) * pol.errors(pp)['lat'] <= .01)
                if res == 'pose stop':
                    res = 'done'
            elif kind == 'forward':
                res = prim(lambda: sk.walk_hold(amt + STANDOFF_WALK_STOP_M, yaw_ref, speed=STANDOFF_WALK_SPEED), STANDOFF_WALK_TIMEOUT_S,
                           pose_stop=lambda pp: pol.errors(pp)['fwd'] <= .01)
                if res == 'pose stop':
                    res = 'done'
            else:
                res = prim(lambda: sk.step_back(amt + STANDOFF_WALK_STOP_M), 10.)
            used += 1
            mv['result'] = res
            mv['skill_reason'] = None if sk.result is None else str(sk.result.get('reason'))     # what the skill reported
            mv['skill_yaw_rad'] = None if sk.result is None else round(float(sk.result.get('yaw_rad', 0.)), 5)
            if res != 'done':
                _stop_skill(sk)
            settle(1.0)
            if aborted():
                status = 'monitor abort' if (self.standoff_abort is not None or legs.abort is not None) else 'navigation stage'
            elif res in ('failed', 'timeout'):
                mv['recovered'] = 're-measure after skill ' + res      # NOTES 39bo amendment 3: odometry is not the stop test
                continue
            elif res != 'done':
                status = res
        if status in ('within tolerance', 'budget'):
            # heading hold (NOTES 39bo, item 1): six 1 s periods; a yaw error above the engine's turn tolerance is turned back,
            # after a fresh pose read and the clearance bound (the same guard as every move; a refused turn is recorded, not run)
            for _ in range(int(stand_servo.HOLD_S)):
                if aborted():
                    status = 'monitor abort' if self.standoff_abort is not None or legs.abort is not None else 'navigation stage'
                    break
                err = stand_servo.wrap(yaw_ref - float(sk.yaw_u))
                if abs(err) > stand_servo.YAW_TOL_RAD and used < stand_servo.BUDGET:
                    ph = src.pose(float(self.d.time))
                    amt_h = float(np.clip(err, -stand_servo.TURN_CLIP_RAD, stand_servo.TURN_CLIP_RAD))
                    ok_h, left_h = stand_servo.clearance_guard(ph, 'turn', amt_h, pol.tx) if ph.ok else (False, None)
                    rec_h = dict(t=round(float(self.d.time), 3), kind='hold turn', amount=round(amt_h, 5),
                                 clearance_left_mm=None if left_h is None else round(float(left_h), 2))
                    if not ok_h:
                        rec_h['refused'] = 'clearance or pose'
                    else:
                        res = prim(lambda: sk.turn_in_place(amt_h), 6.)
                        used += 1
                        rec_h['result'] = res
                        if res != 'done':
                            _stop_skill(sk)
                    w['moves'].append(rec_h)
                settle(stand_servo.HOLD_CHECK_S, name='step hold')
            if status in ('within tolerance', 'budget') and (self.standoff_abort is not None or legs.abort is not None or legs.nav.stage != 'stand_test'):
                status = 'monitor abort' if self.standoff_abort is not None or legs.abort is not None else 'navigation stage'
        if status in ('within tolerance', 'budget'):
            w.update(status='done', servo_status=status)
        else:
            w.update(status='servo refused: ' + str(status), servo_status=status)
        if status not in ('within tolerance', 'budget') or aborted():
            _stop_skill(sk)
        pe = src.pose(float(self.d.time), average=STANDOFF_SERVO_AVG)          # policy-side final pose (after the hold)
        tr = w['trace']
        q = self.d.qpos[:7]
        t_end = float(self.d.time)
        err = [round(float(q[0] - STANDOFF_SERVO_TARGET[0]), 4), round(float(q[1] - STANDOFF_SERVO_TARGET[1]), 4),
               round(float(_yaw_deg_of(q[3:7])), 3)]
        past = [r for r in tr if r[0] <= t_end - 5.0 + 1e-6]
        drift5 = None
        if past:
            r0 = past[-1]
            drift5 = dict(dx_mm=round(1e3 * float(q[0] - r0[1]), 2), dy_mm=round(1e3 * float(q[1] - r0[2]), 2),
                          dyaw_deg=round(float(_yaw_deg_of(q[3:7])) - r0[3], 3), window_s=round(t_end - r0[0], 3))
        w.update(corrections=used, t1=round(t_end, 4), skill_mode=str(sk.mode),
                 base_end=np.round(self.d.qpos[:7], 5).tolist(), nav_abort=legs.abort,
                 odo_end=np.round(np.asarray(sk.p, float), 5).tolist(),
                 final_pose_est=None if not pe.ok else [round(pe.x, 5), round(pe.y, 5), round(pe.yaw, 5)],
                 final_error_truth_label_mm_deg=err, drift_last5s_truth_label=drift5)

    def _left_init(self):
        """DEVELOPMENT (REPLAN_NOTES item A). Motor indices of the left arm (actuator order = motor order) and the geom classes
        used by the left-arm contact record. Only the record uses them; with the offset off nothing is logged."""
        m = self.m
        names = [m.joint(int(m.actuator_trnid[a, 0])).name for a in range(m.nu)]
        self.left_k = names.index(LEFT_ARM_NAMES[0])
        self.left_arm_k = np.array([names.index(n) for n in LEFT_ARM_NAMES], int)
        offs = dict(LEFT_OFFSETS) if LEFT_OFFSETS else {LEFT_ARM_NAMES[0]: LEFT_OFF_RAD}
        self.left_vec = np.zeros(43)
        for jn, val in offs.items():
            self.left_vec[names.index(jn)] = float(val)
        self.left_on = bool(np.any(self.left_vec != 0.0))
        self.left_t0 = None
        self.left_log = None
        self.last_cmd = None        # DEVELOPMENT (amend. 4): last commanded target (motor order), set in run()
        self.last_off = np.zeros(43)
        self.last_left = np.zeros(43)
        self.last_grip = np.zeros(43)   # DEVELOPMENT (amend. 5): grip term of the last tick (motor order, finger entries only)
        self.last_traj = None           # DEVELOPMENT (amend. 5): trajectory of the last tick (no left, grip or correction)
        self.last_ff = None             # DEVELOPMENT (amend. 7): feed-forward of the last tick (the tick's own f)
        self.keep_comp_free = False     # DEVELOPMENT (amend. 5): a refused replan keeps the correction in the free settle
        self.freeze_stop = None         # DEVELOPMENT (amend. 7): set when a guard freeze latches in a settle run (trajectory stops)
        self.gate_buf = None            # DEVELOPMENT (amend. 7 item 3): per-tick planted-foot buffer, settle runs only
        self.gate = None                # DEVELOPMENT (amend. 7 item 3): the capture the validity test reads
        if not self.left_on:
            return
        lbody = ('left_shoulder', 'left_elbow', 'left_wrist', 'left_hand')
        rbody = ('right_shoulder', 'right_elbow', 'right_wrist', 'right_hand')
        self._lg, self._rg, self._pg, self._rack_g, self._rarm_g, self._bg = set(), set(), set(), set(), set(), set()
        for g in range(m.ngeom):
            bn = m.body(m.geom_bodyid[g]).name
            cls = classify(m, g)
            if bn.startswith(lbody):
                self._lg.add(g)
            elif bn.startswith(rbody):
                self._rarm_g.add(g)
            elif cls == 'part':
                self._pg.add(g)
            elif cls == 'rack':
                self._rack_g.add(g)
            elif cls in ('robot', 'hand'):
                self._bg.add(g)
        self.left_log = dict(offset_rad=LEFT_OFF_RAD, ramp_s=LEFT_RAMP_S, joint=LEFT_ARM_NAMES[0], ticks=0,
                             contact_ticks=dict(part=0, rack=0, right_arm=0, body=0, other=0), first_contact=None,
                             max_abs_sensed_rad=None, samples=[])

    def _left_log(self, d, name, sensed, target_cmd):
        """DEVELOPMENT (REPLAN_NOTES item A): per tick, left-arm geom contacts against the part, the rack, the right arm, the
        robot body and other geoms (left-to-left pairs are not counted); every 0.1 s, the left-arm sensed and commanded
        posture (motor order, rad)."""
        L = self.left_log
        cnt = dict(part=0, rack=0, right_arm=0, body=0, other=0)
        for i in range(d.ncon):
            c = d.contact[i]
            if c.geom1 in self._lg:
                other = c.geom2
            elif c.geom2 in self._lg:
                other = c.geom1
            else:
                continue
            if other in self._lg:
                continue
            if other in self._pg:
                cnt['part'] += 1
            elif other in self._rack_g:
                cnt['rack'] += 1
            elif other in self._rarm_g:
                cnt['right_arm'] += 1
            elif other in self._bg:
                cnt['body'] += 1
            else:
                cnt['other'] += 1
        L['ticks'] += 1
        for key, v in cnt.items():
            if v:
                L['contact_ticks'][key] += 1
        if any(cnt.values()) and L['first_contact'] is None:
            L['first_contact'] = dict(t=round(float(d.time), 4), stage=name, **cnt)
        s_arm = np.asarray(sensed, float)[self.left_arm_k]
        mx = float(np.max(np.abs(s_arm)))
        L['max_abs_sensed_rad'] = mx if L['max_abs_sensed_rad'] is None else max(L['max_abs_sensed_rad'], mx)
        if L['ticks'] % 10 == 1:
            L['samples'].append([round(float(d.time), 4), name, np.round(s_arm, 4).tolist(),
                                 np.round(np.asarray(target_cmd, float)[self.left_arm_k], 4).tolist()])

    def _planned_hand_log(self, d, name, planned):
        """DEVELOPMENT (REPLAN_NOTES item B, scoring record, evaluation only). Planned wrist position from forward kinematics of
        the planned posture WITHOUT the base-comp correction, in the replan plan frame; the actual wrist position in the world
        frame; the pelvis truth (evaluation only). Units mm. Not read by any policy path."""
        rec = self.settle_rec
        if rec.get('plan_base_used') is None:
            return
        q = np.asarray(self._q_motor(np.asarray(planned, float) - np.asarray(self.comp_applied, float)), float).copy()
        q[:7] = np.asarray(rec['plan_base_used'], float)      # amend. 6: the plan frame is the base used for planning (world)
        p_plan = self.P._fk(q)[0]
        p_act = d.xpos[self.m.body('right_wrist_yaw_link').id]
        rec.setdefault('hand_log_evaluation_only', []).append([round(float(d.time), 4), name, np.round(1e3 * p_plan, 2).tolist(),
                                               np.round(1e3 * p_act, 2).tolist(), np.round(1e3 * d.qpos[:3], 2).tolist()])

    def gate_off_max(self):
        """Largest |base-comp correction| in use on the correction joints (base_comp.acts), actuator order: self.comp_applied,
        the offset added to the targets this tick (the --correct wrist integrator self.off is not the base-comp term)."""
        acts = getattr(self.base_comp, 'acts', None)
        comp = np.asarray(self.comp_applied, float)
        if acts is None or len(acts) == 0 or comp.ndim == 0:
            return 0.0
        return float(np.max(np.abs(comp[np.asarray(acts, int)])))

    def run(self, name, seconds, angles, ff, times, poses, trigger=False, trace=False, thresh=TRIG_ARM_RAD, stall=None, support=None):
        """Run one planned segment; the Pick smoothstep law between postures. Logs contacts per tick."""
        n = len(angles)
        angles, ff = np.asarray(angles, float), np.asarray(ff, float)
        t = 0.
        rec = dict(stage=name, seconds=seconds, part_rack_ticks=0, hand_rack_ticks=0, part_robot_ticks=0,
                   part_other_ticks=0, robot_rack_ticks=0, pairs=set(), grip_min=None, grip_max=None)
        grips = []
        cmd_grips = []     # DEVELOPMENT (NOTES 39ae amendment 2): effort against the commanded target (offset included), evaluation only
        is_hold = name.startswith('static hold')     # DEVELOPMENT (NOTES 39ae amendment 4): still hold, pads summarised
        hold_rows = []
        hold_slip0 = self.in_hand_slip() if is_hold else None
        hold_p0 = self.in_hand()[:3, 3].copy() if is_hold else None          # DEVELOPMENT (39ae amend. 6): hold's own start
        stage_p0 = self.in_hand()[:3, 3].copy()                              # DEVELOPMENT (39ae amend. 6): stage displacement
        hold_disp = []
        steps = int(round(seconds / DT))
        base, streak, i_arm = None, 0, 0
        stall_streak = 0
        if name == 'limp':
            self.limp_seen = True
        arm_err = []
        # evaluation only: planner-side hand-to-rack clearance of every planned insert waypoint (same model as the plan)
        if self.rack_log is not None and name == 'insert':
            self.insert_plan_clear = [dict(u=round(k / max(len(angles) - 1, 1), 4),
                                           clear_mm=round(1e3 * float(self.P._hand_rack(self._q_motor(angles[k]))), 3))
                                      for k in range(len(angles))]
        for i_tick in range(steps):
            t += DT
            u = min(1., t / seconds)
            frac = (3. - 2. * u) * u * u * (n - 1)
            k = min(int(frac), n - 2) if n > 1 else 0
            s = frac - k
            target = angles[k] + s * (angles[k + 1] - angles[k]) if n > 1 else angles[0]
            f = ff[k] + s * (ff[k + 1] - ff[k]) if n > 1 else ff[0]
            d = self.d
            _bench_snapshot.maybe_write(self)     # DEVELOPMENT, default off (TRIM_SNAPSHOT_AT)
            if self.pin_base:
                self._pelvis_fixture(d)
            if self.diag is not None:
                self._diag_ramp()           # DEVELOPMENT (39ae amend. 6): weld target ramp (diagnostic instrument)
            sensed = d.qpos[7:50][self.order]
            planned = target
            if self.left_on:
                # DEVELOPMENT (REPLAN_NOTES item A, --left-shoulder-pitch-offset, default off): the offset ramps in from the
                # first tick of the 'stand' stage and stays for the run; it is part of the planned posture (and of the SONIC
                # arm reference, which follows the planned posture when --sonic-ref live is on).
                if name == 'stand' and self.left_t0 is None:
                    self.left_t0 = float(d.time)
                self.last_left = left_ramp(d.time, self.left_t0, LEFT_RAMP_S) * self.left_vec
                planned = np.asarray(planned, float) + self.last_left
            if self.corr_on and name in CORR_STAGES and i_tick % CORR_EVERY == 0 and self.freeze_stop is None:
                self.correct(planned, sensed, rec)      # error against the PLANNED posture, not the offset command
            if self.corr_on and name in CORR_STAGES and rec.get('drift') and i_tick % CORR_EVERY == 0:
                rec['drift'][-1]['slip_mm'] = round(float(self.in_hand_slip()), 2)
                rec['drift'][-1]['origin_y'] = round(float(self.d.qpos[self.part_adr + 1]), 4)   # evaluator only
                rec['drift'][-1]['yaw_deg'] = round(float(np.degrees(np.arctan2(self.d.qpos[self.part_adr + 4] * self.d.qpos[self.part_adr + 3] * 2, 1 - 2 * self.d.qpos[self.part_adr + 4] ** 2))), 2)
            self.comp_applied = 0.
            if self.tilt_trace is not None and self.stand is not None and i_tick % 10 == 0:
                q_imu = np.asarray(self.stand.imu, float)
                roll_r, pitch_r = imu_roll_pitch(q_imu)
                yaw_d = float(np.degrees(Rotation.from_quat([q_imu[1], q_imu[2], q_imu[3], q_imu[0]]).as_euler('ZYX')[0]))
                ox, oy = _odo_xy(self.stand)
                self.tilt_trace.append([round(float(self.d.time), 3), name, round(float(np.degrees(pitch_r)), 3),
                                        round(float(np.degrees(roll_r)), 3), round(yaw_d, 3), round(float(ox), 4), round(float(oy), 4)])
            if name == 'raise trim' and i_tick == 0 and self.planted is not None and self.stand is not None and self.raise_pose0 is None:
                self.raise_pose0 = self.planted.pose7(self.stand.imu)     # DEVELOPMENT (item B): raise reference pose
            if self.planted is not None and self.stand is not None and i_tick % 10 == 0:
                self.planted.step_joints(np.asarray(d.qpos[7:50], float), self.stand.imu)   # 10 ms estimator step, sensed only
            comp_hold = name in self.comp_stages or (self.keep_comp_free and name == 'free settle')
            if self.base_comp is not None and self.stand is not None and (name in self.comp_stages or self.comp_on):
                # sensor-only base compensation: the hand keeps its plan-time world pose (base_comp.py). One continuous
                # ramp across insert, lower and release (no reset per segment); after release it ramps out over the same time.
                if comp_hold:
                    if not self.comp_on:
                        self.comp_on, self.comp_t0 = True, float(d.time)
                        if self.planted is not None:
                            self.base_comp.capture_pose(float(d.time), self.planted.pose7(self.stand.imu))   # stage start reference
                    self.comp_off_t = None
                    if self.planted is not None:
                        if self.guard_on and i_tick % GUARD_EVERY == 0:
                            if self.rehearsal:
                                self.guard_eval(float(d.time), planned, self.order)   # NOTES 39by: plan-relative
                            else:
                                self.guard_eval(float(d.time))
                        full = self.base_comp.delta_pose(float(d.time), i_tick, self.planted.pose7(self.stand.imu), planned, self.order)
                    else:
                        full = self.base_comp.delta(float(d.time), i_tick, self.stand.imu, _odo_xy(self.stand), planned, self.order)
                    factor = min(1., (float(d.time) - self.comp_t0) / BASE_COMP_RAMP_S)
                else:
                    if self.comp_off_t is None:
                        self.comp_off_t = float(d.time)
                    full = self.base_comp.delta_now
                    factor = max(0., 1. - (float(d.time) - self.comp_off_t) / BASE_COMP_RAMP_S)
                self.comp_applied = factor * full
                planned_pre_comp = planned                  # the planned target before the correction (NOTES 39bw, R)
                planned = planned + self.comp_applied
            self.last_grip = np.zeros(43)     # DEVELOPMENT (REPLAN_NOTES amend. 5): the grip term of this tick, kept for the composer record
            if self.grip_off is not None:
                # DEVELOPMENT (--milestone): library-minus-measured closure added to the finger command in the closed stages
                planned = np.array(planned, float, copy=True)
                g_w = grip_weight_at(name, t, getattr(self, 'replan_stopped', False))
                planned[-7:] += g_w * self.grip_off[-7:]
                self.last_grip[-7:] = g_w * self.grip_off[-7:]
            target_cmd = planned + self.off if self.corr_on else planned   # the offset is kept through the run
            self.last_cmd = np.array(target_cmd, float, copy=True)          # DEVELOPMENT (amend. 4): switch continuity
            self.last_off = np.array(self.off, float, copy=True) if self.corr_on else np.zeros(43)
            self.last_traj = np.array(target, float, copy=True)             # the segment's own trajectory (no extra term)
            self.last_ff = np.array(f, float, copy=True)
            if self.gate_buf is not None and self.planted is not None and self.stand is not None:
                self.gate_buf.append((float(self.d.time), np.asarray(self.planted.pose7(self.stand.imu), float), int(self.planted.slips)))
            if self.gate is not None and self.planted is not None and name in ('bridge', 'insert') and \
                    (not self.gate.get('checked') or name == 'insert'):
                if name == 'bridge' and not self.gate.get('checked'):
                    # DEVELOPMENT (amend. 7 item 3): validity test on the first bridge tick, before any bridge motion of this tick
                    pn = np.asarray(self.planted.pose7(self.stand.imu), float)
                    dpos, drot = pose_change(self.gate['capture_pose'], pn)
                    age = float(self.d.time) - self.gate['capture_t']
                    slips_since = int(self.planted.slips) - self.gate['slips0']
                    off_max = self.gate_off_max()
                    why = validity_reasons(age, dpos, drot, off_max)
                    self.gate.update(checked=True, t_check_s=round(float(self.d.time), 4), age_bridge_start_s=round(age, 3),
                                     pos_mm=round(dpos, 2), rot_deg=round(drot, 2), slips_since=slips_since,
                                     off_max_rad_at_bridge=round(off_max, 5), fail=why or None)
                    if why and not getattr(self, 'gate_enforce', True):
                        # amend. 10c: diagnostic, the gate would have refused here; the run continues
                        self.gate['would_refuse'] = 'gate would have refused: ' + '; '.join(why)
                    elif why:
                        self.freeze_stop = dict(t=round(float(self.d.time), 4), stage=name, u=round(u, 4),
                                                reason='validity gate: ' + '; '.join(why), kind='validity')
                        break
                elif name == 'insert':
                    self.gate.setdefault('age_insert_start_s', round(float(self.d.time) - self.gate['capture_t'], 3))
                    self.gate['age_insert_end_s'] = round(float(self.d.time) - self.gate['capture_t'], 3)
            if self.gate is not None and self.gate.get('checked') and self.base_comp is not None:
                # DEVELOPMENT (amend. 9 addendum): the reserve per stage (worst correction joint against its cap), logged
                rmin = self.gate.setdefault('reserve_min_rad_by_stage', {})
                res = 0.15 - self.gate_off_max()
                rmin[name] = round(min(rmin.get(name, res), res), 5)
                # amend. 10c: per-stage worst joint of the correction, logged (the joint name and its value at the worst tick)
                acts_w = getattr(self.base_comp, 'acts', None)
                if acts_w is not None and len(acts_w) > 0 and np.ndim(self.comp_applied) > 0:
                    a_w = int(list(acts_w)[int(np.argmax(np.abs(np.asarray(self.comp_applied, float)[list(acts_w)])))])
                    vw = abs(float(self.comp_applied[a_w]))
                    if vw >= float(self.gate.get('worst_abs_rad', {}).get(name, (0, ''))[0]):
                        self.gate.setdefault('worst_abs_rad', {})[name] = (round(vw, 5), self.m.joint(self.m.actuator_trnid[a_w, 0]).name)
            if self.settle_rec is not None and self.base_comp is not None and self.base_comp.freeze is not None \
                    and self.freeze_stop is None and not getattr(self, 'replan_stopped', False):
                # DEVELOPMENT (REPLAN_NOTES amend. 7): a guard freeze latched in a settle run STOPS the trajectory clock. This
                # tick's composed command is the hold (the caller holds last_traj with the terms latched); nothing advances.
                self.freeze_stop = dict(t=round(float(self.d.time), 4), stage=name, u=round(u, 4), reason=self.base_comp.freeze.get('reason'))
                break
            if self.settle_rec is not None:
                # DEVELOPMENT (REPLAN_NOTES amend. 5): measured command steps. The largest tick-to-tick step of the composed
                # command per stage, and the step at each stage's first tick (the switch), in the settle record.
                prev = getattr(self, '_prev_cmd', None)
                if prev is not None:
                    st = float(np.max(np.abs(self.last_cmd - prev)))
                    rec_steps = self.settle_rec.setdefault('tick_step_max_rad', {})
                    rec_steps[name] = round(max(rec_steps.get(name, 0.), st), 6)
                    if name != getattr(self, '_prev_name', None):
                        self.settle_rec.setdefault('stage_first_step_rad', {})[name] = round(st, 6)
                self._prev_cmd = np.array(self.last_cmd, float, copy=True)
                self._prev_name = name
            if self.left_on and self.left_t0 is not None:
                self._left_log(d, name, sensed, target_cmd)      # DEVELOPMENT (REPLAN_NOTES item A): left-arm record
            if self.settle_rec is not None and i_tick % 10 == 0:
                self._planned_hand_log(d, name, planned)         # DEVELOPMENT (REPLAN_NOTES item B): scoring record
            qd = d.qvel[6:49][self.order]
            qd_ref = planned_rate(angles, u, seconds)
            raw = f + self.kp * (target_cmd - sensed) + pd_damping(self.kd, qd, qd_ref)
            if self.limp:      # limp release: finger PD gains ramp to zero over the limp stage, then stay passive
                g = (max(0., 1. - t / LIMP_RAMP_S) if name == 'limp' else 0.) if self.limp_seen else 1.
                raw[-7:] = f[-7:] + g * (raw[-7:] - f[-7:])
            if stall is not None and name == 'insert':
                # stall detector: PROPRIOCEPTION ONLY (commanded minus sensed leg joints, the policy's own encoders and command)
                leg_err = float(np.abs(target_cmd[0:12] - sensed[0:12]).max())
                stall_streak = stall_streak + 1 if leg_err > stall['thresh'] else 0
                rec['stall_leg_err_max'] = max(rec.get('stall_leg_err_max', 0.), round(leg_err, 5))
                if stall_streak >= stall['ticks'] and stall.get('armed', True):
                    rec['stall_trip'] = dict(t=round(float(self.d.time), 4), u=round(u, 4), leg_err_rad=round(leg_err, 5),
                                             part_z_mm=round(1e3 * float(self.d.qpos[self.part_adr + 2]), 2))
                    break
            if trigger:
                # lag against the COMMANDED target (planned plus the correction offset): the offset itself must not
                # look like a floor contact (it cut the lower short in every corrected run)
                e = np.abs(target_cmd[ARM] - sensed[ARM]).max()
                arm_err.append(e)
                if i_tick == TRIG_BASE_TICKS - 1:
                    base = float(np.mean(arm_err))
                if base is not None and e - base > thresh:
                    streak += 1
                    if streak >= TRIG_TICKS:
                        rec['trigger_tick'] = i_tick
                        rec['trigger_u'] = round(u, 4)
                        rec['trigger_part_z'] = round(float(self.d.qpos[self.part_adr + 2]), 4)
                        # measured minus the target this segment aimed at (planned end plus any base-comp offset), so the
                        # compensation is not shifted into the rest of the plan a second time
                        comp_now = self.comp_applied if self.base_comp is not None else 0.
                        rec['delta_arm'] = (sensed - (angles[-1] + comp_now))[ARM].tolist()
                        break
                else:
                    streak = 0
            if trigger and base is not None:
                rec['arm_err_excess_max'] = round(max(rec.get('arm_err_excess_max', 0.),
                                                      float(e - base)), 4)
            if self.stand is not None:
                self.last_planned = np.asarray(planned, float).copy()
                if self.live_ref and not getattr(self, 'live_ref_frozen', False):
                    # DEVELOPMENT (--sonic-ref live): SONIC's arm/waist reference follows the commanded posture of the segment
                    # NOTES 39bw, R (default off): the balance reference may take the planned posture without the correction
                    ref_src = planned_pre_comp if (self.ref_planned and self.base_comp is not None and self.comp_on) else planned
                    self.stand.ref_tq = np.asarray(ref_src, float).copy()
                # Legs from the transfer's own navigation stand (one tick of SONIC, sensor inputs only). Actuators 0..11 = legs.
                raw[:12] = self.stand.legs(d)
                if self.tilt_trace is not None and i_tick % 10 == 0:
                    self.stab_trace.append(self.stab_row(name))
            d.ctrl[:] = np.clip(raw, -self.limit, self.limit)
            # finger PD torque before clipping, against the joint actuator force limit (hardware bound)
            fr = np.abs(raw[-7:])
            rec['finger_tau_peak'] = round(max(rec.get('finger_tau_peak', 0.), float(fr.max())), 4)
            rec['finger_sat_ticks'] = rec.get('finger_sat_ticks', 0) + int(np.any(fr > self.limit[-7:]))
            mj.mj_step(self.m, d)
            if support is not None and name == 'set-down':
                # supported release: the stop is decided from arm motor torques only (support_detect); the part record
                # below is evaluation only and never reaches the detector
                rec.setdefault('setdown_q', []).append(np.round(d.qpos[:50], 5).tolist())
                rec.setdefault('setdown_truth', []).append(dict(t=round(float(d.time), 4), u=round(u, 4),
                                                                 part_xyz=np.round(d.qpos[self.part_adr:self.part_adr + 3], 5).tolist(),
                                                                 part_quat=np.round(d.qpos[self.part_adr + 3:self.part_adr + 7], 5).tolist()))
                if support.update(float(d.time), d.actuator_force[ARM], f[ARM]):
                    rec['support_trip'] = dict(t=round(float(d.time), 4), u=round(u, 4))
                    # hold command at the trip tick (planned target and feedforward), so the load the detector saw is kept
                    rec['support_trip_cmd'] = np.round(target, 5).tolist()   # target, not planned: planned includes base-comp
                    rec['support_trip_ff'] = np.round(f, 5).tolist()
                    break
            grips.append(self.grip_effort(target))
            cmd_grips.append(self.grip_effort(target_cmd))
            c = self.contacts()
            if CONTACT_FORCE:
                rec.setdefault('hand_rack_force', []).append([round(float(self.d.time), 4), self.hand_rack_force()])
                rec.setdefault('part_rack_force', []).append([round(float(self.d.time), 4)] + self.part_rack_force())
                if i_tick % 100 == 0:
                    rec.setdefault('base_truth', []).append([round(float(self.d.time), 3)] + np.round(d.qpos[:7], 5).tolist())
            for key, dst in (('part_rack', 'part_rack_ticks'), ('hand_rack', 'hand_rack_ticks'),
                             ('part_robot', 'part_robot_ticks'), ('part_other', 'part_other_ticks'),
                             ('robot_rack', 'robot_rack_ticks')):
                rec[dst] += int(c[key] > 0)
            rec['pairs'] |= c['pairs']
            times.append(float(self.d.time))
            poses.append(self.d.qpos[self.part_adr:self.part_adr + 7].copy())
            self.hp_flag.append(int(c['part_hand'] > 0))
            self.hp_evid.append((float(self.d.time), name, int(c['part_hand'] > 0), int(c['part_rack'] > 0)))
            if self.rack_log is not None:
                self.rack_log.append(self.rack_tick(name, np.abs(target_cmd[ARM] - sensed[ARM]).max(),
                                                    np.abs(d.actuator_force[ARM]).max(),
                                                    np.abs(target_cmd[12:15] - sensed[12:15]).max(),
                                                    np.abs(target_cmd[0:12] - sensed[0:12]).max()))
                if POLICY_LOG and self.stand is not None:
                    # DEVELOPMENT (NOTES 39bt step A, --policy-log, default off): what the policy reads (encoders as sensed,
                    # IMU, the navigation skill's own odometry and height); the truth base is a sibling evaluator key only.
                    # Timing: enc_* are the pre-step sample (1 ms older than t); imu_q is integrated before the step; skill_p and
                    # skill_height update only when the skill runs its block (about 20 ms) and freeze in the static hold.
                    sk = self.stand.nav.skill
                    self.rack_log[-1]['policy'] = dict(
                        enc_legs=np.round(sensed[0:12], 5).tolist(), enc_waist=np.round(sensed[12:15], 5).tolist(),
                        enc_arm=np.round(sensed[ARM], 5).tolist(), imu_q=np.round(np.asarray(self.stand.imu, float), 6).tolist(),
                        skill_p=np.round(np.asarray(sk.p, float), 5).tolist(), skill_height=round(float(sk.height), 5))
                    self.rack_log[-1]['evaluator_truth_base7'] = np.round(np.asarray(d.qpos[:7], float), 6).tolist()
                if self.settle_rec is not None:
                    # DEVELOPMENT (REPLAN_NOTES amend. 5): actual posture and part pose per tick, for the offline clearance
                    # check against the real rack geometry (recorded only in the settle replan; no physics effect)
                    self.rack_log[-1]['evaluator_truth_qpos50'] = np.round(np.asarray(d.qpos[:50], float), 6).tolist()
                    self.rack_log[-1]['evaluator_truth_part7'] = np.round(np.asarray(d.qpos[self.part_adr:self.part_adr + 7], float), 6).tolist()
                # evaluation only: per-joint torque budget of the right arm (command terms and applied actuator force)
                exec_clear = None
                geo_split = None
                if name == 'insert' and i_tick % 10 == 0:
                    exec_clear = round(1e3 * float(self.P._hand_rack(d.qpos[:50].copy())), 3)
                    _pa = np.asarray(planned, float)
                    _sim = d.qpos[:50].copy(); _sim_motor = d.qpos[7:50][self.order].copy()
                    _q_plan_all = self._q_motor(_pa)                  # planned arm and fingers, sim base
                    _q_plan_arm_sim_fing = self._q_motor(np.concatenate([_pa[:-7], _sim_motor[-7:]]))
                    _q_sim_arm_plan_fing = self._q_motor(np.concatenate([_sim_motor[:-7], _pa[-7:]]))
                    geo_split = dict(plan_all_mm=round(1e3 * float(self.P._hand_rack(_q_plan_all)), 3),
                                     plan_arm_sim_fing_mm=round(1e3 * float(self.P._hand_rack(_q_plan_arm_sim_fing)), 3),
                                     sim_arm_plan_fing_mm=round(1e3 * float(self.P._hand_rack(_q_sim_arm_plan_fing)), 3))
                    _Tp = self.P._part_pose(_q_plan_all)
                    geo_split['plan_part_mm'] = [round(1e3 * float(v), 2) for v in _Tp[:3, 3]]
                self.rack_log[-1].update(
                    fing_q=np.round(np.asarray(sensed[-7:], float), 4).tolist(),
                    fing_err=np.round(np.asarray(target_cmd[-7:] - sensed[-7:], float), 4).tolist(),
                    exec_clear_mm=exec_clear,
                    geo_split=(geo_split if exec_clear is not None else None),
                    plan_clear_insert=(self.insert_plan_clear if (name == 'insert' and i_tick == 0) else None),
                    arm_ff=np.round(np.asarray(f[ARM], float), 4).tolist(),
                    arm_pd=np.round(np.asarray(self.kp[ARM] * (target_cmd[ARM] - sensed[ARM]), float), 4).tolist(),
                    arm_force=np.round(np.asarray(d.actuator_force[ARM], float), 4).tolist(),
                    arm_limit=np.round(np.asarray(self.limit[ARM], float), 4).tolist(),
                    arm_qerr=np.round(np.asarray(target_cmd[ARM] - sensed[ARM], float), 5).tolist(),
                    arm_qd=np.round(np.asarray(qd[ARM], float), 4).tolist(),
                    arm_qd_ref=np.round(np.asarray(qd_ref[ARM], float), 4).tolist(),
                    arm_raw=np.round(np.asarray(raw[ARM], float), 4).tolist(),
                    arm_ctrl=np.round(np.asarray(d.ctrl[ARM], float), 4).tolist())
            if self.hp_force is not None:
                self.hp_force.append(self.hand_part_force())
            if self.pad_log is not None:
                self.pad_log.append(self.pad_detail())
            if is_hold:
                hold_rows.append((t, self.pad_detail()))
                hold_disp.append((t, self.in_hand()[:3, 3].copy()))
            if name == 'push' and i_tick % PUSH_TRACE_TICKS == 0:
                rec.setdefault('push_trace_evaluator_only', []).append(self.push_state(round(t, 3)))
            rel = self.in_hand()
            if self.ref is None:
                self.ref = rel
            dt_mm = 1e3 * np.linalg.norm(rel[:3, 3] - self.ref[:3, 3])
            disp_mm = 1e3 * float(np.linalg.norm(rel[:3, 3] - stage_p0))          # in-hand displacement within this stage
            rec['stage_disp_max_mm'] = round(max(rec.get('stage_disp_max_mm', 0.), disp_mm), 3)
            rec['stage_disp_end_mm'] = round(disp_mm, 3)
            if self.diag is not None:
                self._diag_tick(name)           # DEVELOPMENT (39ae amend. 6): pelvis error vs plan pose (evaluation only)
            ang = np.degrees(np.arccos(np.clip((np.trace(self.ref[:3, :3].T @ rel[:3, :3]) - 1) / 2, -1, 1)))
            rec['slip_mm_max'] = max(rec.get('slip_mm_max', 0.), round(float(dt_mm), 2))
            rec['slip_deg_max'] = max(rec.get('slip_deg_max', 0.), round(float(ang), 2))
            if trace and i_tick % 20 == 0:   # diagnostics: part slip, grip and finger posture over the segment
                rec.setdefault('trace', []).append([round(t, 3), round(float(dt_mm), 2), round(float(ang), 2),
                                                    round(float(min(grips[-1:] or [0.])), 3),
                                                    np.round(sensed[-7:], 3).tolist()])
            if self.standoff_log is not None and i_tick % STANDOFF_LOG_TICKS == 0:
                self._standoff_tick(name, target_cmd, sensed)
            if self.loss_mon is not None:
                # DEVELOPMENT (--standoff-raise): live finger-error loss monitor (policy-available input only)
                fe = float(np.max(np.abs(target_cmd[-7:] - sensed[-7:])))
                if self.loss_mon.update(name, fe, self.d.time) and self.standoff_abort is None:
                    self.standoff_abort = dict(kind='part loss monitor', t=round(float(self.d.time), 4), stage=name,
                                               fe_max_rad=round(fe, 4), u=round(u, 4))
                    rec['loss_trip'] = self.standoff_abort
                    break
        if name == 'engage dwell' and self.diag is not None:
            # DEVELOPMENT (39ae amend. 6): the pelvis is now at the plan pose; the base-comp reference is taken from the sensors here
            if self.base_comp is not None and self.stand is not None:
                self.base_comp.capture(float(self.d.time), self.stand.imu.copy(), _odo_xy(self.stand))
                self.diag['recapture_t'] = round(float(self.d.time), 3)
        if CONTACT_FORCE and n > 0:
            # DEVELOPMENT (evaluation only): wrist tracking at the stage end. arm = executed minus planned arm joints through the
            # planner FK at the same base (arm tracking only); world = executed wrist minus the planned wrist at the nominal
            # planner base (P.base), and world_plan_mm at the gate base the plan was made from (see wrist_reference_fields).
            rec['wrist_end'] = wrist_reference_fields(self.P, self.d.qpos[:50].copy(), angles[-1], self.order,
                                                      None if name.startswith('pre-raise') else self.plan_base)   # the recorded pre-raise is not planned at the gate base
        if is_hold and hold_rows:
            rec['static_hold'] = summarise_hold(hold_rows, seconds, hold_slip0, self.in_hand_slip(),
                                                disp=hold_disp, p0=hold_p0)
        rec['seconds_run'] = round(float(t), 4)
        if arm_err:
            rec['arm_err_p95'] = round(float(np.percentile(arm_err, 95)), 5)   # measured free-motion arm error (rad)
            rec['arm_err_max'] = round(float(np.max(arm_err)), 5)
        rec['grip_min'] = round(min(grips), 4) if grips else None
        rec['grip_max'] = round(max(grips), 4) if grips else None
        # DEVELOPMENT (NOTES 39ae amendment 2): effort in N m (kp times rad) against the commanded target; grip_min/max above are unchanged
        rec['grip_cmd_min'] = round(min(cmd_grips), 4) if cmd_grips else None
        rec['grip_cmd_max'] = round(max(cmd_grips), 4) if cmd_grips else None
        rec['part_z_end'] = round(float(self.d.qpos[self.part_adr + 2]), 4)
        rec['pairs'] = sorted('|'.join(p) for p in rec['pairs'])
        self.log.append(rec)
        return rec


def dest_slots(root):
    """Destination openings (scene.json dicts, as the evaluator scores them)."""
    _, slots, _ = _layout(Path(root))
    return {k: v for k, v in slots.items() if k.startswith('D')}


def trailing_end_x(verts, pose):
    """Evaluator-only: world x of the part's trailing (-x) end at a free-joint pose (truth), for the push distance."""
    return float((verts @ mj_quat_to_mat(pose[3:7]).T + pose[:3])[:, 0].min())


def part_trace(bench, times, poses, rel_start, trace_from=None):
    """Truth part pose every 10 ms from the trace start (default: release start; --trace-from) (evaluator only), part-hand contact intervals, and the
    displacement over the retract. Development diagnostic; never used by the policy."""
    n = min(len(times), len(poses), len(bench.hp_flag))
    marks = bench.stage_marks
    def stage_at(i):
        name = None
        for nm, st in marks:
            if st <= i:
                name = nm
        return name
    forces = bench.hp_force or []
    samples = []
    s0 = rel_start or 0
    if trace_from is not None:
        s0 = next((st for nm, st in marks if nm == trace_from), s0)
    for i in range(s0, n, 10):
        samples.append([round(float(times[i]), 4), stage_at(i), np.round(poses[i], 6).tolist(), bench.hp_flag[i],
                        forces[i] if i < len(forces) else None])
    # per-stage displacement and force over the open, nudge and retract (release start to the walk posture)
    stage_rows = []
    names = ['release', 'nudge', 'retract']
    for nm in names:
        starts = [st for k, st in marks if k == nm]
        if not starts or starts[0] >= n:
            continue
        st0 = starts[0]
        nxt = [st for k, st in marks if st > st0]
        en = min((nxt[0] if nxt else n) - 1, n - 1)
        pa, pb = np.asarray(poses[st0][:3], float), np.asarray(poses[en][:3], float)
        fl = [sum(np.asarray(v[1:], float) for v in forces[i]) if i < len(forces) and forces[i] else np.zeros(3)
              for i in range(st0, min(en + 1, len(forces)))]
        fmag = [float(np.linalg.norm(f)) for f in fl] or [0.]
        ipk = int(np.argmax(fmag))
        fx_out = [float(-f[0]) for f in fl] or [0.]
        stage_rows.append(dict(stage=nm, t0_s=round(float(times[st0]), 4), t1_s=round(float(times[en]), 4),
                               disp_mm=round(1e3 * float(np.linalg.norm(pb - pa)), 3),
                               disp_xyz_mm=np.round(1e3 * (pb - pa), 3).tolist(),
                               peak_force_N=round(fmag[ipk], 3),
                               peak_force_vec_N=np.round(fl[ipk], 3).tolist() if fl else None,
                               peak_outward_pull_N=round(max(fx_out), 3)))
    intervals, start = [], None
    for i in range(rel_start or 0, n):
        if bench.hp_flag[i] and start is None:
            start = i
        if not bench.hp_flag[i] and start is not None:
            intervals.append([round(float(times[start]), 4), round(float(times[i - 1]), 4)])
            start = None
    if start is not None:
        intervals.append([round(float(times[start]), 4), round(float(times[n - 1]), 4)])
    st_idx = [st for nm, st in marks if nm == 'retract']
    r0 = st_idx[0] if st_idx else None
    r1 = next((st for nm, st in marks if st_idx and st > r0), None) if r0 is not None else None
    summ = {}
    if rel_start is not None and r0 is not None and r0 < n:
        p = lambda i: np.asarray(poses[min(i, n - 1)][:3], float)
        end = min(r1 - 1, n - 1) if r1 is not None else n - 1
        summ = dict(retract_start_s=round(float(times[r0]), 4), retract_end_s=round(float(times[end]), 4),
                    part_at_release_mm=np.round(1e3 * p(rel_start), 3).tolist(),
                    part_at_retract_start_mm=np.round(1e3 * p(r0), 3).tolist(),
                    part_at_retract_end_mm=np.round(1e3 * p(end), 3).tolist(),
                    part_at_final_mm=np.round(1e3 * p(n - 1), 3).tolist(),
                    disp_release_to_retract_end_mm=round(1e3 * float(np.linalg.norm(p(end) - p(rel_start))), 3),
                    disp_retract_end_to_final_mm=round(1e3 * float(np.linalg.norm(p(n - 1) - p(end))), 3))
    return dict(sample_dt_s=0.01, stages=[[nm, round(float(times[st]), 4)] for nm, st in marks if st < n],
                contact_intervals_s=intervals, samples=samples, summary=summ, stage_rows=stage_rows, ticks=n,
                force_convention='hand-on-part force, N, world frame; outward = -x (slot axis is +x, deeper)',
                flag_aligned=len(bench.hp_flag) == len(poses) and (bench.hp_force is None or len(bench.hp_force) == len(poses)))


def _odo_xy(legs):
    """Leg odometry position (policy-side estimate, the stand's navigation skill) as a 2-vector."""
    return np.asarray(legs.nav.skill.p, float)[:2].copy()


def _yaw_deg_of(q_wxyz):
    q = np.asarray(q_wxyz, float)
    return float(np.degrees(Rotation.from_quat([q[1], q[2], q[3], q[0]]).as_euler('ZYX')[0]))


def _inhand_by_stage(rows):
    """DEVELOPMENT (--standoff-raise, evaluation only): in-hand displacement (mm) and rotation (deg) from the raise-start
    reference (the first 'raise trim' row), per stage, for rack-log rows that carry the hand and part poses."""
    rows = [r for r in rows if 'hand_quat' in r and 'part_quat' in r]
    ref_i = next((i for i, r in enumerate(rows) if r.get('stage') == 'raise trim'), None)
    out = {}
    if ref_i is None:
        return out
    Rh0 = part_loss._rot_from_wxyz(rows[ref_i]['hand_quat'])
    Rp0 = part_loss._rot_from_wxyz(rows[ref_i]['part_quat'])
    p0 = Rh0.T @ (np.asarray(rows[ref_i]['part_pos_mm'], float) - np.asarray(rows[ref_i]['hand_pos_mm'], float))
    for r in rows[ref_i:]:
        Rh = part_loss._rot_from_wxyz(r['hand_quat'])
        p = Rh.T @ (np.asarray(r['part_pos_mm'], float) - np.asarray(r['hand_pos_mm'], float))
        dmm = float(np.linalg.norm(p - p0))
        Rrel = Rh.T @ part_loss._rot_from_wxyz(r['part_quat']); Rrel0 = Rh0.T @ Rp0
        ang = float(np.degrees(np.arccos(np.clip((np.trace(Rrel0.T @ Rrel) - 1) / 2, -1, 1))))
        st = out.setdefault(r.get('stage'), dict(max_mm=0., max_deg=0., t0=float(r['t']), t1=float(r['t'])))
        st['max_mm'] = max(st['max_mm'], dmm)
        st['max_deg'] = max(st['max_deg'], ang)
        st['t1'] = float(r['t'])
    return {k: dict(max_mm=round(v['max_mm'], 2), max_deg=round(v['max_deg'], 2), t0=round(v['t0'], 4), t1=round(v['t1'], 4))
            for k, v in out.items()}


def standoff_summary(bench):
    """DEVELOPMENT (--standoff-raise, NOTES 39bl): the outcome record. Truth fields are evaluation labels; the policy-side
    fields (monitor, walk status, leg odometry) are what the stop rule and the step used."""
    rows = bench.standoff_log or []
    st = bench.standoff or {}
    walk = st.get('walk') or {}
    rack = bench.rack_log or []
    def base_at(i):
        r = rows[i]
        return np.asarray(r['base'], float)
    def yaw_of(i):
        return _yaw_deg_of(rows[i]['base'][3:7])
    idx = lambda pred: [i for i, r in enumerate(rows) if pred(r)]
    raise_i = idx(lambda r: r['stage'] == 'raise trim')
    hold_i = idx(lambda r: r['stage'] == 'step hold')
    out = dict(M_m=st.get('M'), plan_base_used=st.get('plan_base_used'), exec_base_start=st.get('exec_base_start'),
               nav_abort=None if getattr(bench, "stand", None) is None else bench.stand.abort,
               monitor=dict(baseline=None if bench.loss_mon is None else bench.loss_mon.baseline,
                            active=None if bench.loss_mon is None else bench.loss_mon.active,
                            inactive_reason=None if bench.loss_mon is None else bench.loss_mon.inactive_reason,
                            t_lost=None if bench.loss_mon is None else bench.loss_mon.t_lost),
               abort=bench.standoff_abort, walk=walk, dmin_part_rack_mm=st.get('dmin_part_rack_mm'),
               dmin_sampling_ms=STANDOFF_LOG_TICKS, inhand=_inhand_by_stage(rack))
    if raise_i and rows:
        a, b = raise_i[0], raise_i[-1]
        out['base_change_raise'] = dict(xy_mm=round(1e3 * float(np.linalg.norm(base_at(b)[:2] - base_at(a)[:2])), 2),
                                        dx_mm=round(1e3 * float(base_at(b)[0] - base_at(a)[0]), 2),
                                        dy_mm=round(1e3 * float(base_at(b)[1] - base_at(a)[1]), 2),
                                        dyaw_deg=round(yaw_of(b) - yaw_of(a), 3))
    if hold_i and rows:
        a, b = hold_i[0], hold_i[-1]
        out['base_change_last3s'] = dict(dx_mm=round(1e3 * float(base_at(b)[0] - base_at(a)[0]), 2),
                                         dy_mm=round(1e3 * float(base_at(b)[1] - base_at(a)[1]), 2),
                                         dyaw_deg=round(yaw_of(b) - yaw_of(a), 3))
    if rows:
        last = rows[-1]
        b = np.asarray(last['base'], float)
        tgt = np.array([float(DOCK_BASE[0]) - STANDOFF_PRESENT_DR, float(DOCK_BASE[1])])   # present insert stand (x -0.45, y 0.0725)
        out['base_error_vs_present_stand_end'] = dict(dx_mm=round(1e3 * float(b[0] - tgt[0]), 2), dy_mm=round(1e3 * float(b[1] - tgt[1]), 2),
                                                       dyaw_deg=round(_yaw_deg_of(b[3:7]), 3), t=last['t'])
        out['pelvis_z_min_mm'] = round(1e3 * min(float(r['base'][2]) for r in rows), 1)
        odo_rows = [r for r in rows if r.get('odo') is not None]
        if len(hold_i) >= 2 and odo_rows:
            h0 = next((r for r in rows if r['stage'] == 'step hold'), None)
            if h0 is not None and h0.get('odo') is not None and rows[-1].get('odo') is not None:
                od = np.asarray(rows[-1]['odo'][:2], float) - np.asarray(h0['odo'][:2], float)
                tr = np.asarray(rows[-1]['base'][:2], float) - np.asarray(h0['base'][:2], float)
                out['leg_odometry_error_last3s_mm'] = round(1e3 * float(np.linalg.norm(od - tr)), 2)
    cont = {}
    for r in rack:
        s_ = r.get('stage')
        c = cont.setdefault(s_, dict(part_rack_ticks=0, hand_rack_ticks=0))
        c['part_rack_ticks'] += int(bool(r.get('part_rack')))
        c['hand_rack_ticks'] += int(bool(r.get('hand_rack_cons')))
    out['contact_ticks_by_stage'] = cont
    if bench.hp_evid:
        out['part_hand_contact_last_tick'] = bool(bench.hp_evid[-1][2])
    if rack and any('hand_quat' in r for r in rack):
        ih = part_loss.in_hand_events(rack)
        out['in_hand_150mm_lost'] = ih.get('lost')
    return out


def _stop_skill(sk):
    """DEVELOPMENT (--standoff-raise): end the skill's primitive with zero twist. The stand keeps running on SONIC (balancing);
    no static joint hold is switched in while the robot may still be moving."""
    sk.prim = None
    sk.mode = 'done'


GUARD_EVERY = 100      # DEVELOPMENT (NOTES 39bv amend. 2): guard evaluation every 100 ticks (100 ms at 1 kHz)


def _T_from_pose7(p):
    """4x4 from (xyz, wxyz)."""
    T = np.eye(4)
    p = np.asarray(p, float)
    T[:3, :3] = Rotation.from_quat([p[4], p[5], p[6], p[3]]).as_matrix()
    T[:3, 3] = p[:3]
    return T


def _pose7_from_T(T):
    q = Rotation.from_matrix(T[:3, :3]).as_quat()
    return np.r_[T[:3, 3], q[3], q[0], q[1], q[2]]


def _guard_eval(self, t, planned=None, order=None):
    """DEVELOPMENT (NOTES 39bv amend. 2): policy-side prediction. Base = the planner's plan base composed with the planted
    estimator's change since the capture (no truth). Hand = FK of that base and the SENSED joints; part = hand times the
    policy in-hand estimate. Clearance is logged only; the freeze uses the hand departure and the speed (base_comp)."""
    cap = _T_from_pose7(self.base_comp.plan['base'])
    now = _T_from_pose7(self.planted.pose7(self.stand.imu))
    if self.plan_base is None:
        raise ValueError('guard needs the plan base the raise was planned from (self.plan_base)')
    plan_T = _T_from_pose7(self.plan_base)
    base_pred = plan_T @ np.linalg.inv(cap) @ now
    gd = self.guard_scratch
    gd.qpos[:7] = _pose7_from_T(base_pred)
    gd.qpos[7:50] = np.asarray(self.d.qpos[7:50], float)
    mj.mj_kinematics(self.m, gd)
    wrist = self.m.body('right_wrist_yaw_link').id
    Tw = np.eye(4)
    Tw[:3, 3] = gd.xpos[wrist]
    Tw[:3, :3] = gd.xmat[wrist].reshape(3, 3)
    Tpart = Tw @ self.guard_in_hand
    adr = self.part_adr
    gd.qpos[adr:adr + 3] = Tpart[:3, 3]
    gd.qpos[adr + 3:adr + 7] = _pose7_from_T(Tpart)[3:]
    mj.mj_kinematics(self.m, gd)
    pg, rg = self.guard_geoms
    dmin = min((float(mj.mj_geomDistance(self.m, gd, g1, g2, STANDOFF_DIST_MAX_M, np.zeros(6))) for g1 in pg for g2 in rg),
               default=STANDOFF_DIST_MAX_M)
    ph = None
    if planned is not None:
        # NOTES 39by (rehearsal): the planned hand pose in the guard's frame (plan base) with the planned posture
        q43 = np.zeros(self.m.nq - 7)
        for a_ in range(self.m.nu):
            q43[order[a_]] = planned[a_]
        ph = self.base_comp.planned_hand(self.plan_base, q43, t)
    self.base_comp.guard_update(t, 1e3 * dmin, Tw[:3, 3], plan_hand_pos=ph)


Bench.guard_eval = _guard_eval


def raise_hold_segments(segs, hold_s):
    """DEVELOPMENT (NOTES 39br task B, --raise-hold-s): the plan cut after 'raise trim', then a hold of hold_s seconds at
    the raised posture. No walk and no insert. The hold is held at the last raise sample."""
    if not segs or segs[0][0] != 'raise trim':
        raise ValueError('raise hold: the plan does not start with raise trim (got %s)' % (segs[0][0] if segs else None))
    raise_seg = segs[0]
    a_last = np.asarray(raise_seg[2], float)[-1:]
    f_last = np.asarray(raise_seg[3], float)[-1:]
    return [raise_seg, ('step hold', float(hold_s), np.repeat(a_last, 2, 0), np.repeat(f_last, 2, 0))]


def raise_guard_verdict(distances_m, limit_mm=RAISE_GUARD_LIMIT_MM):
    """DEVELOPMENT (NOTES 39br task B): accept the raise only if its part-to-rack minimum over the raise samples is at least
    limit_mm. distances_m: one part-to-rack distance per raise sample, metres."""
    vals = [1e3 * float(v) for v in distances_m]
    if not vals:
        return dict(ok=False, min_mm=None, n=0, limit_mm=limit_mm, reason='no raise samples')
    if not all(np.isfinite(v) for v in vals):
        return dict(ok=False, min_mm=None, n=len(vals), limit_mm=limit_mm, reason='non-finite part-rack distance (refused)')
    mn = min(vals)
    if mn >= 1e3 * 0.0499:
        # the distance query is capped at PART_QUERY_M (50 mm): a value of 50 means 50 mm or more
        return dict(ok=bool(mn >= limit_mm), min_mm=round(mn, 2), n=len(vals), limit_mm=limit_mm, capped=True,
                    reason='part-rack minimum >= %.0f mm (query cap) over %d raise samples, limit %.0f mm' % (mn, len(vals), limit_mm))
    return dict(ok=bool(mn >= limit_mm), min_mm=round(mn, 2), n=len(vals), limit_mm=limit_mm,
                reason='part-rack minimum %.1f mm over %d raise samples, limit %.0f mm' % (mn, len(vals), limit_mm))


def raise_guard_record(base, segs, plan_planner):
    """DEVELOPMENT (NOTES 39br task B): the raise guard evaluated at the executed (actual) base. A planner is built at that
    base with the plan's in-hand transform, and the part-to-rack distance is taken at each raise sample (planner geometry;
    the same clearance query as the plan). Planning only: nothing is executed here."""
    from .insert_plan import InsertPlanner as _IP
    P = _IP(ROOT, 'D01', np.asarray(base, float), torso_align=np.array([-0.2, 0., 0.]),
            torso_end=np.array([0.85, 0.30, 0.40]), part_id='part1')
    P.set_in_hand(np.asarray(plan_planner.T_wp, float))
    samples = np.asarray(segs[0][2], float)
    dists = []
    base7 = np.asarray(base, float)
    if not np.isfinite(base7).all() or not np.isfinite(samples).all():
        return dict(ok=False, min_mm=None, n=len(samples), limit_mm=RAISE_GUARD_LIMIT_MM,
                    reason='non-finite guard base or raise samples (refused)')
    for q in samples:
        qf = np.zeros(50)
        qf[:7] = base7            # the pelvis pose: the FK of the hand is relative to it (review blocker, NOTES 39br task B)
        qf[7:50] = q
        dists.append(P._clearance_in_hand(qf)[0])
    return raise_guard_verdict(dists)


def standoff_segments(bench, segs, M):
    """DEVELOPMENT (--standoff-raise, NOTES 39bl): the plan cut after 'raise trim' (the present-stand raise, executed from the
    stand-off base), then the step in with the part held, then the 3 s hold. Nothing after the raise is planned or run."""
    if not segs or segs[0][0] != 'raise trim':
        raise ValueError('standoff: the plan does not start with raise trim (got %s)' % (segs[0][0] if segs else None))
    raise_seg = segs[0]
    a_last = np.asarray(raise_seg[2], float)[-1:]
    f_last = np.asarray(raise_seg[3], float)[-1:]
    if getattr(bench, 'char', None) is not None and bench.char['at'] == 'pre':
        # DEVELOPMENT (NOTES 39bq control): the command from the stand before the raise (arms at the first raise sample), no raise
        a_first = np.asarray(raise_seg[2], float)[:1]
        f_first = np.asarray(raise_seg[3], float)[:1]
        keep = [('char-pre', float(M), a_first, f_first),
                ('step hold', STANDOFF_HOLD_S, np.repeat(a_first, 2, 0), np.repeat(f_first, 2, 0))]
        if bench.standoff is not None:
            bench.standoff['raise_samples'] = 0
        return keep
    keep = [raise_seg,
            ('walk-in', float(M), a_last, f_last)]
    if getattr(bench, "servo", None) is None:      # the servo (--stand-servo) holds for its own 6 s after the last move
        keep.append(('step hold', STANDOFF_HOLD_S, np.repeat(a_last, 2, 0), np.repeat(f_last, 2, 0)))
    if bench.standoff is not None:
        bench.standoff['raise_samples'] = int(len(raise_seg[2]))
    return keep


def run_variant(planner, segments, q_hold, T_truth, dest, slots, label, candidate, rest_fn=None, corr=False,
                limp=False, push_fn=None, post_fn=None, push_cap=PUSH_CAP_RAD, sep_fn=None, err_mm=(0., 0., 0.),
                trace_part=False, pad_log=False, exec_base=None, trace_from=None, log_rack=False, stall_detect=False, stall_thresh=STALL_LEG_RAD, stall_ticks=STALL_TICKS,
                stand_fn=None, warm=None, base_comp=False, wide_bounds=False, tilt_trace=False, live_ref=False, support=None,
                grip_off=None, comp_stages=None, reest_fn=None, standoff=None, bounds=None, use_waist=True, guard=False,
                guard_in_hand=None, every=20, lead_tau=0.0, waist_lp_tau=None, ref_planned=False,
                rehearsal=False, rehearsal_standoff_mm=0.0, settle_fn=None):
    """Warm start, settle and grip check, planned segments, free settle, placement score.
    standoff (DEVELOPMENT, NOTES 39bl, --standoff-raise): dict(M=stand-off distance m) or None. The segments then end with
    'walk-in' (step in with the part held) and 'step hold'; the monitor, the stand auto-hold and the evaluation log are on.
    reest_fn(bench, pending) -> pending: DEVELOPMENT (NOTES 39ae amend. 8, --milestone-reestimate). After the align-at-mouth stage a
    still hold ('reestimate hold') is queued; when it ends, reest_fn gets the remaining segments and returns the list to run.
    grip_off: DEVELOPMENT (--milestone) finger command offset (7, library closure minus measured hold); comp_stages: base-comp
    stage tuple (default BASE_COMP_STAGES).

    sep_fn(bench) -> segments: release separation, replaces the insert retract; push_fn follows it.
    push_fn(bench) -> segments: post-release push replan, called after the separation (or the retract).
    post_fn(bench) -> segments: retract and walk from the measured posture, called when the push ends (early or not).
    push_cap: arm tracking-error rise (rad) that stops the push early; the push is otherwise run in full."""
    bench = Bench(planner, q_hold, T_truth, base=exec_base)
    bench.grip_off = None if grip_off is None else motor_grip_offset(grip_off, bench.order)
    if settle_fn is not None:
        bench.gate_buf = []             # DEVELOPMENT (amend. 7 item 3): settle runs only
    if comp_stages is not None:
        bench.comp_stages = tuple(comp_stages)
    if settle_fn is not None:
        bench.comp_stages = tuple(bench.comp_stages) + ('settle hold', 'replan refused hold', 'planning hold', 'bridge', 'align at mouth')    # DEVELOPMENT (REPLAN_NOTES item B): corrected holds and the settled align
    if base_comp:
        from .base_comp import BaseComp, WIDE_POS_BOUND_M, WIDE_ROT_BOUND_RAD, POS_BOUND_M, ROT_BOUND_RAD
        pb, rb = (WIDE_POS_BOUND_M, WIDE_ROT_BOUND_RAD) if wide_bounds else (POS_BOUND_M, ROT_BOUND_RAD)
        if bounds is not None:
            pb, rb = float(bounds[0]), float(bounds[1])     # DEVELOPMENT (NOTES 39bv, --base-comp-bound-mm/-deg): (m, rad)
        bench.base_comp = BaseComp(bench.m, every=every, pos_bound=pb, rot_bound=rb, use_waist=use_waist, lead_tau=lead_tau,
                                   waist_lp_tau=waist_lp_tau,
                                   standoff=[-1e-3 * float(rehearsal_standoff_mm), 0., 0.])   # positive = away from the rack (rack at +x)   # DEVELOPMENT: needs a stand; see run()
        bench.ref_planned = bool(ref_planned)
        # DEVELOPMENT (NOTES 39by, default off): free-space rehearsal (guard re-referenced to the planned hand; reference once)
        bench.rehearsal = bool(rehearsal)
        if PLANTED_BASE is not None:
            from .planted_base import PlantedBase, PLANTED_VARIANTS
            bench.planted = PlantedBase(bench.m, **PLANTED_VARIANTS[PLANTED_BASE])
            bench.comp_stages = tuple(bench.comp_stages) + ('step hold',)   # DEVELOPMENT (39bu): the hold is corrected too
        if guard:
            if PLANTED_BASE is None or guard_in_hand is None:
                raise ValueError('--base-comp-guard needs --planted-base and the policy in-hand estimate (--no-truth-plan or a grasp estimate)')
            coll_g = [g for g in range(bench.m.ngeom) if (bench.m.geom_contype[g] or bench.m.geom_conaffinity[g])]
            bench.guard_geoms = ([g for g in coll_g if classify(bench.m, g) == 'part'],
                                 [g for g in coll_g if classify(bench.m, g) == 'rack'])
            bench.guard_in_hand = np.asarray(guard_in_hand, float).copy()
            bench.guard_on = True
            bench.guard_scratch = mj.MjData(bench.m)
    bench.live_ref = bool(live_ref)
    if tilt_trace or base_comp:
        bench.tilt_trace = []      # DEVELOPMENT: sensor-only pelvis attitude and leg odometry, every 0.1 s, all stages
    bench.warm = warm
    bench.stage_marks = []
    bench.hp_force = [] if trace_part else None
    bench.pad_log = [] if (trace_part and pad_log) else None
    bench.rack_log = [] if log_rack else None
    stall_cfg = None
    if stall_detect:
        stall_cfg = dict(thresh=stall_thresh, ticks=stall_ticks)
    bench.corr_on = bool(corr)
    bench.limp = bool(limp)
    if standoff is not None:
        # DEVELOPMENT (--standoff-raise): the live loss monitor, the evaluation log and the part-rack minimum (truth)
        m_ = bench.m
        # collision geoms only (contype or conaffinity set): the part's non-colliding skin and the decorative rack geoms are out
        coll_ = [g for g in range(m_.ngeom) if (m_.geom_contype[g] or m_.geom_conaffinity[g])]
        pg_ = [g for g in coll_ if classify(m_, g) == 'part']
        rg_ = [g for g in coll_ if classify(m_, g) == 'rack']
        bench.geom_pairs = (pg_, rg_)
        bench.loss_mon = part_loss.LiveLossMonitor()
        bench.standoff_log = []
        bench.standoff = dict(standoff, dmin_part_rack_mm=dict(mm=1e3 * STANDOFF_DIST_MAX_M, t=None, stage=None), walk=None,
                              exec_base_start=[float(v) for v in bench.base[:3]])
        if standoff.get('servo') is not None:
            bench.servo = dict(standoff['servo'])          # DEVELOPMENT (--stand-servo, NOTES 39bo)
        if standoff.get('char') is not None:
            bench.char = dict(standoff['char'])            # DEVELOPMENT (--char-cmd, NOTES 39bq)
    bench.reset()
    d, m = bench.d, bench.m
    body = m.body(BENCH_PART).id
    com_w = d.xpos[body] + d.xmat[body].reshape(3, 3) @ planner.com
    arm_q = d.qpos[:50].copy()
    arm_q[-7:] = planner.closed_posture(candidate)   # commanded closure, as the planner's hold posture
    hold_a, hold_f = planner.arm.bank(np.asarray([arm_q]), [planner.mass], [com_w])
    times, poses = [], []
    stand_info = None
    if stand_fn is not None:
        # DEVELOPMENT (--stand): the SONIC stand (and the level gate) before the settle; returns the stand record.
        stand_info = stand_fn(bench, hold_a, hold_f, times, poses)
        if standoff is not None and bench.stand is not None:
            bench.stand.auto_hold = True           # DEVELOPMENT (--standoff-raise): stop-and-hold on a navigation stage failure
        if isinstance(stand_info, dict) and stand_info.get('hold') is not None:
            # the stand may own its posture hold (sonic_only carry arm): the settle must hold the same posture
            hold_a, hold_f = stand_info.pop('hold')
    settle = bench.run('settle', SETTLE_S, np.repeat(hold_a, 2, 0), np.repeat(hold_f, 2, 0), times, poses)
    if settle['grip_min'] is None or settle['grip_min'] < GRIP_MIN_N_M:
        return dict(label=label, placed=False, failed=['grip check before motion'], grip_before=settle['grip_min'],
                    log=bench.log, **({} if stand_info is None else dict(stand=stand_info)))
    if callable(segments):
        # plan after the stand (measured base): segments(bench, stand_info) -> segments
        segments = segments(bench, stand_info)
    if bench.base_comp is not None and bench.stand is not None:
        # plan time: the sensor base the path was planned against (snapshot taken with the measured base, else now)
        snap = (stand_info or {}).get('base_snapshot') if isinstance(stand_info, dict) else None
        if snap is not None:
            bench.base_comp.capture(snap['t'], snap['quat'], snap['odo'])
        else:
            bench.base_comp.capture(float(bench.d.time), bench.stand.imu.copy(), _odo_xy(bench.stand))
    pending = list(segments)
    replans = 0
    reest_armed = False      # DEVELOPMENT (NOTES 39ae amend. 8): the re-estimate hold is queued once, after align at mouth
    last_a = last_f = None
    rel_start, pre_push, settle_hand_ticks = None, None, None
    stop_rep = []
    push_rep = dict(fail=None, x_before_mm=None, x_after_mm=None)
    while pending:
        name, seconds, angles, ff = pending.pop(0)
        n0 = len(poses)
        bench.stage_marks.append((name, n0))
        if name in ('walk-in', 'char-pre'):
            # DEVELOPMENT (--standoff-raise): the step in with the part held (its own loop of 0.1 s chunks, see Bench.walk_in).
            # Any walk end other than 'done' goes straight to the stop hold (the walk's abort path holds the legs).
            if bench.char is not None:
                bench.char_in(angles, ff, times, poses)       # DEVELOPMENT (--char-cmd, NOTES 39bq): characterisation command
            elif bench.servo is not None:
                bench.servo_in(angles, ff, times, poses)      # DEVELOPMENT (--stand-servo, NOTES 39bo): closed-loop step, hold included
            else:
                bench.walk_in(seconds, angles, ff, times, poses)
            if bench.standoff_abort is not None or bench.standoff['walk'].get('status') != 'done':
                pending = [('stop hold', STANDOFF_HOLD_S, np.repeat(np.asarray(angles, float)[-1:], 2, 0),
                            np.repeat(np.asarray(ff, float)[-1:], 2, 0))]
            continue
        if name == 'release':
            rel_start = n0
        if name == 'push':
            push_rep['x_before_mm'] = round(1e3 * trailing_end_x(bench.verts, poses[-1]), 2)     # evaluator only
        push_trig = name == 'push' and push_fn is not None      # the force cap belongs to the replan only
        appr_log = name == 'push approach' and push_fn is not None   # free motion: arm error logged, never stops
        sup_det = SupportDetector(support['w'], residual=SUPPORT_RESIDUAL) if (name == 'set-down' and support is not None) else None
        rec = bench.run(name, seconds, angles, ff, times, poses, trigger=(name == 'lower' or push_trig or appr_log),
                        trace=(name in ('lower', 'release')),
                        thresh=(push_cap if push_trig else (1e3 if appr_log else TRIG_ARM_RAD)),
                        stall=(stall_cfg if (name == 'insert' and stall_cfg is not None) else None),
                        support=sup_det)
        if settle_fn is not None and name == 'align at mouth' and getattr(bench, 'stop_after_align', False) and bench.freeze_stop is None:
            # DEVELOPMENT (amend. 11, diagnostic): the run stops at the end of align (the rest of the plan is held, no insert)
            bench.freeze_stop = dict(t=round(float(bench.d.time), 4), stage=name, u=1.0, reason='stop after align (amend. 11 diagnostic)', kind='stop_align')
            if bench.stand is not None:
                bench.settle_rec['sonic_ref_tq_at_stop'] = np.round(np.asarray(bench.stand.ref_tq, float), 5).tolist()
        if settle_fn is not None and bench.freeze_stop is not None and not getattr(bench, 'replan_stopped', False):
            # DEVELOPMENT (REPLAN_NOTES amend. 7): the freeze stopped the trajectory; the rest of the plan is dropped and the
            # last composed command is held (closed grip, correction latched) for the refused-hold stage
            pending = freeze_stop_hold(bench, ff)
            continue
        if standoff is not None and bench.standoff_abort is not None and name != 'stop hold':
            # DEVELOPMENT (--standoff-raise): stop on a monitor trip. Legs keep the SONIC stand (zero twist; no static joint hold);
            # arms and fingers hold the sensed posture (closure command kept). The rest of the plan (walk) is dropped.
            if bench.stand is not None:
                _stop_skill(bench.stand.nav.skill)
            now_ = np.asarray(bench.d.qpos[7:50][bench.order], float)
            now_[-7:] = np.asarray(angles[-1], float)[-7:]
            pending = [('stop hold', STANDOFF_HOLD_S, np.stack([now_, now_]), np.stack([ff[-1], ff[-1]]))]
        if name == 'push approach':
            push_rep['approach_arm_excess_max'] = rec.get('arm_err_excess_max')
        if name == 'push':
            push_rep['x_after_mm'] = round(1e3 * trailing_end_x(bench.verts, poses[-1]), 2)      # evaluator only
            push_rep['stopped_early_by_cap'] = rec.get('trigger_tick') is not None
            push_rep['arm_err_excess_max'] = rec.get('arm_err_excess_max')
        if name == 'settle':
            # truth contact count, report only (the stop/go gate below uses the planner's view of the measured posture)
            settle_hand_ticks = rec['hand_rack_ticks']
        last_a, last_f = angles[-1], ff[-1]
        if name == 'set-down' and sup_det is not None:
            # supported release: hold at the posture the arm reached (no release opening). Support detected or not, the
            # fingers stay closed; a timeout is logged as support_fail and the part is held, never opened.
            rec['support_fail'] = sup_det.tripped is None
            rec['support_trace'] = [[round(t_, 4), round(v_, 4)] for t_, v_ in sup_det.trace]
            rec['support_ref_arm'] = np.round(sup_det.ref, 4).tolist()
            # hold at the trip tick's planned command and feedforward (the support load is kept); with no trip (timeout) the
            # planned set-down end is held, the part still carrying its weight. Fingers stay at the set-down closure.
            if rec.get('support_trip') is not None:
                hold_cmd = np.asarray(rec['support_trip_cmd'], float)
                hold_ff = np.asarray(rec['support_trip_ff'], float)
            else:
                hold_cmd = np.asarray(angles[-1], float).copy()
                hold_ff = np.asarray(ff[-1], float).copy()
            hold_cmd = hold_cmd.copy(); hold_cmd[-7:] = np.asarray(angles[-1], float)[-7:]
            pending = [('hold', support.get('hold_s', 2.0), np.stack([hold_cmd, hold_cmd]), np.stack([hold_ff, hold_ff]))]
        if rec.get('stall_trip') is not None:
            # ABORT: stop the insert, hold the part at the sensed posture, back out to the insert start posture.
            # The release and retract that followed are dropped (the part is not placed in this run).
            # the bench adds the correction offset to every command; the abort postures are planned postures, so remove it
            off = np.asarray(bench.off, float) if bench.corr_on else np.zeros(len(angles[0]))
            now = np.asarray(bench.d.qpos[7:50][bench.order], float) - off
            now[-7:] = np.asarray(angles[-1], float)[-7:]     # keep the finger closure command (grip), not the sensed fingers
            pending = [('stall hold', 0.3, np.stack([now, now]), np.stack([ff[-1], ff[-1]])),
                       ('stall backout', 2.0, np.stack([now, np.asarray(angles[0], float) - off]), np.stack([ff[-1], ff[0]]))]
            rec['stall_abort'] = True
        if rec.get('delta_arm') is not None:
            # the arm met the floor early: the rest of the plan is shifted so the arm holds the measured posture
            shift = np.zeros(len(angles[0]))
            shift[ARM] = np.asarray(rec['delta_arm'])
            pending = [(a, b, np.asarray(c, float) + shift, d_) for a, b, c, d_ in pending]
            rec['shift_applied'] = True
        if name == 'insert' and bench.corr_on and STOP_REPLAN and not rec.get('stall_trip'):
            # stop replan: re-measure in the hand at the stop and shift the rest of the wrist reference onto the line
            stop_rep.append(bench.stop_replan(bench.d.qpos[7:50][bench.order], bench.in_hand()))
        if name == 'settle':
            # the gate reads the measured stream: truth pose plus a constant labelled stand-in bias (err_mm), so still,
            # tilt and lean are truth-equivalent; the hand clearance is read from the sensed posture (planner geometry).
            # Truth (poses) is used below only for the evaluator's place_eval record, never for the stop/go decision.
            P_s = np.asarray(poses[n0:]).copy()
            P_s[:, :3] += np.asarray(err_mm, float) * 1e-3
            # measured stream (stand-in): the planner's hand-to-rack clearance at the sensed posture, not contact data
            settle_hand_clear_mm = 1e3 * float(planner._hand_rack(bench.d.qpos[:50].copy()))
            disp = 1e3 * float(np.linalg.norm(P_s[-1, :3] - P_s[0, :3]))
            tilt = float(np.degrees(2 * np.arccos(min(1., abs(float(np.dot(P_s[0, 3:7], P_s[-1, 3:7])))))))
            T_w = np.asarray(times[rel_start:])
            P_w = np.asarray(poses[rel_start:]).copy()
            P_w[:, :3] += np.asarray(err_mm, float) * 1e-3
            pre = score(bench.verts, T_w, P_w, dest, list(slots.values()), robot_touching=False, warnings=0)
            truth_pre = score(bench.verts, np.asarray(times[rel_start:]), np.asarray(poses[rel_start:]), dest,
                              list(slots.values()), robot_touching=False, warnings=0)
            pre_push = dict(disp_mm=round(disp, 2), tilt_deg=round(tilt, 2), truth_place_eval_report_only={k: truth_pre[k] for k in ('mouth_setback_mm', 'lean_side') if k in truth_pre}, place_eval={
                k: v for k, v in pre.items() if isinstance(v, (bool, int, float, str, type(None)))})
            # pre-push gate (redefined): correct opening (place_eval), resting on the floor (lowest vertex within
            # GATE_FLOOR_MM of the slot floor), still during the settle, and the hand clear of the rack during it.
            # 'inside' is not gated: the push is what moves the part to the setback. The 26-37 deg states seen before
            # were tail drops (trailing pad off the floor edge), not the 15.6 deg wall lean; the gate is the pad condition.
            Rp = mj_quat_to_mat(P_s[-1, 3:7])
            lean_roll_deg = float(Rotation.from_matrix(Rp @ REF_ROT.T).as_euler('xyz', degrees=True)[0])
            wv = bench.verts @ Rp.T + P_s[-1, :3]
            zmin = float(wv[:, 2].min())
            # resting: the lowest vertex over the slot floor (x beyond the mouth) sits on the floor. A protruding
            # end that droops outside the mouth is not support; it is recorded below.
            over = wv[wv[:, 0] >= float(dest['pos'][0]), 2]     # the true mouth plane (scene), not the estimate
            zmin_floor = float(over.min()) if over.size else None
            # both support pads over the floor: the trailing pad (bottom-face point with the smallest x) at x >= +5 mm
            # trailing support pad: the lowest vertices within TAIL_BAND_M of the trailing end (not the whole part, so a
            # nose-down pitch does not make the leading end the bottom). Stand-in: P_s is the measured stream (truth plus
            # the constant err_mm bias), so this is truth-free only once the pose comes from a real estimator.
            tail_w = wv[wv[:, 0] <= float(wv[:, 0].min()) + TAIL_BAND_M]
            pad_low = tail_w[:, 2] < float(tail_w[:, 2].min()) + 0.002
            pad_x = float(tail_w[pad_low, 0].min())
            elev_deg = float(np.degrees(np.arcsin(np.clip(Rp[2, 0], -1, 1))))
            ok = {'correct_opening': bool(pre.get('correct_opening')),
                  'resting': zmin_floor is not None and abs(zmin_floor - planner.floor_z) * 1e3 <= GATE_FLOOR_MM,
                  'still': disp <= PRE_PUSH_MM,
                  'both_pads_over_floor': pad_x >= float(dest['pos'][0]) + PAD_OVER_M,
                  'tilt_bounded': abs(lean_roll_deg) <= PRE_PUSH_TILT_DEG and abs(elev_deg) <= PRE_PUSH_TILT_DEG,
                  # planner view: hand-to-rack clearance of the sensed (encoder) posture at the end of the settle
                  'hand_clear': settle_hand_clear_mm >= 0.}
            pre_push.update(gate=ok, settle_rot_deg=round(tilt, 2), lean_roll_deg=round(lean_roll_deg, 2),
                            trailing_pad_x_mm=round(1e3 * pad_x, 2), long_axis_elev_deg=round(elev_deg, 2),
                            lowest_over_floor_mm=None if zmin_floor is None else round((zmin_floor - planner.floor_z) * 1e3, 2),
                            lowest_any_mm=round((zmin - planner.floor_z) * 1e3, 2),
                            settle_hand_clear_mm=round(settle_hand_clear_mm, 2),
                            settle_hand_rack_ticks_truth_report_only=settle_hand_ticks)
            pre_push['whole_part_lowest_mm'] = round(1e3 * (float(wv[:, 2].min()) - planner.floor_z), 2)   # report only
            below = wv[wv[:, 2] < planner.floor_z - 1e-3]      # evaluator diagnostic: vertices under the floor top
            pre_push['below_floor'] = dict(n=int(below.shape[0]),
                                           x_mm=None if not below.size else [round(1e3 * float(below[:, 0].min()), 1),
                                                                              round(1e3 * float(below[:, 0].max()), 1)],
                                           y_mm=None if not below.size else [round(1e3 * float(below[:, 1].min()), 1),
                                                                              round(1e3 * float(below[:, 1].max()), 1)])
            pre_push['stable'] = all(ok.values())
            if not pre_push['stable']:
                pending = []     # gate failed: no push, the plan stops here
            elif sep_fn is not None:
                try:
                    pending = sep_fn(bench)   # release separation replaces the insert retract
                except Unreachable as exc:
                    push_rep['fail'] = 'separate: %s' % exc
                    pending = []
        if name == ('separate' if sep_fn is not None else 'retract') and push_fn is not None:
            # post-release push replan, after the retract: the part pose is re-measured where the retract left it
            try:
                pending = push_fn(bench)
            except Unreachable as exc:
                push_rep['fail'] = 'push plan: %s' % exc
                pending = []
        if name == 'push' and post_fn is not None:
            # retract and walk planned from the measured posture after the push (early stop or full)
            try:
                pending = post_fn(bench)
            except Unreachable as exc:
                push_rep['fail'] = 'after push: %s' % exc
                pending = []
        if push_rep['fail'] is not None and not pending and name in ('push', 'retract', 'separate'):
            # the free settle must hold where the arm is, not at the planned push end (which would bypass the cap)
            last_a = bench.d.qpos[7:50][bench.order].copy()
            last_f = np.zeros_like(last_a)
        if name == 'raise trim' and rest_fn is not None and replans < REPLAN_MAX:
            # closed loop: after each raise, re-measure and plan the rest from the measured posture and in-hand
            # pose. The second re-measure matters: the in-hand pose moves (slips ~8 mm) during the replanned raise.
            pending = rest_fn(bench)
            bench.plan_base = None      # DEVELOPMENT (39ae amend. 7): a replanned rest is not made at the gate base; no world_plan_mm after it
            replans += 1
        if name == 'raise trim' and settle_fn is not None:
            # DEVELOPMENT (REPLAN_NOTES item B, --settle-replan): hold at the raise end with the correction on (the hold command
            # and feed-forward of the raise end), then settle_fn replans the rest from the settled base at the hold end
            bench.reest_prev_cmd = np.asarray(angles[-1], float)
            bench.reest_prev_ff = np.asarray(ff[-1], float)
            pending[0:0] = [('settle hold', float(SETTLE_REPLAN_S), np.repeat(np.asarray([angles[-1]], float), 2, 0),
                             np.repeat(np.asarray([ff[-1]], float), 2, 0))]
        if name == 'settle hold' and settle_fn is not None:
            pending = settle_fn(bench, pending)
        capture_raise_rate(bench, name, angles, seconds, reest_fn)
        if name == 'align at mouth' and reest_fn is not None and not reest_armed:
            # DEVELOPMENT (NOTES 39ae amend. 8): hold still at the align command, then the re-estimate runs at the hold end
            reest_armed = True
            bench.reest_prev_cmd = np.asarray(angles[-1], float)     # the hold command, for the continuity record
            n_st = int(getattr(reest_fn, 'stages', 1))
            # DEVELOPMENT (NOTES 39be part 3): the hold feed-forward is kept for every reestimate path (a refused replan holds it)
            bench.reest_prev_ff = np.asarray(ff[-1], float)
            # DEVELOPMENT (NOTES 39ae amend. 9, --milestone-reestimate-fuse): with n_st > 1 the hold is cut into 0.1 s stages with
            # the same command, so that frames are captured at their own ticks; the transition needs the hold feedforward
            # and the align-stage rate reference (the bench's planned rate, not a new constant).
            hold_stages = [('reestimate hold', REESTIMATE_HOLD_S / n_st, np.repeat(np.asarray([angles[-1]], float), 2, 0),
                            np.repeat(np.asarray([ff[-1]], float), 2, 0)) for _ in range(n_st)]
            pending[0:0] = hold_stages
        if name == 'reestimate hold' and reest_fn is not None:
            pending = reest_fn(bench, pending)
    if last_a is None:
        # no segment was planned (e.g. the level gate timed out, or a sonic_only stand): hold the settle posture and
        # feedforward (the stand's own hold when it has one). Without this the free settle target is None -> NaN ctrl
        # on actuators 12..42 (found 2026-12-21).
        last_a, last_f = np.asarray(hold_a, float)[-1].copy(), np.asarray(hold_f, float)[-1].copy()
    bench.stage_marks.append(('free settle', len(poses)))
    bench.run('free settle', FREE_SETTLE_S, np.repeat([last_a], 2, 0), np.repeat([last_f], 2, 0), times, poses)
    T, P = np.asarray(times), np.asarray(poses)
    robot_touching = bool(bench.contacts()['part_robot'] > 0)
    warnings = int(sum(d.warning[i].number for i in range(len(d.warning)))) - bench.warn0
    res = score(bench.verts, T, P, dest, list(slots.values()), robot_touching=robot_touching, warnings=warnings)
    if pre_push is not None and not pre_push.get('stable', True):
        res['failed'] = list(res.get('failed', [])) + ['pre-push stability']
        res['placed'] = False
    res.update(label=label, grip_before=settle['grip_min'], robot_touching=robot_touching, pre_push=pre_push,
               part_rack_ticks=sum(r['part_rack_ticks'] for r in bench.log),
               hand_rack_ticks=sum(r['hand_rack_ticks'] for r in bench.log),
               part_other_ticks=sum(r['part_other_ticks'] for r in bench.log),
               part_robot_ticks=sum(r['part_robot_ticks'] for r in bench.log),
               finger_tau_peak=max((r.get('finger_tau_peak', 0.) for r in bench.log), default=0.),
               finger_sat_ticks=sum(r.get('finger_sat_ticks', 0) for r in bench.log),
               part_lost=part_loss.part_lost_record(bench.hp_evid, end_stages=part_loss.RELEASE_START_STAGES),
               part_lost_pre_insert=part_loss.part_lost_record(bench.hp_evid),   # DEVELOPMENT (NOTES 39bk): old window
               segments=bench.log, replan=getattr(bench, 'replan', None), stop_replan=stop_rep)
    if bench.left_on:
        res['left_arm'] = bench.left_log                             # DEVELOPMENT (REPLAN_NOTES item A): left-arm record
    if bench.settle_rec is not None:
        res['settle_replan'] = bench.settle_rec                      # DEVELOPMENT (REPLAN_NOTES item B): replan record
        if bench.gate_buf:
            # DEVELOPMENT (amend. 7 item 3): planted-foot pose per tick (every 10th tick, evaluation record; the gate reads every tick)
            bench.settle_rec['base_comp_cap_joint_log'] = list(getattr(bench.base_comp, 'cap_joint_log', []) or [])
            bench.settle_rec['planted_pose7_every10'] = [[round(e[0], 4), np.round(e[1], 5).tolist(), e[2]] for e in bench.gate_buf[::10]]
            if bench.gate is not None:
                bench.settle_rec['gate'] = {k: v for k, v in bench.gate.items() if k != 'capture_pose'}
    if REHEARSAL_END_INSERT:
        # DEVELOPMENT (REPLAN_NOTES item C): a rehearsal never counts as a placement; the diagnostic label is kept with it
        res['placed'] = False
        res['rehearsal'] = dict(end='insert', diagnostic=bool(RACK_NONCOLLIDE),
                                label=REHEARSAL_LABEL if RACK_NONCOLLIDE else 'rehearsal path to end of insert (no set-down, release or retract)',
                                rack_contact_counters_invalid=bool(RACK_NONCOLLIDE))
    if reest_fn is not None:
        res['reestimate'] = getattr(bench, 'reest_record', None)     # DEVELOPMENT (NOTES 39ae amend. 8); None if align never ran
        if isinstance(res['reestimate'], dict) and res['reestimate'].get('stopped'):
            # DEVELOPMENT (NOTES 39be part 3): a refused replan is the outcome; no insert ran
            res['replan_stopped'] = True
            res['placed'] = False
            res['failed'] = list(res.get('failed') or []) + ['replan refused: stop and hold, no insert']
    if (isinstance(res.get('part_lost'), dict) and res['part_lost'].get('lost') is True) or \
            (isinstance(res.get('part_lost_pre_insert'), dict) and res['part_lost_pre_insert'].get('lost') is True):
        # DEVELOPMENT (NOTES 39bj): a lost part is never a safe stop-and-hold
        res['placed'] = False
        fired = 'part_lost' if (res.get('part_lost') or {}).get('lost') is True else 'part_lost_pre_insert'
        res['failed'] = list(res.get('failed') or []) + ['part lost (%s: part-hand contact absent for 50 ticks or more)' % fired]
    if standoff is not None:
        res['standoff'] = standoff_summary(bench)
        res['standoff_log'] = bench.standoff_log
        fp = (bench.standoff or {}).get('walk', {}) or {}
        if getattr(bench, 'servo', None) is not None and getattr(bench, 'plan_fn', None) is not None:
            # DEVELOPMENT (--stand-servo, NOTES 39bo): planner verdict at the final pose. Planning only; the measured base is
            # the policy's final estimate (height and attitude from the stand's nominal values); the truth base is a label.
            verdict = {}
            if fp.get('final_pose_est') is not None:
                x_, y_, yaw_ = fp['final_pose_est']
                base_est = np.array([x_, y_, float(DOCK_BASE[2]), np.cos(yaw_ / 2), 0., 0., np.sin(yaw_ / 2)])
                verdict['measured'] = bench.plan_fn(base_est)
            verdict['truth_label'] = bench.plan_fn(np.asarray(bench.d.qpos[:7], float).copy())
            res['standoff']['planner_verdict'] = verdict
    if log_rack:
        res['rack_log'] = bench.rack_log
        # DEVELOPMENT (NOTES 39bj): two evaluation events from the truth rows; SHIFTED always, LOST at the 150 mm rule
        res['in_hand'] = part_loss.in_hand_events(bench.rack_log)
    if stand_info is not None:
        res['stand'] = stand_info
    if trace_part:
        res['part_trace'] = part_trace(bench, times, poses, rel_start, trace_from=trace_from)
        if bench.pad_log is not None:
            s0 = next((st for nm, st in bench.stage_marks if nm == trace_from), rel_start or 0) if trace_from is not None else (rel_start or 0)
            pl = bench.pad_log
            res['part_trace']['pads_fields'] = ['geom', 'class', 'normal_N', 'tangential_N', 'mu', 'pos_part_m', 'normal_world_into_part']
            res['part_trace']['pads'] = [[round(float(times[i]), 4), pl[i]] for i in range(s0, min(len(times), len(poses), len(bench.hp_flag)), 10)]
    if getattr(bench, 'push_fail', None) and push_rep['fail'] is None:
        push_rep['fail'] = bench.push_fail
    if sep_fn is not None:
        res['separate'] = getattr(bench, 'sep_plan', None)
    if push_fn is not None:
        res['push_replan'] = dict(push_rep, plan=getattr(bench, 'push_plan', None),
                                  after=getattr(bench, 'push_after', None))
        if push_rep['fail'] is None and not (res['push_replan']['plan'] or {}).get('gate', {}).get('approach_ok', True):
            res['push_replan']['fail'] = 'approach clearance gate'
    if bench.tilt_trace is not None:
        res['tilt_trace'] = bench.tilt_trace
        res['stab_trace_evaluator_only'] = bench.stab_trace
    if bench.base_comp is not None:
        # the clipped corrections (bounded log) and the plan time, for the record
        res['base_comp'] = dict(planted_variant=PLANTED_BASE, planted_slips=None if bench.planted is None else bench.planted.slips,
                                planted_steps=None if bench.planted is None else bench.planted.steps, log=bench.base_comp.log,
                                plan_t_s=None if bench.base_comp.plan is None else round(bench.base_comp.plan['t'], 4),
                                bound_pos_mm=round(1e3 * bench.base_comp.pos_bound, 3),
                                bound_rot_deg=round(float(np.degrees(bench.base_comp.rot_bound)), 3),
                                use_waist=bench.base_comp.use_waist, cap_log=bench.base_comp.cap_log,
                                solve_every=bench.base_comp.every, lead_tau_s=bench.base_comp.lead_tau,
                                waist_lp_tau_s=bench.base_comp.waist_lp_tau, ref_planned=bool(bench.ref_planned),
                                rehearsal=bool(bench.rehearsal), standoff_mm=[float(v) * 1e3 for v in bench.base_comp.standoff],
                                guard_on=bool(bench.guard_on), guard_freeze=bench.base_comp.freeze,
                                guard_rows=bench.base_comp.guard_rows,
                                guard_plan_base=None if not bench.guard_on else (None if bench.plan_base is None else
                                                                                  np.round(np.asarray(bench.plan_base, float), 5).tolist()))
    return res


START_JOINTS = None     # DEVELOPMENT: 43-vector of the dock start (set by --dock-start)
START_STATE = None   # DEVELOPMENT (--start-state): full engine qpos (260) restored at the start; qvel = 0; a development initial condition
PLAN_HOLD = None      # DEVELOPMENT (--pre-raise-hold): 50-vector hold posture the planner plans from
START_HAND = 'dock'     # DEVELOPMENT: --dock-start-hand dock|hold: the right hand closure from the dock state or the hold


def perturb_part(Tw, T_part, dt_mm=None, rot_deg=None):
    """Part pose in the wrist frame after a world perturbation (rotation about the part origin, then translation in
    the world frame). Used for the actual in-hand pose (DEVELOPMENT, --inhand-mm/--inhand-deg) and the estimate."""
    if dt_mm is None and rot_deg is None:
        return T_part
    Rd = Rotation.from_rotvec(np.radians(np.zeros(3) if rot_deg is None else np.asarray(rot_deg, float))).as_matrix()
    dt = (np.zeros(3) if dt_mm is None else np.asarray(dt_mm, float)) * 1e-3
    Pw = Tw @ T_part
    Pw2 = np.eye(4)
    Pw2[:3, :3] = Rd @ Pw[:3, :3]
    Pw2[:3, 3] = Pw[:3, 3] + dt
    return np.linalg.inv(Tw) @ Pw2


CLEAR_FINGERS_OVERRIDE = (lambda v: None if not v else [float(x) for x in v.split(',')])(_os_bench.environ.get('TRIM_BENCH_CLEAR_FINGERS', ''))
PLAN_BASE_OVERRIDE = (lambda v: None if not v else [float(x) for x in v.split(',')])(_os_bench.environ.get('TRIM_BENCH_PLAN_BASE', ''))


def plan_variant(root, candidate, dest, err_mm, dy=None, dz=0., squeeze=0., raise_order='pitch', mode='push',
                 z_c=1.1232, place=False, open_order='thumb_last', lean_wall=False, release_mode='open',
                 open_frac=1.0, insert_depth_m=0., part_roll_deg=0., walk_back_m=None, stop_m=None,
                 retract_reverse=False, retract_nudge_m=0., retract_nudge_dir=None, hand_part_override_mm=0., hold_run=None,
                 finger_open=None, release_order=None, est_dt_mm=None, est_rot_deg=None, plan_base=None,
                 waist_search=False, staged=False, inhand_dt_mm=None, inhand_rot_deg=None, milestone=False,
                 no_truth=False, policy_T=None):
    """Plan with the in-hand estimate = recorded truth + error (wrist frame). Returns (planner, segments, report).
    milestone (DEVELOPMENT, NOTES 39ae): the milestone plan of commit 49f02773 exactly as the ReversedRetract test makes it:
    measured closure (closed_from_hold, hold_fingers = the measured hold), PLACE_SETTINGS with squeeze 0, the D01 insert height
    and the IK restart. Needs the release flags in the environment (checked here, not defaulted).
    est_dt_mm / est_rot_deg: optional world (bench) perturbation of the estimated part pose (translation mm, rotvec deg),
    applied to the estimate only; execution stays on the recorded truth.
    no_truth (DEVELOPMENT, NOTES 39ae amend. 10, --no-truth-plan): the planner's in-hand pose is policy_T (the policy's
    own grasp-time estimate, see grasp_time_estimate), not the recorded truth. The recorded truth then initialises the
    bench only. No error, perturbation or estimate offset may be added in this mode."""
    if staged or milestone:
        # the carry's placement planner: its insert height for part1 at D01, and the staged search (IK restart default off)
        from . import transfer_place as _tplace
        z_c = _tplace.PLACE_ZC_PART1_D01 if (dest == 'D01' and candidate.startswith('part1')) else z_c
    # DIAGNOSTIC (TRIM_BENCH_PLAN_BASE=x,y,z,qw,qx,qy,qz): planner base override, measured from a free-base run (not a valid chain)
    if PLAN_BASE_OVERRIDE is not None and plan_base is None:
        plan_base = np.asarray(PLAN_BASE_OVERRIDE, float)
    planner = InsertPlanner(root, dest, DOCK_BASE if plan_base is None else plan_base, torso_align=np.array([-0.2, 0., 0.]),
                            torso_end=np.array([0.85, 0.30, 0.40]), z_c=z_c)
    if staged or milestone:
        planner.arm.ik_restart = _tplace.IK_RESTART
    # DIAGNOSTIC (TRIM_BENCH_CLEAR_FINGERS=7 values, joint order): measured finger posture for the hand-rack check (item 3);
    # taken from an earlier run's encoders at insert start, as the engine takes them at plan time. Not a valid chain by itself.
    if CLEAR_FINGERS_OVERRIDE is not None:
        assert len(CLEAR_FINGERS_OVERRIDE) == 7, 'TRIM_BENCH_CLEAR_FINGERS needs 7 values (joint order)'
        planner.clear_fingers = np.asarray(CLEAR_FINGERS_OVERRIDE, float)
    plan_fn = planner.plan_waist_search if waist_search else planner.plan   # DEVELOPMENT: waist search (reach study)
    q_hold, T_truth, Tw = hold_frames(model(scene_for('S15', 'standard', True, ROOT)), hold_run)
    if PLAN_HOLD is not None:
        q_hold = np.array(PLAN_HOLD, float)      # DEVELOPMENT (--pre-raise-hold): plan from the recorded hold posture
    if START_STATE is not None:
        # DEVELOPMENT (--start-state): the hold is the engine state itself; the wrist-to-part transform is its truth
        _ms = model(scene_for('S15', 'standard', True, ROOT))
        _ds = mj.MjData(_ms)
        _ds.qpos[:] = START_STATE
        mj.mj_kinematics(_ms, _ds)
        _tw = np.eye(4); _tw[:3, :3] = _ds.xmat[_ms.body('right_wrist_yaw_link').id].reshape(3, 3)
        _tw[:3, 3] = _ds.xpos[_ms.body('right_wrist_yaw_link').id]
        _tpart = np.eye(4); _tpart[:3, :3] = _ds.xmat[_ms.body(BENCH_PART).id].reshape(3, 3)
        _tpart[:3, 3] = _ds.xpos[_ms.body(BENCH_PART).id]
        q_hold = np.array(START_STATE[:50], float)
        T_truth = np.linalg.inv(_tw) @ _tpart
        Tw = _tw
    if START_JOINTS is not None and PLAN_HOLD is None:
        # DEVELOPMENT (--dock-start): the bench starts from the engine's dock-ready carry joints (waist, right arm, right hand);
        # the left arm keeps the hold posture (its dock posture collides with the left hip in the planner, see NOTES)
        keep = np.zeros(43, bool)
        keep[list(range(12, 15)) + list(range(29, 36))] = True
        if START_HAND == 'dock':
            keep[36:43] = True          # the hand closure from the dock state (default)
        q_hold = np.array(q_hold, float)
        q_hold[7:50] = np.where(keep, START_JOINTS, q_hold[7:50])
    cand = next((c for c in json.loads(CANDIDATE_LIB.read_text())['candidates'] if c['id'] == candidate), None)
    if cand is None:
        raise ValueError('candidate %s is not in %s' % (candidate, CANDIDATE_LIB))
    # the actual in-hand pose (execution) is perturbed first; the estimate is taken from it, then perturbed separately
    T_truth = perturb_part(Tw, T_truth, inhand_dt_mm, inhand_rot_deg)
    if no_truth:
        # DEVELOPMENT (NOTES 39ae amend. 10): the planner receives the policy's own estimate only. The recorded truth
        # (T_truth) is kept for the bench initialisation and the evaluation record, and is not read here.
        if policy_T is None:
            raise ValueError('no_truth needs policy_T (the policy grasp-time estimate)')
        if np.any(np.asarray(err_mm, float) != 0.) or est_dt_mm is not None or est_rot_deg is not None \
                or inhand_dt_mm is not None or inhand_rot_deg is not None:
            raise ValueError('no_truth: no error, perturbation or execution offset may be added to the policy estimate')
        T_est = np.asarray(policy_T, float).copy()
    else:
        T_est = T_truth.copy()
        T_est[:3, 3] += np.asarray(err_mm, float) * 1e-3
    if est_dt_mm is not None or est_rot_deg is not None:
        # world perturbation of the estimated part pose: rotation about the part's own origin (not the world origin),
        # then translation in the world frame
        Rd = Rotation.from_rotvec(np.radians(np.zeros(3) if est_rot_deg is None else np.asarray(est_rot_deg, float))).as_matrix()
        dt = (np.zeros(3) if est_dt_mm is None else np.asarray(est_dt_mm, float)) * 1e-3
        Pw = Tw @ T_est
        Pw2 = np.eye(4)
        Pw2[:3, :3] = Rd @ Pw[:3, :3]
        Pw2[:3, 3] = Pw[:3, 3] + dt
        T_est = np.linalg.inv(Tw) @ Pw2
    if milestone:
        if mode != 'insert':
            raise ValueError('--milestone needs --mode insert')
        from . import insert_plan as _ip_ms
        flags = dict(TRIM_PLACE_SUPPORTED_RELEASE=_ip_ms.SUPPORTED_RELEASE, TRIM_RELEASE_SWEPT=_ip_ms.RELEASE_SWEPT,
                     TRIM_RELEASE_START_DEPTH=_ip_ms.RELEASE_START_DEPTH, TRIM_SETDOWN_PRELOAD=_ip_ms.SETDOWN_PRELOAD_ON,
                     TRIM_RETRACT_REVERSED=_ip_ms.RETRACT_REVERSED)
        missing = sorted(k for k, v in flags.items() if not v)
        if missing:
            raise ValueError('--milestone needs these release flags in the environment: ' + ', '.join(missing))
        segs = planner.plan(q_hold, T_est, cand, hold_fingers=np.asarray(q_hold[43:50], float), closed_from_hold=True,
                            **dict(_tplace.PLACE_SETTINGS, squeeze=0.0))
        rep, grid = dict(planner.report), []
        # the grip offset the bench adds to the finger command (library closure minus the measured hold; insert_bench Bench.run)
        planner.milestone_grip_off = np.asarray(planner.closed_posture(cand), float) - np.asarray(q_hold[43:50], float)
        return planner, segs, rep, grid, q_hold, T_truth, dest_slots(root)
    if staged:
        if mode != 'insert':
            raise ValueError('--staged needs --mode insert')
        segs = planner.plan_staged_search(q_hold, T_est, cand, **_tplace.PLACE_SETTINGS)
        rep, grid = dict(planner.report), []
        return planner, segs, rep, grid, q_hold, T_truth, dest_slots(root)
    if dy is None:
        if mode == 'insert':
            segs = plan_fn(q_hold, T_est, cand, push=None, squeeze=squeeze, raise_order=raise_order,
                                stop_insert=True, place=place, open_order=open_order, lean_wall=lean_wall,
                                release_mode=release_mode, open_frac=open_frac,
                                insert_depth_m=insert_depth_m,
                                part_roll_deg=part_roll_deg, walk_back_m=walk_back_m,
                                **({} if stop_m is None else dict(stop_m=stop_m)), retract_reverse=retract_reverse,
                                retract_nudge_m=retract_nudge_m, retract_nudge_dir=retract_nudge_dir,
                                hand_part_override_mm=hand_part_override_mm, finger_open=finger_open,
                                release_order=release_order)
            rep, grid = dict(planner.report), []
        else:
            segs, rep, grid = planner.plan_push_search(q_hold, T_est, cand, squeeze=squeeze,
                                                       raise_order=raise_order)
    else:
        if mode == 'insert':   # no push: insert to the stop, release, retract, walk
            segs = plan_fn(q_hold, T_est, cand, push=None, squeeze=squeeze, raise_order=raise_order,
                                stop_insert=True, place=place, open_order=open_order, lean_wall=lean_wall,
                                release_mode=release_mode, open_frac=open_frac,
                                insert_depth_m=insert_depth_m,
                                part_roll_deg=part_roll_deg, walk_back_m=walk_back_m,
                                **({} if stop_m is None else dict(stop_m=stop_m)), retract_reverse=retract_reverse,
                                retract_nudge_m=retract_nudge_m, retract_nudge_dir=retract_nudge_dir,
                                hand_part_override_mm=hand_part_override_mm, finger_open=finger_open,
                                release_order=release_order)
        else:
            segs = plan_fn(q_hold, T_est, cand, push=dict(frac=.5, dy=dy, dz=dz), squeeze=squeeze,
                                raise_order=raise_order, place=place, open_order=open_order, lean_wall=lean_wall,
                                release_mode=release_mode)
        rep, grid = dict(planner.report), []
    return planner, segs, rep, grid, q_hold, T_truth, dest_slots(root)


def make_separate(planner, cand, err_mm):
    """Release separation (--push replan): after the settle, the hand lifts with the fingers open (no -x motion yet)."""
    def sep(bench):
        bench.shift = None
        bench.off[:] = 0.
        try:
            segs, rep = planner.plan_separate(bench.d.qpos[:50].copy(), bench.measured_part(err_mm), cand)
        except Unreachable as exc:
            # no lift: retract straight back from the measured posture instead (no push is planned after this)
            bench.push_fail = 'separate: %s' % exc
            opened = planner.arm.fingers_q(cand['open'])
            segs, rep = planner.plan_after_push(bench.d.qpos[:50].copy(), bench.measured_part(err_mm), cand, opened)
            bench.sep_plan = dict(fallback=True, reason=str(exc))
            bench.push_after = rep
            return segs
        bench.sep_plan = rep
        return segs
    return sep


def make_push(planner, cand, err_mm):
    """Post-release push replan (--push replan). push: after the retract, plan the push from the measured posture and
    the measured part pose (truth + err_mm, stand-in). post: after the push, plan retract and walk from the measured
    posture. The stop-replan shift and the correction offset are reset: the new plan is in world coordinates and
    starts from the encoders."""
    def push(bench):
        bench.shift = None
        bench.off[:] = 0.
        try:
            segs, rep = planner.plan_push_from(bench.d.qpos[:50].copy(), bench.measured_part(err_mm), cand)
        except Unreachable as exc:
            # no push: retract and walk from the measured posture (the hand must not stay above the part)
            bench.push_fail = 'push plan: %s' % exc
            opened = planner.arm.fingers_q(cand['open'])
            segs, rep = planner.plan_after_push(bench.d.qpos[:50].copy(), bench.measured_part(err_mm), cand, opened)
            bench.push_plan = dict(fallback=True, reason=str(exc))
            bench.push_after = rep
            return segs
        bench.push_plan = rep
        bench.push_fing = np.asarray(rep['fingers'], float)
        return segs

    def post(bench):
        bench.off[:] = 0.
        segs, rep = planner.plan_after_push(bench.d.qpos[:50].copy(), bench.measured_part(err_mm), cand,
                                            bench.push_fing)
        bench.push_after = rep
        return segs
    return push, post


def make_rest(root, cand, dest, err_mm, mode, dy, dz, raise_order, cmd_fingers, z_c=1.1232, place=False,
              open_order='thumb_last', lean_wall=False, release_mode='open', plan_base=None):
    """Closed-loop replan after the raise: the planner receives the encoders and the in-hand pose measured
    at that moment. The in-hand pose is the bench truth plus err_mm (stand-in for the wrist estimator)."""
    def rest(bench):
        q_now = bench.d.qpos[:50].copy()
        T_est = bench.in_hand()
        T_est[:3, 3] += np.asarray(err_mm, float) * 1e-3
        # the finger COMMAND (planned closure), not the encoders: sensed fingers sit on the part and would
        # give zero PD error, so the grip would be released
        fingers = np.asarray(cmd_fingers, float).copy()
        P2 = InsertPlanner(root, dest, DOCK_BASE if plan_base is None else plan_base, torso_align=np.array([-0.2, 0., 0.]),
                           torso_end=np.array([0.85, 0.30, 0.40]), z_c=z_c)
        kw = dict(squeeze=0., raise_order=raise_order, hold_fingers=fingers)
        if mode == 'insert':
            segs = P2.plan(q_now, T_est, cand, push=None, stop_insert=True, place=place, open_order=open_order, lean_wall=lean_wall,
                           release_mode=release_mode, **kw)
        elif dy is None:
            segs, _, _ = P2.plan_push_search(q_now, T_est, cand, squeeze=0., raise_order=raise_order,
                                             hold_fingers=fingers)
        else:
            segs = P2.plan(q_now, T_est, cand, push=dict(frac=.5, dy=dy, dz=dz), place=place,
                           open_order=open_order, lean_wall=lean_wall,
                           release_mode=release_mode, **kw)
        bench.replan = dict(T_est=np.round(T_est, 4).tolist(), fingers=np.round(fingers, 4).tolist(),
                            stop_origin_x=P2.report.get('stop_origin_x'), push=P2.report.get('push'),
                            push_reach_mm=P2.report.get('push_reach_mm'), stop_support=P2.report.get('stop_support'))
        return segs
    return rest


def freeze_stop_hold(bench, ff):
    """DEVELOPMENT (REPLAN_NOTES amend. 7). A guard freeze latched in a settle run: the plan is dropped, the hold is the last
    composed trajectory (bench.last_traj, the terms latched) with the closed grip; the record keeps the stop and the reason."""
    rec = dict(stage='freeze stop', t_s=round(float(bench.d.time), 4))
    bench.settle_rec['freeze_stop'] = dict(bench.freeze_stop, hold_rule='last composed trajectory, terms latched, closed grip')
    bench.settle_rec['ok'] = False
    bench.reest_prev_cmd = np.asarray(bench.last_traj, float).copy()
    bench.reest_prev_ff = np.asarray(bench.last_ff, float).copy()     # the feed-forward of the stop tick, not the segment end
    bench.keep_comp_free = True
    kind_lbl = {'validity': 'validity gate', 'stop_align': 'stop after align (diagnostic)'}.get(bench.freeze_stop.get('kind'), 'guard freeze')
    rec['action'] = '%s: trajectory stopped, hold, no further advance (no plan runs)' % kind_lbl
    bench.settle_rec.update(action=rec['action'], stopped=True)
    return refused_hold(bench, rec)


def replan_posture(bench):
    """DEVELOPMENT (NOTES 39bf, evaluation and replay only): the encoder and floating-base posture (qpos 0..49) at the replan
    instant, as the replan reads it. It is recorded at the replan instant, before the estimate and the plan are made, and is not a new planner input."""
    return dict(qpos_0_49=np.round(np.asarray(bench.d.qpos[:50], float), 6).tolist(), t_s=round(float(bench.d.time), 4),
                labels='posture_evaluation_only; encoder and base posture, for replay')


def grip_weight_at(name, t_in_stage, stopped=False):
    """DEVELOPMENT (NOTES 39bf): grip_command_weight, except that the free settle after a refused replan keeps the closed
    grip (weight 1), so that the end state of a stopped run is not a dropped part by construction."""
    if stopped and name == 'free settle':
        return 1.
    return grip_command_weight(name, t_in_stage)


REFUSED_HOLD_S = 1.0       # DEVELOPMENT (NOTES 39be part 3): a refused replan holds the align posture for this long, then nothing


def refused_hold(bench, rec):
    """DEVELOPMENT (NOTES 39be part 3). A refused replan (sensor, fused, oracle) must not run the stale plan. The record keeps
    the refusal as the outcome (stopped=True, action names the stop); the remaining segments are replaced by one still hold at
    the align posture with the same command and feed-forward, so no insert, set-down, release or retract runs."""
    rec['refusal_detail'] = rec.get('action')
    rec['action'] = 'refused: stop and hold, no insert'
    rec['stopped'] = True
    bench.replan_stopped = True      # NOTES 39bf: the free settle keeps the closed grip (grip_weight_at)
    cmd = np.asarray(bench.reest_prev_cmd, float)
    ff = np.asarray(getattr(bench, 'reest_prev_ff', np.zeros_like(cmd)), float)
    return [('replan refused hold', REFUSED_HOLD_S, np.repeat(cmd[None], 2, 0), np.repeat(ff[None], 2, 0))]


# DEVELOPMENT (REPLAN_NOTES, all default off): item A left-arm shoulder-pitch offset, item B settle-and-replan, item C
# rehearsal diagnostic. main() sets these from the flags; the defaults keep the HEAD behaviour bit for bit.
LEFT_OFF_RAD = 0.0                  # rad added to left_shoulder_pitch over the ramp (0 = off)
LEFT_OFFSETS = None                 # DEVELOPMENT (REPLAN_NOTES amend. 4): {joint name: rad}; when given it replaces LEFT_OFF_RAD
LEFT_RAMP_S = 2.0                   # s; the ramp starts at the first tick of the 'stand' stage
LEFT_ARM_NAMES = ('left_shoulder_pitch_joint', 'left_shoulder_roll_joint', 'left_shoulder_yaw_joint', 'left_elbow_joint',
                  'left_wrist_roll_joint', 'left_wrist_pitch_joint', 'left_wrist_yaw_joint')
SETTLE_REPLAN_S = None              # s; hold at the raise end, then replan from the settled base (None = off)
SETTLE_REPLAN_DY = 0.0              # m; lateral shift of the replanned insertion goal in the plan frame (0 = off)
REHEARSAL_END_INSERT = False        # truncate the plan after 'insert': no set-down, release or retract
RACK_NONCOLLIDE = False             # DIAGNOSTIC: rack geoms non-colliding in this run's model only
REHEARSAL_LABEL = 'DIAGNOSTIC rack non-colliding: can never count as a placement'


def left_ramp(t, t0, ramp_s):
    """0 before t0, linear to 1 over ramp_s seconds, then 1 (smooth start: zero speed at t0 is not needed, the ramp is linear
    in the command and the balance response is measured in the run)."""
    if t0 is None:
        return 0.0
    return min(1.0, max(0.0, (float(t) - float(t0)) / float(ramp_s)))


def apply_left_offset(planned, k, offset, frac):
    """Add frac * offset to motor index k of a planned posture. Returns the same object when nothing is added (flags off)."""
    if offset == 0.0 or frac == 0.0 or k is None:
        return planned
    out = np.array(planned, float, copy=True)
    out[k] += frac * offset
    return out


def policy_base(plan_ref7, cap7, now7):
    """Policy-side base for the replan (NOTES 39bz / REPLAN_NOTES item B): the raise plan reference plus the change of the
    planted-foot pose since the settle capture. Position: reference plus the change in xyz. Attitude: the relative rotation
    since the capture, applied to the reference attitude. All inputs are estimator outputs (wxyz quaternions)."""
    ref = np.asarray(plan_ref7, float)
    cap = np.asarray(cap7, float)
    now = np.asarray(now7, float)
    R_ref = Rotation.from_quat([ref[4], ref[5], ref[6], ref[3]])
    R_c = Rotation.from_quat([cap[4], cap[5], cap[6], cap[3]])
    R_n = Rotation.from_quat([now[4], now[5], now[6], now[3]])
    p = ref[:3] + (now[:3] - cap[:3])
    x = (R_n * R_c.inv() * R_ref).as_quat()           # xyzw
    return np.r_[p, x[3], x[0], x[1], x[2]]


def truncate_to_insert(segs):
    """Keep the planned stages up to and including 'insert' (rehearsal: no set-down, release or retract is run)."""
    names = [s[0] for s in segs]
    if 'insert' not in names:
        raise ValueError('rehearsal: the plan has no insert stage (got %s)' % names)
    return list(segs[:names.index('insert') + 1])


def rack_exclude_xml(xml, m0):
    """DIAGNOSTIC (REPLAN_NOTES amend. 4, --rehearsal-rack-noncollide): contact-exclude pairs between every robot body and the
    held part body on one side and every rack body on the other. Other parts keep colliding with the rack (they stay on it).
    Returns the XML with the excludes added; the rack and the parts are otherwise unchanged."""
    rack_b, robot_b = set(), set()
    for g in range(m0.ngeom):
        bn = m0.body(m0.geom_bodyid[g]).name
        cls = classify(m0, g)
        if cls == 'rack':
            rack_b.add(bn)
        elif cls in ('robot', 'hand'):
            robot_b.add(bn)
    robot_b.add(BENCH_PART)
    robot_b -= rack_b
    lines = ['<exclude body1="%s" body2="%s"/>' % (a, b) for a in sorted(robot_b) for b in sorted(rack_b)]
    block = '\n'.join(lines)
    if '</contact>' in xml:
        return xml.replace('</contact>', block + '\n</contact>', 1)
    return xml.replace('</mujoco>', '<contact>\n' + block + '\n</contact>\n</mujoco>', 1)


# DEVELOPMENT (REPLAN_NOTES amend. 5): bridge from the frozen hold to the replanned first posture. Smoothstep (the bench's own
# law, peak factor 1.5); duration from a declared joint speed reference; clearance checked on the composed postures.
BRIDGE_RATE_RAD_S = 0.5      # rad/s per motor joint: declared speed reference for the bridge (not measured)
BRIDGE_MIN_S = 1.0           # s
BRIDGE_MAX_S = 2.0           # s; a longer bridge is refused (the hold continues)
BRIDGE_CLEAR_MM = 10.0       # mm: hand-to-rack and part-to-rack minimum along the whole bridge (composed postures)
BRIDGE_STRIDE_S = 0.002


STAND_RAMP_LIMIT_RAD_S = 0.10     # DEVELOPMENT (amend. 12): the stand-test ramp's peak joint speed limit (smoothstep peak = 1.5 * step / duration)
STAND_HOLD_S = 10.0                 # DEVELOPMENT (amend. 12): the stand-test hold


def stand_test_spec(path):
    """DEVELOPMENT (amend. 12): read and validate the stand-test JSON before the run starts. None when the flag is absent.
    The arm entries are the RIGHT arm and waist only: the left-arm offset is added by the composer."""
    if path is None:
        return None
    if not str(path).strip():
        raise SystemExit('--settle-stand-test: empty path')
    with open(path) as fh:
        spec = json.load(fh)
    w = spec.get('waist')
    if not isinstance(w, list) or len(w) != 3 or not all(isinstance(v, (int, float)) and np.isfinite(v) for v in w):
        raise SystemExit('--settle-stand-test: waist must be three finite numbers [yaw, roll, pitch]')
    arm = spec.get('arm', {})
    if not isinstance(arm, dict) or not all(isinstance(v, (int, float)) and np.isfinite(v) for v in arm.values()):
        raise SystemExit('--settle-stand-test: arm must map joint names to finite radians')
    if any(k.startswith('left_') for k in arm):
        raise SystemExit('--settle-stand-test: arm entries are right-arm joints only (the left offset is added by the composer)')
    hs = spec.get('hold_s', STAND_HOLD_S)
    if not isinstance(hs, (int, float)) or not np.isfinite(hs) or hs <= 0:
        raise SystemExit('--settle-stand-test: hold_s must be a positive number of seconds')
    return spec


def stand_test_segments(bench, T_hold, ff, spec, limit=STAND_RAMP_LIMIT_RAD_S, hold_s=STAND_HOLD_S):
    """DEVELOPMENT (REPLAN_NOTES amend. 12). spec = {'waist': [yaw, roll, pitch], 'arm': {joint name: rad}, 'source': str}. Returns the
    segments (ramp, hold) from the held posture T_hold (actuator order) to the target, and the record. The ramp duration is
    stretched so that no joint exceeds the speed limit. Joints not given keep their held value."""
    m = bench.m
    hold_s = float(spec.get('hold_s', hold_s))     # amend. 12c: the control hold is given in the JSON
    names = {}
    for a in range(m.nu):
        names[m.joint(m.actuator_trnid[a, 0]).name] = a
    target = np.asarray(T_hold, float).copy()
    wn = ('waist_yaw_joint', 'waist_roll_joint', 'waist_pitch_joint')
    wv = dict(zip(wn, [float(v) for v in spec['waist']]))
    for jn, val in list(wv.items()) + list((k, float(v)) for k, v in spec.get('arm', {}).items()):
        if jn not in names:
            raise ValueError('stand test: joint %s is not an actuator in this model' % jn)
        target[names[jn]] = val
    step = float(np.max(np.abs(target - np.asarray(T_hold, float))))
    dur = max(1e-3, 1.5 * step / float(limit))
    rec = dict(source=spec.get('source'), waist=[round(v, 4) for v in spec['waist']], n_arm_joints=len(spec.get('arm', {})),
               ramp_s=round(dur, 3), ramp_max_step_rad=round(step, 4), speed_limit_rad_s=float(limit),
               peak_speed_rad_s=round(1.5 * step / dur, 4), hold_s=float(hold_s),
               diagnostic='DIAGNOSTIC: loaded stand test (amend. 12); cannot count toward any criterion')
    ramp = ('stand ramp', dur, np.stack([np.asarray(T_hold, float), target]), np.stack([ff, ff]))
    hold = ('stand hold', float(hold_s), np.repeat(target[None], 2, 0), np.repeat(ff[None], 2, 0))
    return [ramp, hold], rec


SEQ_SPEED_LIMIT_RAD_S = 1.0     # DEVELOPMENT (amend. 12e): peak joint speed limit of a sequence step (smoothstep peak = 1.5 * step / seconds)


def sequence_spec(path):
    """DEVELOPMENT (amend. 12e). Read and validate a posture sequence JSON before the run starts:
    {source: str, steps: [{name: str, seconds: float > 0, waist: [yaw, roll, pitch] or null, arm: {right joint: rad}}]}.
    Steps are played in order from the held posture; a null waist keeps the previous waist target. Right arm only."""
    if path is None:
        return None
    if not str(path).strip():
        raise SystemExit('--settle-sequence: empty path')
    with open(path) as fh:
        spec = json.load(fh)
    steps = spec.get('steps')
    if not isinstance(steps, list) or not steps:
        raise SystemExit('--settle-sequence: steps must be a non-empty list')
    for i, st in enumerate(steps):
        sec = st.get('seconds')
        if not isinstance(sec, (int, float)) or not np.isfinite(sec) or sec <= 0:
            raise SystemExit('--settle-sequence: step %d seconds must be a positive number' % i)
        w = st.get('waist')
        if w is not None and (not isinstance(w, list) or len(w) != 3 or not all(isinstance(v, (int, float)) and np.isfinite(v) for v in w)):
            raise SystemExit('--settle-sequence: step %d waist must be three finite numbers or null' % i)
        arm = st.get('arm', {})
        if not isinstance(arm, dict) or not all(isinstance(v, (int, float)) and np.isfinite(v) for v in arm.values()):
            raise SystemExit('--settle-sequence: step %d arm must map joint names to finite radians' % i)
        if any(k.startswith('left_') for k in arm):
            raise SystemExit('--settle-sequence: arm entries are right-arm joints only')
    return spec


def sequence_segments(bench, T_hold, ff, spec, limit=SEQ_SPEED_LIMIT_RAD_S):
    """DEVELOPMENT (amend. 12e). One segment per step, each a smoothstep from the previous target to this step's target
    (actuator order). Returns (segments, record) or raises ValueError when a step exceeds the speed limit. Closed grip: the
    names must be closed-grip stage names (the caller uses 'stand ramp' and 'stand hold')."""
    m = bench.m
    names = {}
    for a in range(m.nu):
        names[m.joint(m.actuator_trnid[a, 0]).name] = a
    cur = np.asarray(T_hold, float).copy()
    wn = ('waist_yaw_joint', 'waist_roll_joint', 'waist_pitch_joint')
    segs, rec_steps = [], []
    for i, st in enumerate(spec['steps']):
        tgt = cur.copy()
        if st.get('waist') is not None:
            for jn, val in zip(wn, st['waist']):
                tgt[names[jn]] = float(val)
        for jn, val in st.get('arm', {}).items():
            if jn not in names:
                raise ValueError('sequence: joint %s is not an actuator in this model' % jn)
            tgt[names[jn]] = float(val)
        step = float(np.max(np.abs(tgt - cur)))
        peak = 1.5 * step / float(st['seconds'])
        if peak > float(limit) + 1e-9:
            raise ValueError('sequence step %d (%s): peak %.3f rad/s above the limit %.2f' % (i, st.get('name'), peak, limit))
        name = st.get('name', 'stand ramp')
        if name not in ('stand ramp', 'stand hold'):
            raise ValueError('sequence step %d: name must be stand ramp or stand hold (closed grip, no correction)' % i)
        segs.append((name, float(st['seconds']), np.stack([cur, tgt]), np.stack([ff, ff])))
        rec_steps.append(dict(name=name, seconds=float(st['seconds']), max_step_rad=round(step, 4), peak_rad_s=round(peak, 4)))
        cur = tgt
    rec = dict(source=spec.get('source'), n_steps=len(segs), steps=rec_steps, speed_limit_rad_s=float(limit),
               diagnostic='DIAGNOSTIC: posture sequence (amend. 12e); cannot count toward any criterion until its registered run')
    return segs, rec


def bridge_duration(hold, first):
    """Duration (s) of the bridge from the hold posture to the first planned posture (both planned space, motor order):
    1.5 times the largest joint change over the reference speed, at least BRIDGE_MIN_S. Returns (D, largest change rad)."""
    dq = np.abs(np.asarray(first, float) - np.asarray(hold, float))
    big = float(np.max(dq))
    return max(BRIDGE_MIN_S, 1.5 * big / BRIDGE_RATE_RAD_S), big


def bridge_clearance(P, base7, order, hold, first, left, grip, D):
    """Minimum hand-to-rack and part-to-rack distances (mm) along the bridge, on the COMPOSED postures (planned bridge
    posture + left offset + grip term; the correction is not known in advance and is bounded by CORR_LIMIT_RAD).
    The part is placed in the hand with the planner's in-hand pose. Evaluated every BRIDGE_STRIDE_S, the end included."""
    hold, first = np.asarray(hold, float), np.asarray(first, float)
    n = max(2, int(np.ceil(D / BRIDGE_STRIDE_S)) + 1)
    hand_min, part_min, worst = np.inf, np.inf, None
    for k in range(n):
        u = min(1.0, k * BRIDGE_STRIDE_S / D)
        traj = hold + (first - hold) * _smooth(u)
        comp = traj + np.asarray(left, float) + np.asarray(grip, float)
        q50 = np.zeros(50)
        q50[:7] = np.asarray(base7, float)
        q50[7 + np.asarray(order, int)] = comp
        h = 1e3 * float(P._hand_rack(q50))
        pz = 1e3 * float(P._clearance_in_hand(q50)[0])
        if h < hand_min:
            hand_min, worst = h, k
        part_min = min(part_min, pz)
    return dict(hand_min_mm=round(float(hand_min), 3), part_min_mm=round(float(part_min), 3), n=int(n),
                worst_k=worst, D=round(float(D), 4))


def _finger_check(P, base7, order, segs):
    """EVALUATION ONLY (REPLAN_NOTES amend. 5). For the set-down, release and retract stages of a plan: the finger command
    of the stage's own postures (min hand-to-rack over the stage with those fingers, as the planner's row uses them) and the
    same postures with the fingers of the LAST release posture (the released opening). Planner's own hand function."""
    by = {}
    for sg in segs:
        by.setdefault(sg[0], sg)
    rel = by.get('release')
    open_f = None if rel is None else np.asarray(np.asarray(rel[2], float)[-1][-7:], float)
    out = {}
    for name in ('set-down', 'release', 'retract'):
        if name not in by:
            continue
        A = np.asarray(by[name][2], float)
        def _min(fing):
            vals = []
            for row in A:
                r = np.asarray(row, float).copy()
                if fing is not None:
                    r[-7:] = fing
                q50 = np.zeros(50)
                q50[:7] = np.asarray(base7, float)
                q50[7 + np.asarray(order, int)] = r
                vals.append(float(P._hand_rack(q50)))
            return 1e3 * min(vals)
        out[name] = dict(n=int(len(A)), fingers_first=np.round(A[0][-7:], 4).tolist(), fingers_last=np.round(A[-1][-7:], 4).tolist(),
                         hand_rack_own_fingers_mm=round(_min(None), 3),
                         hand_rack_last_release_fingers_mm=(None if open_f is None else round(_min(open_f), 3)))
    return out


def apply_pose_error(pose7, err6):
    """DEVELOPMENT (REPLAN_NOTES amend. 6): additive error of a base pose (7: xyz m, wxyz). err6 = X, Y, Z (mm), ROLL, PITCH,
    YAW (deg). Position is added in the world frame; attitude is the world-frame rotation R_err * R (zero error = same pose)."""
    p = np.asarray(pose7, float)[:3] + 1e-3 * np.asarray(err6, float)[:3]
    q = np.asarray(pose7, float)[3:]
    Rb = Rotation.from_quat([q[1], q[2], q[3], q[0]])
    Re = Rotation.from_euler('xyz', np.asarray(err6, float)[3:], degrees=True)
    x = (Re * Rb).as_quat()
    return np.r_[p, x[3], x[0], x[1], x[2]]


def apply_inhand_error(T, err6):
    """DEVELOPMENT (REPLAN_NOTES amend. 6): the in-hand transform times an error transform in the part frame (zero error = T)."""
    e = np.asarray(err6, float)
    E = np.eye(4)
    E[:3, :3] = Rotation.from_euler('xyz', e[3:], degrees=True).as_matrix()
    E[:3, 3] = 1e-3 * e[:3]
    return np.asarray(T, float) @ E


# DEVELOPMENT (REPLAN_NOTES amend. 7 addenda 1-2, item 3): pre-bridge gate, policy data only (planted-foot pose, slip events, in-hand age)
GATE_SETTLE_S = 2.0            # settled test window (s), before the capture
GATE_SETTLE_POS_MM, GATE_SETTLE_ROT_DEG = 30.0, 6.0      # settled test: the correction's WIDE bounds (base_comp.py)
GATE_VALID_POS_MM, GATE_VALID_ROT_DEG = 30.0, 6.0        # validity test (amend. 9 addendum): change since the capture (WIDE bounds)
GATE_OFF_MAX_RAD = 0.08        # validity test (amend. 9 addendum): correction in use on every joint at bridge start, of its 0.15 rad cap
GATE_AGE_MAX_S = 5.0           # validity test: in-hand measurement age at bridge start (s)


def pose_change(p0, p1):
    """Position change (mm) and attitude change (deg, geodesic) between two planted-foot pose7 (x, y, z, w, x, y, z; wxyz)."""
    p0 = np.asarray(p0, float)
    p1 = np.asarray(p1, float)
    dpos = 1e3 * float(np.linalg.norm(p1[:3] - p0[:3]))
    R0 = Rotation.from_quat([p0[4], p0[5], p0[6], p0[3]])
    R1 = Rotation.from_quat([p1[4], p1[5], p1[6], p1[3]])
    return dpos, float(np.degrees((R0.inv() * R1).magnitude()))


def settled_test(buf, t_now):
    """Settled test over the last GATE_SETTLE_S seconds of the planted buffer [(t, pose7, slips)]: the largest change of any
    sample against the first sample of the window. Returns (ok, pos_mm, rot_deg, reason)."""
    win = [e for e in buf if e[0] >= t_now - GATE_SETTLE_S - 1e-9]
    if len(win) < 2 or win[-1][0] - win[0][0] < GATE_SETTLE_S - 0.05:
        return False, None, None, 'settled test: window not filled (%d samples)' % len(win)
    pos = rot = 0.0
    for e in win:
        dp, dr = pose_change(win[0][1], e[1])
        pos, rot = max(pos, dp), max(rot, dr)
    if pos > GATE_SETTLE_POS_MM or rot > GATE_SETTLE_ROT_DEG:
        return False, round(pos, 2), round(rot, 2), ('settled test: planted-foot change %.1f mm / %.1f deg over %.1f s above %g mm / %g deg'
                                                     % (pos, rot, GATE_SETTLE_S, GATE_SETTLE_POS_MM, GATE_SETTLE_ROT_DEG))
    return True, round(pos, 2), round(rot, 2), 'settled'


def validity_reasons(age_s, pos_mm, rot_deg, off_max_rad):
    """Validity test reasons (empty list = pass): in-hand age at the bridge start, displacement since the capture, and the
    correction in use on the worst joint (amend. 9 addendum: at most GATE_OFF_MAX_RAD, the rest of the 0.15 rad cap is the reserve).
    Slip events are logged only (deviation D1: the slip counter counts anchor residuals, not foot steps)."""
    out = []
    if age_s > GATE_AGE_MAX_S:
        out.append('in-hand age %.2f s above %g s' % (age_s, GATE_AGE_MAX_S))
    if pos_mm > GATE_VALID_POS_MM or rot_deg > GATE_VALID_ROT_DEG:
        out.append('planted-foot change %.1f mm / %.1f deg since the capture above %g mm / %g deg'
                   % (pos_mm, rot_deg, GATE_VALID_POS_MM, GATE_VALID_ROT_DEG))
    if off_max_rad > GATE_OFF_MAX_RAD:
        out.append('correction %.3f rad on a joint above %g rad (reserve below %.3f rad)'
                   % (off_max_rad, GATE_OFF_MAX_RAD, 0.15 - off_max_rad))
    return out


def waist_peak_speed(angles, seconds, wi):
    """Peak waist speed (rad/s) of one planned segment under Bench.run: a smoothstep over the segment's duration across its
    n waypoints, so the peak is 1.5 (n-1) max|waypoint step| / seconds on the waist columns wi (amend. 9)."""
    A = np.asarray(angles, float)
    if len(A) < 2 or len(wi) == 0:
        return 0.0
    dmax = float(np.max(np.abs(np.diff(A[:, wi], axis=0))))
    return 1.5 * (len(A) - 1) * dmax / float(seconds)


def stretch_factor(peak, limit):
    """k = max(1, peak / limit): the time stretch that brings the waist peak to the limit (smooth start and end kept)."""
    return max(1.0, float(peak) / float(limit))


def make_settle_replan(root, cand, dest, q_hold, plan_base_ref, zc=1.1232, inhand=None, base_mode=None, base_err=None, inhand_err=None,
                       hold_override_s=None, waist_hold=False, waist_speed_limit=None, arm_only_from_capture=False, gate_enforce=True,
                       sonic_ref_frozen=False, legs_hold=False, stop_after_align=False, stand_test=None, sequence=None):
    """DEVELOPMENT (REPLAN_NOTES items B and amend. 4, 5; --settle-replan; default off). Hook at the end of the 'settle hold'.
    One command composer (Bench.run): command = trajectory + left offset + grip term + correction, each term added once.
    At the freeze the last composed command q_last is held: the hold trajectory is q_last minus the left and grip terms (they
    are added back by the composer), so the hold command equals q_last at the first tick. The correction restarts from zero
    (wrist offset cleared, one new base-comp reference from the same base sample used for the plan base).
    Then: planning hold (simulated for the measured planner wall time), bridge (smoothstep, duration from the speed
    reference, clearance checked on the composed postures), then the new plan from its own first posture.
    Refusal at any step (planner, no align stage, bridge too long, bridge clearance below BRIDGE_CLEAR_MM, no capture):
    the hold continues on the same frozen trajectory with the correction on and the closed grip; nothing is re-added.
    The in-hand transform comes from the explicit --settle-inhand source."""
    import time as _time
    from . import transfer_place as _tplace
    if inhand not in ('standin', 'library'):
        raise ValueError('make_settle_replan needs inhand = standin or library (no default)')
    if base_mode not in ('standin', 'nominal'):
        raise ValueError('make_settle_replan needs base_mode = standin or nominal (no default)')
    plan_ref = np.asarray(plan_base_ref, float)
    base_err = [0.] * 6 if base_err is None else [float(v) for v in base_err]
    inhand_err = [0.] * 6 if inhand_err is None else [float(v) for v in inhand_err]
    if hold_override_s is not None and not (np.isfinite(hold_override_s) and 0.0 < float(hold_override_s) <= 10.0):
        raise ValueError('hold_override_s must be finite and in (0, 10] s')

    def _refuse(bench, rec, why):
        rec.update(ok=False, action=why)
        bench.keep_comp_free = True          # the free settle keeps the correction on (refused runs only)
        return refused_hold(bench, rec)

    def settle(bench, pending):
        rec = dict(stage='settle replan', hold_s=float(SETTLE_REPLAN_S), t_s=round(float(bench.d.time), 4),
                   inhand_source=inhand, plan_base_ref=plan_ref.tolist(), sim_paused_during_plan=True,
                   truth_evaluation_only=None, target_dy_m=float(SETTLE_REPLAN_DY))
        bench.settle_rec = rec
        if hold_override_s is not None:      # DIAGNOSTIC label on every settle record, refusals included
            rec.update(settle_hold_override_s=float(hold_override_s),
                       diagnostic='DIAGNOSTIC: assumes a planner time not yet reached; cannot count toward any criterion')
        cap = None if bench.raise_pose0 is None else dict(base=bench.raise_pose0)
        if bench.last_cmd is None:
            bench.last_cmd = np.asarray(bench.reest_prev_cmd, float).copy()
            bench.last_off = np.zeros(43)
            bench.last_left = np.zeros(43)
            bench.last_grip = np.zeros(43)
        if bench.planted is None or bench.stand is None or cap is None or bench.base_comp is None:
            rec.update(ok=False)
            return _refuse(bench, rec, 'refused: hold continues, no motion (no planted base, raise reference or command)')
        if getattr(bench.base_comp, 'freeze', None) is not None:
            rec.update(ok=False)
            return _refuse(bench, rec, 'refused: guard freeze latched before the replan; hold continues, no motion')
        if bool(np.any(np.asarray(bench.base_comp.standoff, float) != 0.0)):
            rec.update(ok=False)
            return _refuse(bench, rec, 'refused: a base-comp stand-off is not combined with the settle replan (counted once only)')
        # DEVELOPMENT (amend. 7 item 3): settled test over the 2.0 s before the capture (policy data only)
        if bench.gate_buf is None:
            rec.update(ok=False)
            return _refuse(bench, rec, 'refused: no planted-foot buffer for the gate; hold continues, no motion')
        ok_s, pmm, rdeg, why_s = settled_test(bench.gate_buf, float(bench.d.time))
        rec['gate_settled'] = dict(ok=ok_s, pos_mm=pmm, rot_deg=rdeg, reason=why_s)
        if not ok_s:
            rec.update(ok=False)
            return _refuse(bench, rec, 'refused: %s; hold continues, no motion' % why_s)
        # FREEZE. q_last is the last composed command; its terms are inside the trajectory, so the composer adds them once.
        L = np.asarray(bench.last_left, float)
        G = np.asarray(bench.last_grip, float)
        q_last = np.asarray(bench.last_cmd, float)
        T_hold = q_last - L - G
        rec.update(freeze_off_max_rad=round(float(np.max(np.abs(bench.off))), 5), freeze_left_max_rad=round(float(np.max(np.abs(L))), 5),
                   freeze_grip_max_rad=round(float(np.max(np.abs(G))), 5))
        bench.off = np.zeros(43)                     # the correction restarts from zero
        bench.reest_prev_cmd = T_hold                # a refusal from here on holds this trajectory
        base_now = bench.planted.pose7(bench.stand.imu)      # ONE base sample: the reference capture and the plan base both use it
        bench.base_comp.capture_pose(float(bench.d.time), base_now)
        bench.gate_enforce = bool(gate_enforce)     # DEVELOPMENT (amend. 10c): False = the validity gate is evaluated and logged, not enforced
        bench.stop_after_align = bool(stop_after_align)   # DEVELOPMENT (amend. 11, diagnostic): the run stops at the end of align
        if sonic_ref_frozen:
            # DEVELOPMENT (amend. 11, R5): SONIC's arm/waist reference stays at the posture it has at the capture
            if not bench.live_ref or bench.stand is None:
                return _refuse(bench, rec, 'refused: --settle-sonic-ref-frozen needs --sonic-ref live')
            bench.live_ref_frozen = True
            rec['sonic_ref_frozen_t_s'] = round(float(bench.d.time), 4)
            rec['sonic_ref_tq_at_capture'] = np.round(np.asarray(bench.stand.ref_tq, float), 5).tolist()
        if legs_hold:
            # DEVELOPMENT (amend. 11, R6): the legs switch to the static joint hold of the measured posture at the capture
            if bench.stand is None:
                return _refuse(bench, rec, 'refused: --settle-legs-hold needs the stand')
            bench.stand.switch_to_hold(bench.d)
            rec['legs_hold_t_s'] = round(float(bench.d.time), 4)
        if sequence is not None:
            # DEVELOPMENT (amend. 12e): the posture sequence replaces the plan after the capture; no planner, no bridge, no insert
            try:
                segs_sq, sq_rec = sequence_segments(bench, T_hold, np.asarray(bench.reest_prev_ff, float), sequence)
            except ValueError as exc:
                return _refuse(bench, rec, 'refused: sequence not run: %s' % exc)
            rec.update(ok=True, action='posture sequence: approach, pauses, knots and return; no planner, no bridge, no insert',
                       stages=[x[0] for x in segs_sq], sequence=sq_rec)
            return segs_sq
        if stand_test is not None:
            # DEVELOPMENT (amend. 12, loaded stand test): no planner, no bridge, no insert. From the held posture: a slow ramp
            # of the waist and the arm to the given posture, then a 10 s hold. Stage names are closed-grip stages with no correction.
            segs_st, st_rec = stand_test_segments(bench, T_hold, np.asarray(bench.reest_prev_ff, float), stand_test)
            rec.update(ok=True, action='stand test: slow ramp to the posture, then a hold; no bridge, no insert',
                       stages=[x[0] for x in segs_st], stand_test=st_rec)
            return segs_st
        if arm_only_from_capture:
            # DIAGNOSTIC (REPLAN_NOTES amend. 10, R3): the correction is arm-only from the capture on; the hold before it is unchanged
            bench.base_comp.set_arm_only()
            rec['arm_only_from_capture_t_s'] = round(float(bench.d.time), 4)
            wl = np.asarray(getattr(bench.base_comp, 'waist_latch', np.zeros(bench.m.nu)), float)
            rec['arm_only_latch_rad'] = {bench.m.joint(bench.m.actuator_trnid[a, 0]).name: round(float(wl[a]), 5)
                                         for a in getattr(bench.base_comp, 'acts', []) if 'waist' in bench.m.joint(bench.m.actuator_trnid[a, 0]).name}
        # DEVELOPMENT (amend. 7 item 3): the validity test reads this capture (planted-foot pose, slips, in-hand measurement time)
        bench.gate = dict(capture_t=float(bench.d.time), capture_pose=np.asarray(base_now, float).copy(),
                          slips0=int(bench.planted.slips), checked=False)
        rec['gate_capture'] = dict(capture_t_s=round(float(bench.d.time), 4), pose7=np.round(np.asarray(base_now, float), 5).tolist())
        bench._prev_cmd = q_last.copy()          # the first hold tick's step is measured against q_last
        bench._prev_name = 'settle hold'
        rec['recapture_t_s'] = round(float(bench.d.time), 4)
        policy_b = policy_base(plan_ref, cap['base'], base_now)
        truth_b = np.asarray(bench.d.qpos[:7], float).copy()
        # amend. 6: the planning base is the truth at the replan instant (labelled stand-in) plus the stated error, or the policy base
        if base_mode == 'standin':
            plan_base = apply_pose_error(truth_b, base_err)
        else:                                                    # 'nominal' (validated above)
            plan_base = np.asarray(policy_b, float)
        rec.update(settle_base_source=base_mode, settle_base_error_mm_deg=base_err, settle_inhand_error_mm_deg=inhand_err,
                   plan_base_policy=np.asarray(policy_b, float).tolist(), plan_base_used=np.asarray(plan_base, float).tolist(),
                   plan_base_truth_standin_at_capture=np.round(truth_b, 5).tolist(),
                   plan_base_minus_truth_mm=np.round(1e3 * (np.asarray(plan_base, float)[:3] - truth_b[:3]), 3).tolist(),
                   plan_base_truth_evaluation_only=np.round(truth_b, 5).tolist())
        # in-hand: both are recorded; the one named by --settle-inhand is used
        T_lib = np.linalg.inv(np.asarray(cand['T_part_hand'], float))
        T_std = np.asarray(bench.in_hand(), float)
        dt = 1e3 * (T_std[:3, 3] - T_lib[:3, 3])
        dang = float(np.degrees(np.arccos(np.clip((np.trace(T_std[:3, :3].T @ T_lib[:3, :3]) - 1) / 2, -1, 1))))
        rec.update(inhand_library_assumed=np.round(T_lib, 6).tolist(), inhand_standin_truth=np.round(T_std, 6).tolist(),
                   inhand_library_minus_standin_mm=np.round(dt, 3).tolist(), inhand_library_minus_standin_deg=round(dang, 3))
        T = T_std if inhand == 'standin' else T_lib
        if any(float(v) != 0.0 for v in inhand_err):
            T = apply_inhand_error(T, inhand_err)                  # amend. 6: stated in-hand error (part frame)
            rec['inhand_used'] = np.round(T, 6).tolist()
        # planner input: the frozen posture with the left offset (the grip is not an input; the planner's fingers are its own)
        start_m = T_hold + L
        q_now = np.array(bench.d.qpos[:50], float)
        q_now[7 + np.asarray(bench.order, int)] = start_m
        q_now[:7] = plan_base
        z_c = _tplace.PLACE_ZC_PART1_D01 if (dest == 'D01' and cand['id'].startswith('part1')) else zc
        t_wall = _time.perf_counter()
        try:
            P2 = InsertPlanner(root, dest, plan_base, torso_align=np.array([-0.2, 0., 0.]),
                               torso_end=np.array([0.85, 0.30, 0.40]), z_c=z_c)
            P2.arm.ik_restart = _tplace.IK_RESTART
            rec['y_c_nominal_m'] = float(P2.y_c)
            if SETTLE_REPLAN_DY != 0.0:
                P2.y_c = float(P2.y_c) + float(SETTLE_REPLAN_DY)      # lateral insertion target (amendment 2)
            rec['y_c_used_m'] = float(P2.y_c)
            segs = P2.plan(q_now, T, cand, hold_fingers=np.asarray(q_hold[43:50], float), closed_from_hold=True,
                           **dict(_tplace.PLACE_SETTINGS, squeeze=0.0))
        except (Unreachable, ValueError) as exc:
            rec.update(plan_wall_s=round(_time.perf_counter() - t_wall, 2), reason=str(exc)[:200])
            return _refuse(bench, rec, 'planner refused: hold continues, no motion')
        t_plan = _time.perf_counter() - t_wall           # planner wall time: the simulated planning hold (checks below are not held)
        segs = [s for s in segs if s[0] != 'raise trim']
        # evaluation only (REPLAN_NOTES amend. 5, retract clearance): the planner's own stage rows, and the hand-to-rack minimum of
        # the release and retract postures with their own finger command against the last released finger command
        rec['planner_stage_hand_rack_mm'] = {r['stage']: r.get('hand_rack_min_mm') for r in (P2.report.get('stages') or [])}
        rec['finger_check_evaluation_only'] = _finger_check(P2, plan_base, bench.order, segs)
        if not segs or segs[0][0] != 'align at mouth':
            rec.update(plan_wall_s=round(_time.perf_counter() - t_wall, 2))
            return _refuse(bench, rec, 'planner refused: no align stage in the new plan; hold continues, no motion')
        if REHEARSAL_END_INSERT:
            try:
                segs = truncate_to_insert(segs)
            except ValueError as exc:
                return _refuse(bench, rec, 'planner refused: %s; hold continues, no motion' % str(exc)[:120])
        # the planner's postures carry the left offset (it was in its input); they are returned in planned space
        segs = [(sg[0], sg[1], np.asarray(sg[2], float) - L, np.asarray(sg[3], float)) for sg in segs]
        P0, F0 = np.asarray(segs[0][2], float)[0].copy(), np.asarray(segs[0][3], float)[0].copy()
        if waist_hold:
            # DIAGNOSTIC (REPLAN_NOTES amend. 8 item A1): the waist is held at its value at the freeze through bridge and align.
            # The planner's arm postures are kept; only the waist columns are replaced. Insert keeps the planner's waist (switch recorded).
            wi = np.array([a for a in range(bench.m.nu) if 'waist' in bench.m.joint(bench.m.actuator_trnid[a, 0]).name], int)
            Hw = np.asarray(T_hold, float)[wi].copy()
            rec['waist_hold'] = dict(mode='A1 waist held through bridge and align (arm postures from the planner, not re-solved)', actuators=wi.tolist(),
                                     diagnostic='DIAGNOSTIC: assumes a planner time not yet reached; cannot count toward any criterion',
                                     held=np.round(Hw, 5).tolist(), planner_bridge_end_waist_dev_rad=round(float(np.max(np.abs(P0[wi] - Hw))), 5))
            P0 = P0.copy()
            P0[wi] = Hw
            new_segs = []
            for sg in segs:
                if sg[0] == 'align at mouth':
                    A0 = np.array(sg[2], float, copy=True)
                    A = A0.copy()
                    A[:, wi] = Hw

                    def _wrist(rows):
                        out = []
                        for r in rows:
                            q43 = np.zeros(bench.m.nq - 7)
                            q43[np.asarray(bench.order, int)] = r
                            out.append(bench.base_comp._fk(np.asarray(plan_base, float), q43)[0])
                        return np.asarray(out, float)
                    # the arm is NOT re-solved: the wrist displacement the held waist causes, against the planner's own align rows
                    dw = 1e3 * np.linalg.norm(_wrist(A) - _wrist(A0), axis=1)
                    rec['waist_hold']['align_wrist_dev_mm_max'] = round(float(np.max(dw)), 2)
                    rec['waist_hold']['align_wrist_dev_mm_end'] = round(float(dw[-1]), 2)
                    sg = (sg[0], sg[1], A, sg[3])
                new_segs.append(sg)
            segs = new_segs
            al = [sg for sg in segs if sg[0] == 'align at mouth']
            ins = [sg for sg in segs if sg[0] == 'insert']
            if al and ins:
                rec['waist_hold']['align_to_insert_waist_step_rad'] = round(float(np.max(np.abs(
                    np.asarray(ins[0][2], float)[0, wi] - np.asarray(al[0][2], float)[-1, wi]))), 5)
        D, big = bridge_duration(T_hold, P0)
        if waist_speed_limit is not None:
            # DIAGNOSTIC (REPLAN_NOTES amend. 9, waist speed limit): the bridge and every later planned segment are stretched so
            # that no waist joint exceeds the limit; the correction stays on. The record keeps the factors and the peaks.
            wi = np.array([a for a in range(bench.m.nu) if 'waist' in bench.m.joint(bench.m.actuator_trnid[a, 0]).name], int)
            pk_b = waist_peak_speed(np.stack([T_hold, P0]), D, wi)
            k_b = stretch_factor(pk_b, waist_speed_limit)
            D_before = D
            D = D * k_b
            peaks_before = [round(waist_peak_speed(np.asarray(sg[2], float), sg[1], wi), 4) for sg in segs]
            segs = [(sg[0], sg[1] * stretch_factor(waist_peak_speed(sg[2], sg[1], wi), waist_speed_limit),
                     np.asarray(sg[2], float), sg[3]) for sg in segs]
            rec['waist_speed_limit'] = dict(limit_rad_s=float(waist_speed_limit), bridge_peak_before_rad_s=round(pk_b, 4),
                                            bridge_D_before_s=round(D_before, 4), bridge_k=round(k_b, 4),
                                            segment_peaks_before_rad_s=peaks_before,
                                            segment_k=[round(stretch_factor(p, waist_speed_limit), 4) for p in peaks_before],
                                            diagnostic='DIAGNOSTIC: waist speed limit (amend. 9); cannot count toward any criterion')
        rec.update(bridge_largest_joint_rad=round(big, 5), bridge_D_s=round(D, 4))
        if D > BRIDGE_MAX_S:
            rec.update(plan_wall_s=round(t_plan, 2))
            return _refuse(bench, rec, 'bridge refused: %.2f s exceeds %.1f s; hold continues, no motion' % (D, BRIDGE_MAX_S))
        bclr = bridge_clearance(P2, plan_base, bench.order, T_hold, P0, L, G, D)
        rec['bridge_clearance'] = bclr
        plan_wall = t_plan
        rec['plan_wall_s'] = round(plan_wall, 2)
        if hold_override_s is not None:
            # DIAGNOSTIC (REPLAN_NOTES amend. 7 item 4): the simulated planning hold is the stated time, not the measured one.
            # Assumes a planner time not yet reached; cannot count toward any criterion. The planner itself ran as usual.
            plan_wall = float(hold_override_s)
            rec.update(settle_hold_override_s=float(hold_override_s), measured_plan_wall_s=round(t_plan, 2),
                       diagnostic='DIAGNOSTIC: assumes a planner time not yet reached; cannot count toward any criterion')
        rec['bridge_check_wall_s'] = round(_time.perf_counter() - t_wall - t_plan, 2)
        if bclr['hand_min_mm'] < BRIDGE_CLEAR_MM or bclr['part_min_mm'] < BRIDGE_CLEAR_MM:
            return _refuse(bench, rec, 'bridge refused: clearance %.1f mm hand, %.1f mm part below %.0f mm; hold continues, no motion'
                           % (bclr['hand_min_mm'], bclr['part_min_mm'], BRIDGE_CLEAR_MM))
        rec['planner_first_minus_hold_max_rad'] = round(float(np.max(np.abs(P0 - T_hold))), 5)
        hold_ff = np.repeat(np.asarray(bench.reest_prev_ff, float)[None], 2, 0)
        head = [('planning hold', max(float(plan_wall), 1e-3), np.repeat(T_hold[None], 2, 0), hold_ff),
                ('bridge', D, np.stack([T_hold, P0]), np.stack([np.asarray(bench.reest_prev_ff, float), F0]))]
        rec.update(ok=True, action='replanned from the settled base; bridge then the new plan', simulated_planning_hold_s=round(max(float(plan_wall), 1e-3), 3),
                   stages=[h[0] for h in head] + [s[0] for s in segs])
        return head + segs

    return settle


def make_reestimate(root, cand, dest, q_hold, hold_dir, seed, ctx, zc=1.1232, dense_assoc=False):
    """DEVELOPMENT (NOTES 39ae amend. 8, --milestone-reestimate; evaluation fields are labelled). The hook after the
    'reestimate hold' stage. Policy inputs only: the wrist_cam depth frame at the encoder state, the encoders, the library
    prior (inverse of the candidate's T_part_hand), the public CAD path (inside estimate_from_sample), the run's calibration,
    and the gate's plan base (ctx['plan_base_used']). The simulator's part pose is read ONLY into the evaluation record
    (error_vs_truth) after the estimate is fixed; it never reaches the estimator or the planner.
    Refusal (estimator or planner): the remaining segments run as planned, and the record says so."""
    from . import transfer_place as _tplace
    hold_dir = Path(hold_dir)
    vroot = hold_dir / 'wrist_root'
    rng = np.random.default_rng([int(seed), 808])     # sensor noise stream, fixed per seed (not a truth input)
    # built eagerly so that a missing wrist root, calibration or renderer fails before any simulation
    sensor = WristSensor(vroot)
    calibration = calibration_for(vroot, hold_dir / 'inhand_calibration.json')

    def reest(bench, pending):
        rec = dict(hold_s=REESTIMATE_HOLD_S, t_s=round(float(bench.d.time), 4), truth_evaluation_only=None)
        bench.reest_record = rec
        rec['posture_evaluation_only'] = replan_posture(bench)   # NOTES 39bf: encoder and base posture at the replan instant
        if ctx.get('plan_base_used') is None:
            rec.update(ok=False, reason='no gate plan base', action='refused: remaining segments run as planned')
            return refused_hold(bench, rec)
        try:
            sample, frame_s = sensor.sample(bench.d, rng)
            prior = np.linalg.inv(np.asarray(cand['T_part_hand'], float))
            est = estimate_from_sample(sample, vroot, prior, calibration, dense_assoc=dense_assoc)
        except Exception as exc:      # a sensor or estimator error is an estimator result, not a crash of the run
            rec.update(ok=False, reason='sensor/estimator error: ' + str(exc)[:200],
                       action='refused: remaining segments run as planned')
            return refused_hold(bench, rec)
        T = est.get('T_wrist_part')
        rec.update(frame_s=round(float(frame_s), 6), ok=bool(est.get('ok')), reason=est.get('reason'),
                   inliers=est.get('inliers'), inlier_fraction=est.get('inlier_fraction'), residual_mm=est.get('residual_mm'),
                   sigma_t_mm=est.get('sigma_t_mm'), sigma_r_deg=est.get('sigma_r_deg'), points=est.get('points'),
                   dense_assoc=bool(dense_assoc),
                   registrations=[safe_registration_record(est, float(sample.t) - float(frame_s))])
        # EVALUATION ONLY: the simulator's wrist-to-part pose at this instant, read after the estimate is fixed
        if T is not None:
            err = error_vs_truth(T, bench.in_hand())
            rec.update(truth_evaluation_only=err, within_budget=within_budget(err),
                       budget=dict(mm=BUDGET_MM, deg=BUDGET_DEG))
        if not est.get('ok') or T is None:
            rec['action'] = 'estimator refused: remaining segments run as planned'
            return refused_hold(bench, rec)
        z_c = _tplace.PLACE_ZC_PART1_D01 if (dest == 'D01' and cand['id'].startswith('part1')) else zc
        P2 = InsertPlanner(root, dest, np.asarray(ctx['plan_base_used'], float), torso_align=np.array([-0.2, 0., 0.]),
                           torso_end=np.array([0.85, 0.30, 0.40]), z_c=z_c)
        P2.arm.ik_restart = _tplace.IK_RESTART
        # policy-side state only: encoders, and the gate's plan base in place of the simulator's floating-base pose
        q_now = np.array(bench.d.qpos[:50], float)
        q_now[:7] = np.asarray(ctx['plan_base_used'], float)
        try:
            segs = P2.plan(q_now, np.asarray(T, float), cand, hold_fingers=np.asarray(q_hold[43:50], float), closed_from_hold=True,
                           **dict(_tplace.PLACE_SETTINGS, squeeze=0.0))
        except (Unreachable, ValueError) as exc:
            rec['action'] = 'replan refused: remaining segments run as planned'
            rec['replan_reason'] = str(exc)[:200]
            return refused_hold(bench, rec)
        # amendment 8: the planned raise trim is dropped; the new align, insert, set-down, release and retract run
        segs = [s for s in segs if s[0] != 'raise trim']
        if not segs or segs[0][0] != 'align at mouth':
            rec['action'] = 'replan refused: no align stage in the new plan; remaining segments run as planned'
            return refused_hold(bench, rec)
        prev = np.asarray(getattr(bench, 'reest_prev_cmd'), float)
        first = np.asarray(segs[0][2], float)[0]
        arm = slice(29, 36)     # right arm, motor order (Bench.order)
        measured = np.asarray(bench.d.qpos[7:50][bench.order], float)
        rec.update(action='replanned from the estimate', stages=[s[0] for s in segs],
                   continuity=dict(first_cmd_minus_hold_cmd_max_rad=round(float(np.max(np.abs(first - prev))), 5),
                                   first_cmd_minus_hold_cmd_arm_max_rad=round(float(np.max(np.abs(first[arm] - prev[arm]))), 5),
                                   hold_end_measured_minus_hold_cmd_arm_max_rad=round(float(np.max(np.abs(measured[arm] - prev[arm]))), 5)))
        return list(segs)

    return reest


ORACLE_LABEL = 'oracle diagnostic, not policy'


def oracle_output(payload, on):
    """ORACLE DIAGNOSTIC, NOT POLICY (NOTES 39bd): every output of --oracle-replan carries ORACLE_LABEL. With the flag off the
    payload is returned unchanged (the same object)."""
    if not on:
        return payload
    if isinstance(payload, dict):
        return {'oracle_diagnostic': ORACLE_LABEL, **payload}
    return {'oracle_diagnostic': ORACLE_LABEL, 'payload': payload}


def make_oracle_replan(root, dest, cand, q_hold, ctx, zc=1.1232):
    """ORACLE DIAGNOSTIC, NOT POLICY (NOTES 39bd; bench flag --oracle-replan, default off). The align-end replan of
    make_reestimate with the in-hand pose taken from the simulator's recorded truth at the end of the reestimate hold
    (bench.in_hand()), in place of the policy estimate. It asks whether the placement stages can execute when the in-hand
    pose is known. Everything else is as in make_reestimate: the encoders, the gate's plan base (ctx['plan_base_used']),
    the hold fingers and the placement settings. Truth enters the planner here by design, so this function must never be
    reached from the engine, the station or a policy module (test_oracle_replan)."""
    from . import transfer_place as _tplace

    def reest(bench, pending):
        rec = dict(oracle_diagnostic=ORACLE_LABEL, mode='oracle truth at hold end', hold_s=REESTIMATE_HOLD_S,
                   t_s=round(float(bench.d.time), 4))
        bench.reest_record = rec
        rec['posture_evaluation_only'] = replan_posture(bench)   # NOTES 39bf: encoder and base posture at the replan instant
        if ctx.get('plan_base_used') is None:
            rec.update(ok=False, reason='no gate plan base', action='refused: remaining segments run as planned')
            return refused_hold(bench, rec)
        T = np.asarray(bench.in_hand(), float)
        rec['in_hand_truth_used'] = T.tolist()
        z_c = _tplace.PLACE_ZC_PART1_D01 if (dest == 'D01' and cand['id'].startswith('part1')) else zc
        P2 = InsertPlanner(root, dest, np.asarray(ctx['plan_base_used'], float), torso_align=np.array([-0.2, 0., 0.]),
                           torso_end=np.array([0.85, 0.30, 0.40]), z_c=z_c)
        P2.arm.ik_restart = _tplace.IK_RESTART
        q_now = np.array(bench.d.qpos[:50], float)
        q_now[:7] = np.asarray(ctx['plan_base_used'], float)
        try:
            segs = P2.plan(q_now, T, cand, hold_fingers=np.asarray(q_hold[43:50], float), closed_from_hold=True,
                           **dict(_tplace.PLACE_SETTINGS, squeeze=0.0))
        except (Unreachable, ValueError) as exc:
            rec.update(action='replan refused: remaining segments run as planned', replan_reason=str(exc)[:200])
            return refused_hold(bench, rec)
        segs = [s for s in segs if s[0] != 'raise trim']
        if not segs or segs[0][0] != 'align at mouth':
            rec['action'] = 'replan refused: no align stage in the new plan; remaining segments run as planned'
            return refused_hold(bench, rec)
        prev = np.asarray(getattr(bench, 'reest_prev_cmd'), float)
        first = np.asarray(segs[0][2], float)[0]
        arm = slice(29, 36)     # right arm, motor order (Bench.order)
        measured = np.asarray(bench.d.qpos[7:50][bench.order], float)
        rec.update(action='replanned from the oracle truth', stages=[s[0] for s in segs],
                   continuity=dict(first_cmd_minus_hold_cmd_max_rad=round(float(np.max(np.abs(first - prev))), 5),
                                   first_cmd_minus_hold_cmd_arm_max_rad=round(float(np.max(np.abs(first[arm] - prev[arm]))), 5),
                                   hold_end_measured_minus_hold_cmd_arm_max_rad=round(float(np.max(np.abs(measured[arm] - prev[arm]))), 5)))
        return list(segs)

    return reest


TRANSITION_MIN_S = 0.5     # DEVELOPMENT (NOTES 39ae amend. 9): the transition lasts at least this long
TRANSITION_MAX_S = 2.0     # and at most this long; a longer transition refuses the replan (flag-off remainder runs)
TRANSITION_RATE_FLOOR = 0.5  # rad/s, declared: rate reference for joints that do not move in the raise trim
FUSE_STAGES = 10           # the 1.0 s hold in 0.1 s stages (fused mode only)


def capture_raise_rate(bench, name, angles, seconds, reest_fn):
    """DEVELOPMENT (NOTES 39ae amend. 9 correction): the fused transition's rate reference is the raise trim's peak planned
    rate. Only the raise trim stage sets it, and only when the hook is the fused one (stages > 1). The align-at-mouth stage
    holds a constant posture, so its planned rate is zero and it is never used."""
    if name == 'raise trim' and getattr(reest_fn, 'stages', 1) > 1:
        bench.reest_raise_rate = align_peak_rate(angles, seconds)


def align_peak_rate(angles, seconds):
    """Peak planned rate per joint (motor order) of a smoothstep segment: the bench's own rate reference."""
    u = np.linspace(0., 1., 401)
    return np.max(np.abs(np.stack([planned_rate(angles, x, seconds) for x in u])), axis=0)


def transition_stage(prev, first, prev_ff, first_ff, rate):
    """DEVELOPMENT (NOTES 39ae amend. 9, corrected). Smoothstep from the hold command to the replanned first command, all
    43 joints and the feedforward. R_j = max(rate_j, TRANSITION_RATE_FLOOR) with rate the raise trim's peak planned rate.
    D = max(TRANSITION_MIN_S, max_j 1.5 |delta_j| / R_j); the peak planned rate of this two-row smoothstep is 1.5 |delta| / D,
    so no joint is commanded faster than R_j. D above TRANSITION_MAX_S raises ValueError (the replan is refused).
    Returns (D, stage, limiting joint in motor order, R, step)."""
    prev, first = np.asarray(prev, float), np.asarray(first, float)
    R = np.maximum(np.asarray(rate, float), TRANSITION_RATE_FLOOR)
    step = np.abs(first - prev)
    need = 1.5 * step / R
    j = int(np.argmax(need))
    D = max(TRANSITION_MIN_S, float(need[j]))
    if D > TRANSITION_MAX_S:
        raise ValueError('transition %.2f s exceeds the %.1f s cap (joint %d, step %.4f rad)' % (D, TRANSITION_MAX_S, j, step[j]))
    stage = ('reestimate transition', D, np.stack([prev, first]),
             np.stack([np.asarray(prev_ff, float), np.asarray(first_ff, float)]))
    return D, stage, j, R, step


# DEVELOPMENT (NOTES 39bh, --sensed-replan, default off; env TRIM_REPLAN_SENSED_BASE=1): the fused replan takes its planner
# base from the policy-side base at the replan instant instead of the gate's plan base. The sensed base is the plan base with
# the leg odometry (absolute x, y in the plan frame); z is the plan z (not re-measured: a known residual of about 3 mm); attitude is the IMU quaternion (gyro-integrated).
# No simulator truth is read. A sensed base outside the box below is refused (stop and hold, no insert). The box is the largest
# drift from the gate base at which the planner accepted, in both 39bh replays (fraction 0.5 of the gate-to-true path): 24 mm
# in x, 46 mm in y, 9.5 deg in yaw. It is a refusal box, not a verified region; the planner's own refusal remains the gate.
SENSED_TOL_XY_MM = (24.0, 46.0)
SENSED_TOL_YAW_DEG = 9.5


def _yaw_q(q):
    """Yaw (rad) of a wxyz quaternion (evaluation and tolerance checks only)."""
    from scipy.spatial.transform import Rotation as _R
    return float(_R.from_quat([q[1], q[2], q[3], q[0]]).as_euler('ZYX')[0])


def sensed_base(bench, plan_base7):
    """Policy-side base at the replan instant (see the comment above). Returns (base7, check dict). No truth is read."""
    from scipy.spatial.transform import Rotation as _R
    odo_now = _odo_xy(bench.stand)       # odometry is seeded from the draw base, so it is the absolute x, y in the plan frame
    q_imu = np.asarray(bench.stand.imu, float)
    q_imu = q_imu / np.linalg.norm(q_imu)
    xy = np.asarray(odo_now, float)
    base7 = np.r_[xy, float(plan_base7[2]), q_imu]

    def yaw(q):
        return float(_R.from_quat([q[1], q[2], q[3], q[0]]).as_euler('ZYX')[0])
    dxy = 1000. * (xy - np.asarray(plan_base7[:2], float))
    dyaw = float(np.degrees(np.arctan2(np.sin(yaw(q_imu) - yaw(np.asarray(plan_base7[3:7], float))),
                                       np.cos(yaw(q_imu) - yaw(np.asarray(plan_base7[3:7], float))))))
    inside = bool(abs(dxy[0]) <= SENSED_TOL_XY_MM[0] and abs(dxy[1]) <= SENSED_TOL_XY_MM[1] and abs(dyaw) <= SENSED_TOL_YAW_DEG)
    check = dict(dx_mm=round(float(dxy[0]), 2), dy_mm=round(float(dxy[1]), 2), dyaw_deg=round(dyaw, 2), inside_tolerance=inside,
                 tolerance=dict(xy_mm=list(SENSED_TOL_XY_MM), yaw_deg=SENSED_TOL_YAW_DEG), source='policy: leg odometry and IMU attitude')
    return base7, check


def make_reestimate_fused(root, cand, dest, q_hold, hold_dir, seed, ctx, fuse=3, zc=1.1232, dense_assoc=False):
    """DEVELOPMENT (NOTES 39ae amend. 9 design; --milestone-reestimate-fuse, default off). The last `fuse` frames of the
    1.0 s hold, one per 0.1 s stage, each estimated at its own tick (sample built from the bench state at that tick, so the
    frame age is 0). Fused estimate = mean translation and mean rotation (scipy Rotation.mean) of the accepted frames (needs 2 or more);
    otherwise the flag-off remainder runs as planned. The truth is read only after each estimate is fixed (evaluation)."""
    from . import transfer_place as _tplace
    from .reestimate import mean_pose as _mean_pose
    if fuse != 3:
        raise ValueError('the registered fusion is three frames (NOTES 39ae amend. 9)')
    hold_dir = Path(hold_dir)
    vroot = hold_dir / 'wrist_root'
    rng = np.random.default_rng([int(seed), 808])     # sensor noise stream, fixed per seed (not a truth input)
    sensor = WristSensor(vroot)
    calibration = calibration_for(vroot, hold_dir / 'inhand_calibration.json')
    prior = np.linalg.inv(np.asarray(cand['T_part_hand'], float))
    st = dict(count=0, frames=[])

    def frame(bench):
        sample, frame_s = sensor.sample(bench.d, rng)
        est = estimate_from_sample(sample, vroot, prior, calibration, dense_assoc=dense_assoc)
        f = dict(t=round(float(bench.d.time), 4), frame_s=round(float(frame_s), 6), ok=bool(est.get('ok')),
                 reason=est.get('reason'), inliers=est.get('inliers'), residual_mm=est.get('residual_mm'),
                 sigma_t_mm=est.get('sigma_t_mm'), sigma_r_deg=est.get('sigma_r_deg'), T=None,
                 registration=safe_registration_record(est, float(sample.t) - float(frame_s)))
        if est.get('ok'):
            f['T'] = np.asarray(est['T_wrist_part'], float)
        # EVALUATION ONLY: the simulator's in-hand pose at this tick, read after the estimate is fixed
        f['truth_evaluation_only'] = error_vs_truth(f['T'], bench.in_hand()) if f['T'] is not None else None
        return f

    def reest(bench, pending):
        st['count'] += 1
        if st['count'] <= FUSE_STAGES - fuse:
            return pending
        try:
            st['frames'].append(frame(bench))
        except Exception as exc:      # a sensor or estimator error is an estimator result, not a crash of the run
            st['frames'].append(dict(t=round(float(bench.d.time), 4), ok=False, T=None, reason='sensor/estimator error: ' + str(exc)[:200]))
        if st['count'] < FUSE_STAGES:
            return pending
        rec = dict(mode='fused', fuse=fuse, hold_s=REESTIMATE_HOLD_S, t_end_s=round(float(bench.d.time), 4),
                   frames=[{k: v for k, v in f.items() if k != 'T'} for f in st['frames']], truth_evaluation_only=None)
        bench.reest_record = rec
        rec['posture_evaluation_only'] = replan_posture(bench)   # NOTES 39bf: encoder and base posture at the replan instant
        acc = [f for f in st['frames'] if f['ok']]
        if ctx.get('plan_base_used') is None:
            rec.update(ok=False, reason='no gate plan base', action='refused: remaining segments run as planned')
            return refused_hold(bench, rec)
        if len(acc) < 2:
            rec.update(ok=False, reason='fewer than 2 accepted frames', action='refused: remaining segments run as planned')
            return refused_hold(bench, rec)
        T = _mean_pose([f['T'] for f in acc])
        rec.update(ok=True, accepted=len(acc), reason='fused', action='replanned from the fused estimate')
        rec['T_wrist_part_policy'] = np.round(np.asarray(T, float), 6).tolist()     # the policy's estimate (not truth)
        rec['truth_evaluation_only'] = error_vs_truth(T, bench.in_hand())
        rec['budget'] = dict(mm=BUDGET_MM, deg=BUDGET_DEG)
        z_c = _tplace.PLACE_ZC_PART1_D01 if (dest == 'D01' and cand['id'].startswith('part1')) else zc
        base_used = np.asarray(ctx['plan_base_used'], float)
        if _os_bench.environ.get('TRIM_REPLAN_SENSED_BASE', '0') == '1':
            # DEVELOPMENT (NOTES 39bh): the planner base is the policy-side base at this instant (no truth read)
            base_used, sb = sensed_base(bench, base_used)
            rec['sensed_base'] = sb
            rec['sensed_base7'] = np.round(np.asarray(base_used, float), 6).tolist()
            if not sb['inside_tolerance']:
                rec.update(ok=False, action='refused: sensed base outside the tolerance box, stop and hold, no insert')
                return refused_hold(bench, rec)
            if bench.base_comp is not None:
                # the plan is now made at the sensed base: the compensation reference is recaptured with the same sensor sample
                # (otherwise the correction would undo the drift already planned for)
                bench.base_comp.capture(float(bench.d.time), bench.stand.imu.copy(), _odo_xy(bench.stand))
            # EVALUATION ONLY: the sensed base against the simulator's pelvis pose at this instant (never fed back)
            tr = np.asarray(bench.d.qpos[:7], float)
            rec['sensed_base_error_vs_truth_evaluation_only'] = dict(
                dxy_mm=round(float(1000*np.hypot(*(base_used[:2]-tr[:2]))), 2),
                dyaw_deg=round(float(np.degrees(np.arctan2(np.sin(_yaw_q(base_used[3:7])-_yaw_q(tr[3:7])), np.cos(_yaw_q(base_used[3:7])-_yaw_q(tr[3:7]))))), 2))
        P2 = InsertPlanner(root, dest, base_used, torso_align=np.array([-0.2, 0., 0.]),
                           torso_end=np.array([0.85, 0.30, 0.40]), z_c=z_c)
        P2.arm.ik_restart = _tplace.IK_RESTART
        q_now = np.array(bench.d.qpos[:50], float)
        q_now[:7] = base_used
        try:
            segs = P2.plan(q_now, np.asarray(T, float), cand, hold_fingers=np.asarray(q_hold[43:50], float), closed_from_hold=True,
                           **dict(_tplace.PLACE_SETTINGS, squeeze=0.0))
        except (Unreachable, ValueError) as exc:
            rec.update(ok=False, action='replan refused: remaining segments run as planned', replan_reason=str(exc),
                       replan_failure=P2.report.get('failure'), replan_release_open=P2.report.get('release_open'))
            return refused_hold(bench, rec)
        segs = [sg for sg in segs if sg[0] != 'raise trim']
        if not segs or segs[0][0] != 'align at mouth':
            rec.update(ok=False, action='replan refused: no align stage in the new plan; remaining segments run as planned')
            return refused_hold(bench, rec)
        prev = np.asarray(bench.reest_prev_cmd, float)
        first = np.asarray(segs[0][2], float)[0]
        try:
            if getattr(bench, 'reest_raise_rate', None) is None:
                raise ValueError('no raise trim rate reference recorded')
            D, trans, j, R, step = transition_stage(prev, first, bench.reest_prev_ff, np.asarray(segs[0][3], float)[0],
                                                    bench.reest_raise_rate)
        except ValueError as exc:
            rec.update(ok=False, action='transition refused: remaining segments run as planned', replan_reason=str(exc)[:200])
            return refused_hold(bench, rec)
        rec['transition'] = dict(seconds=round(D, 4), limiting_joint_motor_index=j,
                                 step_rad=[round(float(x), 5) for x in step], rate_ref_rad_s=[round(float(x), 4) for x in R],
                                 step_max_rad=round(float(step.max()), 5), step_arm_max_rad=round(float(step[29:36].max()), 5))
        rec['stages'] = [s_[0] for s_ in segs]
        measured = np.asarray(bench.d.qpos[7:50][bench.order], float)
        rec['continuity'] = dict(hold_end_measured_minus_hold_cmd_arm_max_rad=round(float(np.max(np.abs(measured[29:36] - prev[29:36]))), 5))
        return [trans] + list(segs)

    reest.stages = FUSE_STAGES
    return reest


def grasp_time_estimate(root, cand, hold_dir, seed, frames=3, dense_assoc=False):
    """DEVELOPMENT (NOTES 39ae amend. 10, --no-truth-plan). The policy's own in-hand estimate at the grasp: `frames` wrist_cam
    depth frames rendered from the hold run's wrist root at the recorded hold posture (independent sensor noise, fixed per
    seed), each through the policy estimator with the library prior, the public CAD path and the run's calibration. The
    accepted frames are fused by mean pose. The simulator's part pose enters only the depth render (what the camera sees);
    the estimator and the planner receive the sensor sample, the prior, the CAD path and the calibration only.
    Returns (T_wrist_part or None, record with the policy's own fields). The truth error is added by the caller as evaluation."""
    from .reestimate import mean_pose as _mean_pose
    hold_dir = Path(hold_dir)
    vroot = hold_dir / 'wrist_root'
    sensor = WristSensor(vroot)
    calibration = calibration_for(vroot, hold_dir / 'inhand_calibration.json')
    prior = np.linalg.inv(np.asarray(cand['T_part_hand'], float))
    m = model(scene_for('S15', 'standard', True, ROOT))
    d = mj.MjData(m)
    d.qpos[:] = np.asarray(np.load(hold_dir / 'trajectory.npz', allow_pickle=True)['final_qpos'], float)
    mj.mj_forward(m, d)
    rng = np.random.default_rng([int(seed), 909])     # sensor noise stream for the grasp-time estimate (not a truth input)
    recs, got = [], []
    for i in range(frames):
        sample, frame_s = sensor.sample(d, rng)
        est = estimate_from_sample(sample, vroot, prior, calibration, dense_assoc=dense_assoc)
        recs.append(dict(i=i, ok=bool(est.get('ok')), reason=est.get('reason'), inliers=est.get('inliers'),
                         residual_mm=est.get('residual_mm'), sigma_t_mm=est.get('sigma_t_mm'),
                         registration=safe_registration_record(est, float(sample.t) - float(frame_s)), dense_assoc=bool(dense_assoc)))
        if est.get('ok') and est.get('T_wrist_part') is not None:
            got.append(np.asarray(est['T_wrist_part'], float))
    if not got:
        return None, dict(ok=False, frames=recs, action='no grasp-time estimate: the run is not planned')
    T = got[0] if len(got) == 1 else _mean_pose(got)
    return T, dict(ok=True, accepted=len(got), frames=recs, fusion='mean pose of accepted frames' if len(got) > 1 else 'single')


def diag_guard(res):
    """DEVELOPMENT (NOTES 39ae amend. 6): with --diag-rigid-base the result carries no placement score or gate pass. Score keys
    (DIAG_SCORE_KEYS) and gate pass_rule are moved under diag_placement_measures and set to None, at the top level, inside
    res['stand']['gate'] and inside res['pre_push'] (place_eval, gate). Failure strings that are not score names stay in
    'failed_reasons'. Measurements that are not pass/fail stay in the result."""
    if res.get('milestone_pass') not in (None, False):
        raise ValueError('refused: a milestone pass output is not produced with --diag-rigid-base')
    out, meas = dict(res), {}
    failed = out.get('failed')
    if isinstance(failed, list):
        out['failed_reasons'] = [f for f in failed if not any(str(f).startswith(k) for k in DIAG_SCORE_KEYS + ('pre-push',))]
        meas['failed'] = failed
    for k in DIAG_SCORE_KEYS:
        if k in out:
            meas.setdefault(k, out[k])
            out[k] = None
    if isinstance(out.get('stand'), dict):
        out['stand'] = dict(out['stand'])
    for holder in (out, out.get('stand') if isinstance(out.get('stand'), dict) else None):
        g = holder.get('gate') if isinstance(holder, dict) else None
        if isinstance(g, dict) and 'pass_rule' in g:
            meas.setdefault('gate_pass_rule', g['pass_rule'])
            holder['gate'] = dict(g, pass_rule=None)
    pp = out.get('pre_push')
    if isinstance(pp, dict):
        pp = dict(pp)
        if 'place_eval' in pp:
            meas['pre_push_place_eval'] = pp.pop('place_eval')
        if 'gate' in pp:
            meas['pre_push_gate'] = pp.pop('gate')
        if 'stable' in pp:
            meas['pre_push_stable'] = pp.pop('stable')
        out['pre_push'] = pp
    out['diag_placement_measures'] = meas
    out['scored'] = False
    out['diag_label'] = DIAG_LABEL
    return out


def diag_record(rec):
    """DEVELOPMENT (NOTES 39ae amend. 6): the instrument's own record as plain lists (the pelvis error series and stage maxima)."""
    if not rec:
        return dict(label=DIAG_LABEL, engaged=False)
    return dict(label=DIAG_LABEL, engaged=True, jump_mm=rec['jump_mm'], jump_deg=rec['jump_deg'],
                engage_t=round(float(rec['t0']), 3), recapture_t=rec['recapture_t'],
                plan_base=[round(float(v), 6) for v in rec['target']],
                stage_pelvis_error=rec['stage'], series_every_10_ticks=rec['series'])


def reference_mode_record(sonic_ref):
    """Result-record fields for the SONIC arm/waist reference mode of this run (--sonic-ref). Added 39bi so that a result
    states which mode it used; the stand record's own sonic_ref is the stand's construction constant and is not the run mode.
    The value is the requested mode; live mode only acts when a SONIC stand runs (--stand gate or hold).
    Default ('stand') leaves the simulation unchanged."""
    if sonic_ref not in ('stand', 'live'):
        raise ValueError('sonic_ref must be stand or live, got %r' % (sonic_ref,))
    return dict(sonic_ref_mode=str(sonic_ref), sonic_ref_live=bool(sonic_ref == 'live'))


def main(argv=None):
    # DEVELOPMENT (NOTES 39bh): the sensed-replan and yaw-hold flags are read from the environment; clear any value a previous
    # call in this process left behind. They are set again below only when their flags are given and accepted.
    _os_bench.environ.pop('TRIM_STAND_YAW_HOLD', None)
    _os_bench.environ.pop('TRIM_REPLAN_SENSED_BASE', None)
    ap = argparse.ArgumentParser(description='DEVELOPMENT BENCH, not a pipeline trial (simulation only).')
    ap.add_argument('--candidate', default='part1-83-66784-c80')
    ap.add_argument('--dest', default='D01')
    ap.add_argument('--err-mm', nargs=3, type=float, default=[0., 0., 0.],
                    help='in-hand estimate error (wrist frame, mm), given to the planner only')
    ap.add_argument('--dy', type=float, default=None, help='push offset dy (m); default: grid search')
    ap.add_argument('--dz', type=float, default=0.)
    ap.add_argument('--label', default='variant')
    ap.add_argument('--squeeze', type=float, default=0., help='extra closure before the raise (fraction of close-open)')
    ap.add_argument('--raise-order', default='pitch', choices=['pitch', 'slerp'])
    ap.add_argument('--mode', default='push', choices=['push', 'insert'], help='insert: no push, stop then release')
    ap.add_argument('--zc', type=float, default=1.1232, help='insert height of the opening centre (m)')
    ap.add_argument('--replan', action='store_true', help='closed loop: replan the rest after the raise')
    ap.add_argument('--place', action='store_true', help='place-then-release: lower to the floor, slow open, settle')
    ap.add_argument('--open-order', default='thumb_last', choices=['thumb_last', 'simultaneous', 'index_last'])
    ap.add_argument('--correct', action='store_true', help='closed-loop wrist correction on align, insert, lower')
    ap.add_argument('--release', default='open', choices=['open', 'limp'], help='place mode release: open or limp')
    ap.add_argument('--lean', action='store_true', help='place mode: part rests on the lean (-y) slot wall')
    ap.add_argument('--push', default='old', choices=['old', 'replan'],
                    help='replan: after the release, settle and retract, plan the push from the measured part pose '
                         '(replaces the old push; needs --place and no --dy)')
    ap.add_argument('--push-cap-rad', type=float, default=PUSH_CAP_RAD,
                    help='push force cap: right-arm tracking-error rise (rad) that stops the push early')
    ap.add_argument('--insert-depth-mm', type=float, default=0.,
                    help='insert mode: trailing-end target offset from the planned end (mm, +x deeper; 0 = planned end)')
    ap.add_argument('--part-roll-deg', type=float, default=0.,
                    help='insert mode: roll of the part about the slot axis (deg, 0 = planned orientation)')
    ap.add_argument('--retract-reverse', action='store_true',
                    help='insert mode: the release retract retraces the insert track (fingers held at the release posture)')
    ap.add_argument('--insert-stop-m', type=float, default=None,
                    help='insert mode: hand-to-rack clearance (m) that stops the insert (default PUSH_STOP_M; -1 = no stop)')
    ap.add_argument('--finger-open', nargs=3, type=float, default=None, metavar=('THUMB', 'MIDDLE', 'INDEX'),
                    help='insert mode: per-finger open fractions at the release (default: --open-frac for all)')
    ap.add_argument('--release-order', default=None, choices=['thumb_first'],
                    help='insert mode: thumb opens first, then the others (default: all together)')
    ap.add_argument('--est-dt-mm', nargs=3, type=float, default=None, metavar=('X', 'Y', 'Z'),
                    help='DEVELOPMENT: world perturbation of the planner estimate of the part position (mm); execution unchanged')
    ap.add_argument('--est-rot-deg', nargs=3, type=float, default=None, metavar=('X', 'Y', 'Z'),
                    help='DEVELOPMENT: world rotation perturbation of the planner estimate (rotvec, deg)')
    ap.add_argument('--exec-base-ey', type=float, default=None, help='DEVELOPMENT: executed dock base y offset (m); planner unchanged')
    ap.add_argument('--plan-base-ey', type=float, default=None,
                    help='DEVELOPMENT: dock base y the planner is given (m; default nominal). Informed-planner runs.')
    ap.add_argument('--plan-base-yaw-deg', type=float, default=None, help='DEVELOPMENT: dock base yaw the planner is given (deg)')
    ap.add_argument('--plan-base-dz-mm', type=float, default=0., help='DEVELOPMENT: planner base height offset (mm, default 0)')
    ap.add_argument('--plan-base-pitch-deg', type=float, default=0., help='DEVELOPMENT: planner base pitch (deg, default 0)')
    ap.add_argument('--plan-base-roll-deg', type=float, default=0., help='DEVELOPMENT: planner base roll (deg, default 0)')
    ap.add_argument('--exec-base-yaw-deg', type=float, default=None, help='DEVELOPMENT: executed dock base yaw offset (deg)')
    ap.add_argument('--exec-base-dr', type=float, default=None, metavar='METRES',
                    help='DEVELOPMENT (NOTES 39br task B, default off): executed dock base range offset (m, +back); planner unchanged')
    ap.add_argument('--planted-base', default=None, choices=('V0', 'V1', 'V2', 'V3'),
                    help='DEVELOPMENT (NOTES 39bu, default off): base comp in the hold from the planted-foot estimate (needs --base-comp and a stand); variant as in 39bu')
    ap.add_argument('--policy-log', action='store_true',
                    help='DEVELOPMENT (NOTES 39bt step A, default off): add the policy-side readings to each rack-log tick (needs --log-rack and a stand)')
    ap.add_argument('--raise-plan-ref', action='store_true',
                    help='DEVELOPMENT (NOTES 39br task B, default off): plan the raise from RAISE_PLAN_BASE_REF, not the measured base')
    ap.add_argument('--raise-hold-s', type=float, default=None, metavar='SECONDS',
                    help='DEVELOPMENT (NOTES 39br task B, default off): run the raise guard, then the raise and a hold of SECONDS; no insert')
    ap.add_argument('--staged', action='store_true',
                    help='DEVELOPMENT: plan with the carry placement planner (staged search, PLACE_SETTINGS); needs --mode insert')
    ap.add_argument('--offset-range-m', type=float, default=0.,
                    help='DEVELOPMENT sweep: dock base range offset (m, +back); the plan is made from the offset base')
    ap.add_argument('--offset-lat-m', type=float, default=0.,
                    help='DEVELOPMENT sweep: dock base lateral offset (m, bench y); the plan is made from the offset base')
    ap.add_argument('--offset-yaw-deg', type=float, default=0.,
                    help='DEVELOPMENT sweep: dock base yaw offset (deg); the plan is made from the offset base')
    ap.add_argument('--inhand-mm', nargs=3, type=float, default=None, metavar=('X', 'Y', 'Z'),
                    help='DEVELOPMENT: ACTUAL in-hand pose translation error (mm, world): execution and estimate from it')
    ap.add_argument('--inhand-deg', nargs=3, type=float, default=None, metavar=('X', 'Y', 'Z'),
                    help='DEVELOPMENT: ACTUAL in-hand pose rotation error (rotvec, deg, about the part origin)')
    ap.add_argument('--stall-detector', action='store_true',
                    help='DEVELOPMENT, default off: proprioceptive insert stall detector; trip stops the insert and backs out')
    ap.add_argument('--stall-thresh-rad', type=float, default=STALL_LEG_RAD)
    ap.add_argument('--stall-ticks', type=int, default=STALL_TICKS)
    ap.add_argument('--stand', choices=['none', 'nominal', 'gate', 'hold', 'sonic_only'], default='none',
                    help='DEVELOPMENT: legs on the transfer navigation SONIC stand. nominal: fixed cold stand, nominal base. '
                         'gate: SONIC stand, level gate, measured base. hold: gate, then a static joint PD hold of the measured '
                         'posture for the insert. Warm start by default (--warm-json). Development only; gate pending.')
    ap.add_argument('--warm-json', default=None, help='DEVELOPMENT: settled stand for the warm start (insert_stand.load_warm)')
    ap.add_argument('--stand-cold', action='store_true', help='DEVELOPMENT: cold start from the dock hold posture (reference)')
    ap.add_argument('--hold-at', choices=['gate', 'lead_end'], default='gate', help='DEVELOPMENT: hold arm switch point (lead_end = diagnostic, no gate)')
    ap.add_argument('--stand-lead-s', type=float, default=1.5, help='DEVELOPMENT: SONIC lead-in before the gate (warm start)')
    ap.add_argument('--stand-pre-s', type=float, default=5.0, help='DEVELOPMENT: fixed stand before the settle (nominal arm)')
    ap.add_argument('--stand-plan-s', type=float, default=90.0, help='DEVELOPMENT: stand length (must outlast the run)')
    ap.add_argument('--settle-wait', action='store_true', help='DEVELOPMENT: plan after the gyro yaw rate settles (<0.5 deg/s over 1 s) or 10 s')
    ap.add_argument('--waist-search', action='store_true', help='DEVELOPMENT: plan through the waist search (reach study)')
    ap.add_argument('--milestone', action='store_true', help='DEVELOPMENT (NOTES 39ae): the commit 49f02773 milestone plan (measured closure, squeeze 0, set-down, swept release, reversed retract); needs the release flags in the environment; base comp stages widened to set-down and retract; finger grip-command offset')
    ap.add_argument('--milestone-tilt', action='store_true', help='DEVELOPMENT (NOTES 39ae amendment): with --milestone and --stand gate, the stand gate uses the tilt rule (settled attitude, |pitch| <= 8 deg, |roll| <= 2 deg) and the plan uses the measured roll and pitch')
    ap.add_argument('--base-comp', action='store_true', help='DEVELOPMENT: sensor-only base-motion compensation in insert/lower/release (needs --stand)')
    ap.add_argument('--only-s', type=float, default=15.0, help='DEVELOPMENT: sonic_only stand length, gate off')
    ap.add_argument('--base-comp-wide', action='store_true', help='DEVELOPMENT: base comp bounds 30 mm and 6 deg (for the arm-extension tilt)')
    ap.add_argument('--base-comp-bound-mm', type=float, default=None, help='DEVELOPMENT (NOTES 39bv, default off): base comp position bound in mm (needs --base-comp-bound-deg)')
    ap.add_argument('--base-comp-bound-deg', type=float, default=None, help='DEVELOPMENT (NOTES 39bv, default off): base comp rotation bound in deg (needs --base-comp-bound-mm)')
    ap.add_argument('--base-comp-no-waist', action='store_true', help='DEVELOPMENT (NOTES 39bv): base comp on the right arm only (no waist joints)')
    ap.add_argument('--base-comp-every', type=int, default=20, help='DEVELOPMENT (NOTES 39bw): correction solve period in ticks (default 20)')
    ap.add_argument('--base-comp-lead-tau', type=float, default=0.0, help='DEVELOPMENT (NOTES 39bw, LF, default off): feed-forward lead of the offset rate, seconds (0.037 registered)')
    ap.add_argument('--base-comp-waist-lp-tau', type=float, default=None, help='DEVELOPMENT (NOTES 39bw, W, default off): waist offset low-pass time constant, seconds; arm re-solved')
    ap.add_argument('--base-comp-rehearsal', action='store_true', help='DEVELOPMENT (NOTES 39by, default off): free-space rehearsal; guard re-referenced to the planned hand, reference captured once; needs --base-comp-guard')
    ap.add_argument('--base-comp-standoff-mm', type=float, default=0.0, help='DEVELOPMENT (NOTES 39by, default off): stand-off of the planned hand target AWAY from the rack (along -x in the plan frame), mm; needs --base-comp-rehearsal')
    ap.add_argument('--base-comp-ref-planned', action='store_true', help='DEVELOPMENT (NOTES 39bw, R, default off): balance reference without the correction')
    ap.add_argument('--base-comp-guard', action='store_true', help='DEVELOPMENT (NOTES 39bv amend. 2, default off): freeze the correction on predicted hand departure (15 mm) or hand speed (50 mm/s); needs --planted-base and --no-truth-plan')
    ap.add_argument('--sonic-ref', choices=['stand', 'live'], default='stand', help='DEVELOPMENT: stand = SONIC arm/waist reference fixed at the stand start (engine: carry target); live = follows the commanded posture')
    ap.add_argument('--tilt-trace', action='store_true', help='DEVELOPMENT: log IMU pitch/roll/yaw and odometry every 0.1 s (also on with --base-comp)')
    ap.add_argument('--dock-start', default=None, help='DEVELOPMENT: .npy 43-vector of the engine dock-ready joints; right arm, waist and hand start there, left arm stays at the hold')
    ap.add_argument('--dock-start-hand', choices=['dock', 'hold'], default='dock', help='DEVELOPMENT: right hand closure at the dock start (dock joints or the hold closure)')
    ap.add_argument('--raise-s', type=float, default=None, help='DEVELOPMENT: raise trim duration (planner RAISE_S, default 1.65 s)')
    ap.add_argument('--milestone-slow-raise', action='store_true',
                    help='DEVELOPMENT (NOTES 39ae amendment 3, default off): with --milestone, the raise trim lasts MILESTONE_SLOW_RAISE_S (3.3 s) instead of 1.65 s')
    ap.add_argument('--static-holds', action='store_true',
                    help='DEVELOPMENT (NOTES 39ae amendment 4, default off, diagnostic and evaluation only): with --milestone and --stand gate, '
                         'hold still STATIC_HOLD_S at the start, at the net hand rotations STATIC_HOLD_DEG along the raise trim and at the align pose; pads summarised per hold')
    ap.add_argument('--pre-raise-hold', default=None, help='DEVELOPMENT: trajectory.npz of the engine placement run; the bench starts at the dock joints, plays the recorded carry-to-hold transition in reverse, then plans from the recorded hold (rows 450..488 of base3-s9332-r1)')
    ap.add_argument('--pre-raise-hold-run', default=None, help='DEVELOPMENT: hold run for the in-hand transform (default: the bench hold run)')
    ap.add_argument('--pre-raise-direction', choices=['reverse', 'forward'], default='reverse', help='DEVELOPMENT: reverse = carry to hold (dock start); forward = hold to carry (from the bench hold start, no dock overlay)')
    ap.add_argument('--pre-hand', choices=['closed', 'recorded'], default='closed', help='DEVELOPMENT: finger command in the recorded transition: the library closure or the engine recorded finger angles')
    ap.add_argument('--start-state', default=None, help='DEVELOPMENT initial condition: trajectory.npz of an engine run; the full qpos at --start-t restores the bench (qvel 0), part included')
    ap.add_argument('--left-shoulder-pitch-offset', type=float, default=0.0, metavar='RAD',
                    help='DEVELOPMENT (REPLAN_NOTES item A, default 0 = off): left shoulder pitch offset (|rad| <= 0.3), ramped in over --left-ramp-s from the first tick of the stand stage; the left-arm record is kept')
    ap.add_argument('--left-offset-joints', default=None, metavar='NAME=RAD,...',
                    help='DEVELOPMENT (REPLAN_NOTES amend. 4): left-arm offsets by joint name (e.g. left_shoulder_pitch_joint=0.05,left_shoulder_roll_joint=0.05,left_elbow_joint=0.05); replaces --left-shoulder-pitch-offset when given')
    ap.add_argument('--left-ramp-s', type=float, default=2.0, metavar='SECONDS',
                    help='DEVELOPMENT (REPLAN_NOTES item A): ramp time of --left-shoulder-pitch-offset (default 2.0 s)')
    ap.add_argument('--settle-replan', type=float, default=None, metavar='SECONDS',
                    help='DEVELOPMENT (REPLAN_NOTES item B, default off): hold at the raise end with the correction on for SECONDS, then replan from the settled base; needs --planted-base, --base-comp-guard and --base-comp-rehearsal')
    ap.add_argument('--settle-inhand', choices=['standin', 'library'], default=None,
                    help='DEVELOPMENT (REPLAN_NOTES amend. 4; required with --settle-replan, no default): in-hand pose of the replan: standin = simulator wrist-to-part pose (labelled stand-in for the camera), library = the planner assumed pose')
    ap.add_argument('--settle-base', choices=['standin', 'nominal'], default=None,
                    help='DEVELOPMENT (REPLAN_NOTES amend. 6; required with --settle-replan, no default): planning base at the replan. standin = simulator base truth at the replan instant (LABELLED STAND-IN for the head-camera estimate) plus --settle-base-err; nominal = the policy base (raise reference plus planted-foot change, as in run 2)')
    ap.add_argument('--settle-base-err', type=float, nargs=6, default=[0.0] * 6, metavar=('X_MM', 'Y_MM', 'Z_MM', 'ROLL_DEG', 'PITCH_DEG', 'YAW_DEG'),
                    help='DEVELOPMENT (amend. 6, default 0): additive error of the planning base (standin mode); position in the world frame, attitude composed in the world frame')
    ap.add_argument('--settle-inhand-err', type=float, nargs=6, default=[0.0] * 6, metavar=('X_MM', 'Y_MM', 'Z_MM', 'ROLL_DEG', 'PITCH_DEG', 'YAW_DEG'),
                    help='DEVELOPMENT (amend. 6, default 0): additive error of the in-hand transform, in the part frame (T times the error transform)')
    ap.add_argument('--settle-replan-dy', type=float, default=0.0, metavar='METRES',
                    help='DEVELOPMENT (REPLAN_NOTES item B, default 0): lateral shift of the replanned insertion goal in the plan frame, |m| <= 0.03; needs --settle-replan')
    ap.add_argument('--settle-hold-override-s', type=float, default=None, metavar='SECONDS',
                    help='DIAGNOSTIC (REPLAN_NOTES amend. 7 item 4, default off): the simulated planning hold is this many seconds instead of the measured planner time; assumes a planner time not yet reached; cannot count toward any criterion; needs --settle-replan; (0, 10]')
    ap.add_argument('--settle-waist-speed-limit', type=float, default=None, metavar='RAD_PER_S',
                    help='DIAGNOSTIC (REPLAN_NOTES amend. 9, default off): stretch the bridge and all later planned segments so no waist joint exceeds this speed; needs --settle-replan; [0.01, 1.0]')
    ap.add_argument('--settle-arm-only-from-capture', action='store_true',
                    help='DIAGNOSTIC (REPLAN_NOTES amend. 10, R3, default off): the base-comp correction is arm-only from the settle capture on; needs --settle-replan')
    ap.add_argument('--settle-sonic-ref-frozen', action='store_true',
                    help='DIAGNOSTIC (REPLAN_NOTES amend. 11, R5, default off): SONIC arm/waist reference frozen at the settle capture; needs --settle-replan and --sonic-ref live')
    ap.add_argument('--settle-stand-test', default=None, metavar='JSON',
                    help='DIAGNOSTIC (REPLAN_NOTES amend. 12, default off): loaded stand test after the settle capture: ramp to the posture in JSON {waist:[y,r,p], arm:{joint:rad}, source:str}, then a 10 s hold; needs --settle-replan')
    ap.add_argument('--settle-sequence', default=None, metavar='JSON',
                    help='DIAGNOSTIC (REPLAN_NOTES amend. 12e, default off): posture sequence after the settle capture (steps of stand ramp or stand hold, right arm and waist); needs --settle-replan and --sonic-ref live')
    ap.add_argument('--settle-legs-hold', action='store_true',
                    help='DIAGNOSTIC (REPLAN_NOTES amend. 11, R6, default off): legs switch to the static joint hold of the measured posture at the settle capture; needs --settle-replan')
    ap.add_argument('--settle-stop-after-align', action='store_true',
                    help='DIAGNOSTIC (REPLAN_NOTES amend. 11, default off): the run stops at the end of align (held, no insert); needs --settle-replan')
    ap.add_argument('--settle-gate-log-only', action='store_true',
                    help='DIAGNOSTIC (REPLAN_NOTES amend. 10c, default off): the validity gate is evaluated and logged ("would have refused") but not enforced; needs --settle-replan')
    ap.add_argument('--settle-waist-hold', action='store_true',
                    help='DIAGNOSTIC (REPLAN_NOTES amend. 8 item A1, default off): the waist is held at its freeze value through bridge and align; needs --settle-replan')
    ap.add_argument('--rehearsal-end-insert', action='store_true',
                    help='DEVELOPMENT (REPLAN_NOTES item C, default off): truncate the plan after insert (no set-down, release or retract); needs --settle-replan; placed is forced false')
    ap.add_argument('--rehearsal-rack-noncollide', action='store_true',
                    help='DIAGNOSTIC (REPLAN_NOTES item C, default off): rack geoms non-colliding in this run only; never a placement; needs --rehearsal-end-insert')
    ap.add_argument('--start-left', choices=['engine', 'hold'], default='hold', help='DEVELOPMENT: the left arm of the restored state: the engine state or the hold (the engine left arm collides with the left hip in the planner)')
    ap.add_argument('--start-t', type=float, default=None, help='DEVELOPMENT: time (s) of the engine state for --start-state')
    ap.add_argument('--pre-only', action='store_true', help='DEVELOPMENT: run only the recorded transition (pre-raise), no planned segments')
    ap.add_argument('--pre-raise-s', type=float, default=None, help='DEVELOPMENT: duration of the reversed transition (default: the recorded 1.56 s)')
    ap.add_argument('--arm', choices=['insert', 'carry'], default='insert',
                    help='DEVELOPMENT sonic_only: insert = bench insert hold posture; carry = recorded carry state (--state-record)')
    ap.add_argument('--state-record', default=None, help='DEVELOPMENT: loaded record folder for --arm carry (trajectory.npz)')
    ap.add_argument('--state-t', type=float, default=19.52, help='DEVELOPMENT: record time of the carry state (s)')
    ap.add_argument('--log-rack', action='store_true',
                    help='DEVELOPMENT evaluation-only: per-tick part-rack contacts, hand pose, arm error and force')
    ap.add_argument('--trace-from', default=None,
                    help='DEVELOPMENT: first stage name for the part trace samples (default: release)')
    ap.add_argument('--pad-log', action='store_true',
                    help='DEVELOPMENT evaluation-only (NOTES 39ae amendment 3): with --trace-part, per-contact normal and tangential force, friction, position and normal of every part contact in the part trace (key pads)')
    ap.add_argument('--trace-part', action='store_true',
                    help='DEVELOPMENT: write <label>_part_trace.json (truth part pose every 10 ms from the release, part-hand contact intervals)')
    ap.add_argument('--seed', type=int, default=None,
                    help='engine seed of the grasp (pick) to use; must equal the seed of --hold-run (default: the recorded seed-0 hold)')
    ap.add_argument('--hold-run', default=None,
                    help='recorded hold run directory (config.json seed, trajectory.npz); default: the seed-0 c80 hold')
    ap.add_argument('--retract-nudge-mm', type=float, default=0.,
                    help='insert mode with --retract-reverse: hand move away from the released part before the retract (mm)')
    ap.add_argument('--retract-nudge-dir', nargs=3, type=float, default=None,
                    help='world-frame direction for the nudge (default: the closest pair of the plan)')
    ap.add_argument('--hand-part-override-mm', type=float, default=0.,
                    help='DEVELOPMENT: release hand-part penetration (mm) allowed through the plan check; logged as an override')
    ap.add_argument('--walk-back-m', type=float, default=None,
                    help='insert mode: after the release, back out along the slot axis by this distance (m) before the walk')
    ap.add_argument('--open-frac', type=float, default=1.0,
                    help='insert-mode release: fraction of the grip-to-open travel (1.0 = full open)')
    ap.add_argument('--free-settle-s', type=float, default=None,
                    help='free settle after the placement stages, s (default: FREE_SETTLE_S)')
    ap.add_argument('--diag-rigid-base', action='store_true',
                    help='DIAGNOSTIC INSTRUMENT; NOT A RESULT; NOT POLICY (NOTES 39ae amend. 6): pelvis weld to the plan base '
                         'after the gate; needs --milestone and --stand gate; placement score and gate pass fields are withheld')
    ap.add_argument('--milestone-reestimate', action='store_true',
                    help='DEVELOPMENT (NOTES 39ae amend. 8): after align at mouth, hold still, take one policy-side wrist_cam estimate '
                         '(sensor data only) and replan the rest from it; needs --milestone, --mode insert and --stand gate')
    ap.add_argument('--milestone-reestimate-fuse', type=int, default=0, choices=(0, 3),
                    help='DEVELOPMENT (NOTES 39ae amend. 9): 3 = fuse the last three frames of the amendment-8 hold (0.1 s apart) '
                         'and add the smooth transition to the replan; needs --milestone-reestimate; 0 = amendment-8 path')
    ap.add_argument('--yaw-hold', action='store_true',
                    help='DEVELOPMENT (NOTES 39bh, default off): the stand holds its starting heading with a yaw-rate command on the '
                         'IMU-integrated yaw (policy signal only); needs --milestone and --stand gate')
    ap.add_argument('--sensed-replan', action='store_true',
                    help='DEVELOPMENT (NOTES 39bh, default off): the fused replan takes its planner base from the policy-side base '
                         '(leg odometry and IMU attitude) and refuses outside the tolerance box; needs --milestone-reestimate-fuse 3')
    ap.add_argument('--milestone-dense-assoc', action='store_true',
                    help='DEVELOPMENT (NOTES 39ae amend. 12, default off): the re-estimate and grasp-time frames use the dense '
                         'CAD association (selection 4l) instead of the sparse one; needs --milestone-reestimate or --no-truth-plan')
    ap.add_argument('--no-truth-source', default='estimate', choices=('estimate', 'nominal'),
                    help='DEVELOPMENT (NOTES 39ae amend. 10, with --no-truth-plan): estimate = the policy grasp-time estimate '
                         '(wrist_cam frames at the hold; refused by the estimator at the hold posture in the 39ae amend. 10 check); '
                         'nominal = the library grasp (inverse of the candidate T_part_hand, the estimator prior), no sensing')
    ap.add_argument('--no-truth-plan', action='store_true',
                    help='DEVELOPMENT (NOTES 39ae amend. 10): the milestone raise, align and insert are planned from the '
                         'policy grasp-time estimate (wrist_cam frames at the hold, fused), not the recorded truth; the '
                         'truth initialises the bench and is evaluation only; needs --milestone, --mode insert, --stand gate')
    ap.add_argument('--oracle-replan', action='store_true',
                    help='ORACLE DIAGNOSTIC, NOT POLICY (NOTES 39bd, default off): after align at mouth, replan the rest from the '
                         "simulator's recorded in-hand truth at the end of the hold. Every output is labelled. Needs --milestone, "
                         '--mode insert and --stand gate; refused with --no-truth-plan and the re-estimate options')
    ap.add_argument('--standoff-raise', type=float, default=0., metavar='METRES',
                    help='DEVELOPMENT (NOTES 39bl, default off): raise at a stand-off METRES further back (the present-stand raise '
                         'executed from the base shifted back), then step in with the part held, then hold 3 s. Needs --milestone, '
                         '--mode insert, --stand gate and --stop-after step-in; the range offset is set from METRES')
    ap.add_argument('--stand-servo', choices=sorted(STANDOFF_SERVO_SOURCES), default=None,
                    help='DEVELOPMENT (NOTES 39bo, default off): with --standoff-raise, the step is a closed-loop correction on the '
                         'insert stand from the named pose source (oracle-noise-* is a labelled privileged diagnostic)')
    ap.add_argument('--char-cmd', choices=sorted(CHAR_COMMANDS), default=None,
                    help='DEVELOPMENT (NOTES 39bq, default off): with --standoff-raise, run this characterisation command in place '
                         'of the step-in (no servo, no walk-in)')
    ap.add_argument('--char-setup', choices=['unheld', 'held'], default='unheld',
                    help='DEVELOPMENT (NOTES 39bq amendment 4): set-up step back unheld (step_back) or heading-held (backh)')
    ap.add_argument('--char-at', choices=list(CHAR_AT), default='raise',
                    help='DEVELOPMENT (NOTES 39bq): raise = after the stand-off raise; pre = control from the stand before the raise')
    ap.add_argument('--stop-after', choices=['step-in'], default=None,
                    help='DEVELOPMENT (NOTES 39bl): with --standoff-raise, the run ends after the step in and the 3 s hold')
    ap.add_argument('--out', required=True, help='directory for the JSON result (scratch only)')
    a = ap.parse_args(argv)
    standoff_cfg = None
    if a.stand_servo is not None and not a.standoff_raise:
        ap.error('--stand-servo needs --standoff-raise')
    if a.char_cmd is not None and not a.standoff_raise:
        ap.error('--char-cmd needs --standoff-raise')
    if a.char_at != 'raise' and a.char_cmd is None:
        ap.error('--char-at needs --char-cmd')
    if a.standoff_raise or a.stop_after:
        if not a.standoff_raise or a.stop_after != 'step-in':
            ap.error('--standoff-raise METRES needs --stop-after step-in (and --stop-after needs --standoff-raise)')
        if not (a.milestone and a.mode == 'insert' and a.stand == 'gate'):
            ap.error('--standoff-raise needs --milestone, --mode insert and --stand gate')
        if not (0. < a.standoff_raise <= (0.3 if a.char_cmd is not None else 0.2)):
            ap.error('--standoff-raise must be in (0, 0.2] m (0.3 m with --char-cmd)')
        if (a.offset_range_m or a.offset_lat_m or a.offset_yaw_deg or a.exec_base_ey is not None or a.exec_base_yaw_deg is not None
                or a.plan_base_ey is not None or a.plan_base_yaw_deg is not None):
            ap.error('--standoff-raise sets the range offset itself; drop the --offset-*, --exec-base-* and --plan-base-* options')
        if a.free_settle_s is not None:
            ap.error('--standoff-raise ends after the 3 s hold; drop --free-settle-s')
        if a.diag_rigid_base:
            ap.error('--standoff-raise is not combined with --diag-rigid-base')
        if a.replan or a.push != 'old' or a.place or a.correct or a.release == 'limp' or a.stall_detector or a.oracle_replan \
                or a.pre_raise_hold is not None or a.start_state is not None or a.dock_start is not None or a.static_holds:
            ap.error('--standoff-raise is not combined with --replan, --push, --place, --correct, limp release, --stall-detector, '
                     '--oracle-replan, --pre-raise-hold, --start-state, --dock-start or --static-holds')
        a.offset_range_m = STANDOFF_PRESENT_DR + float(a.standoff_raise)      # present stand -0.06 plus the stand-off
        if not a.offset_range_m:
            ap.error('the stand-off offset is zero')
        a.log_rack = True                                      # the in-hand and contact records need the rack log
        standoff_cfg = dict(M=float(a.standoff_raise), offset_range_m=float(a.offset_range_m))
        if a.stand_servo is not None:
            if a.seed is None:
                ap.error('--stand-servo needs --seed')
            standoff_cfg['servo'] = dict(name=a.stand_servo, seed=int(a.seed))
        if a.char_cmd is not None:
            if a.stand_servo is not None:
                ap.error('--char-cmd and --stand-servo are separate experiments')
            standoff_cfg['char'] = dict(name=a.char_cmd, at=a.char_at, setup=a.char_setup)
        print('STANDOFF (--standoff-raise): stand-off %.3f m, range offset %.3f m; evaluation labels are not policy inputs'
              % (a.standoff_raise, a.offset_range_m), file=sys.stderr)
    if a.milestone_slow_raise:
        if not a.milestone:
            raise SystemExit('--milestone-slow-raise needs --milestone')
        if a.raise_s is not None:
            raise SystemExit('give --raise-s or --milestone-slow-raise, not both')
        a.raise_s = MILESTONE_SLOW_RAISE_S
    if a.pad_log and not a.trace_part:
        raise SystemExit('--pad-log needs --trace-part (the pads are written into the part trace)')
    if a.milestone_tilt and (not a.milestone or a.stand != 'gate'):
        ap.error('--milestone-tilt needs --milestone and --stand gate')
    if a.static_holds and (not a.milestone or a.stand != 'gate'):
        ap.error('--static-holds needs --milestone and --stand gate')
    if a.milestone_reestimate:
        if not a.milestone or a.mode != 'insert' or a.stand != 'gate':
            ap.error('--milestone-reestimate needs --milestone, --mode insert and --stand gate')
        if (a.replan or a.pre_only or a.start_state is not None or a.pre_raise_hold is not None or a.diag_rigid_base
                or a.static_holds or a.correct or a.waist_search or a.dock_start is not None):
            ap.error('--milestone-reestimate is not combined with --replan, --pre-only, --start-state, --pre-raise-hold, '
                     '--diag-rigid-base, --static-holds, --correct, --waist-search or --dock-start')
    if a.milestone_reestimate_fuse and not a.milestone_reestimate:
        ap.error('--milestone-reestimate-fuse needs --milestone-reestimate')
    if a.milestone_dense_assoc and not (a.milestone_reestimate or a.no_truth_plan):
        ap.error('--milestone-dense-assoc needs --milestone-reestimate or --no-truth-plan')
    if a.standoff_raise and a.yaw_hold:
        ap.error('--standoff-raise is not combined with --yaw-hold (the stop sets zero twist; a yaw hold would command a turn)')
    if a.yaw_hold and not (a.milestone and a.stand == 'gate'):
        ap.error('--yaw-hold needs --milestone and --stand gate')
    if a.sensed_replan and not (a.milestone_reestimate and a.milestone_reestimate_fuse == 3):
        ap.error('--sensed-replan needs --milestone-reestimate and --milestone-reestimate-fuse 3')
    if a.sensed_replan and a.oracle_replan:
        ap.error('--sensed-replan is not combined with --oracle-replan (one replan hook only)')
    if a.yaw_hold:
        _os_bench.environ['TRIM_STAND_YAW_HOLD'] = '1'      # read by StandLegs at construction (default off)
    if a.sensed_replan:
        _os_bench.environ['TRIM_REPLAN_SENSED_BASE'] = '1'  # read by make_reestimate_fused (default off)
    if a.no_truth_plan:
        if not a.milestone or a.mode != 'insert' or a.stand != 'gate':
            ap.error('--no-truth-plan needs --milestone, --mode insert and --stand gate')
        if (a.replan or a.pre_only or a.start_state is not None or a.pre_raise_hold is not None or a.diag_rigid_base
                or a.static_holds or a.correct or a.waist_search or a.dock_start is not None or a.staged or a.push != 'old'
                or a.est_dt_mm is not None or a.est_rot_deg is not None or a.inhand_mm is not None or a.inhand_deg is not None):
            ap.error('--no-truth-plan is not combined with --replan, --pre-only, --start-state, --pre-raise-hold, '
                     '--diag-rigid-base, --static-holds, --correct, --waist-search, --dock-start, --staged or --push')
        if any(float(v) != 0. for v in a.err_mm):
            ap.error('--no-truth-plan adds no error to the policy estimate; drop --err-mm')
    if a.oracle_replan:
        # ORACLE DIAGNOSTIC, NOT POLICY (NOTES 39bd): the oracle reads the recorded truth by design; it is refused with every
        # option that runs a policy-side estimate or a no-truth plan, and with any injected error or perturbation
        if not a.milestone or a.mode != 'insert' or a.stand != 'gate':
            ap.error('--oracle-replan needs --milestone, --mode insert and --stand gate')
        if a.no_truth_plan:
            ap.error('--oracle-replan is refused with --no-truth-plan (the oracle is the truth-seeded plan; the no-truth plan is a policy path)')
        if a.milestone_reestimate or a.milestone_reestimate_fuse or a.milestone_dense_assoc:
            ap.error('--oracle-replan is refused with --milestone-reestimate, --milestone-reestimate-fuse and --milestone-dense-assoc (one replan hook only)')
        if (a.replan or a.pre_only or a.start_state is not None or a.pre_raise_hold is not None or a.diag_rigid_base
                or a.static_holds or a.correct or a.waist_search or a.dock_start is not None or a.staged or a.push != 'old'
                or a.est_dt_mm is not None or a.est_rot_deg is not None or a.inhand_mm is not None or a.inhand_deg is not None):
            ap.error('--oracle-replan is not combined with --replan, --pre-only, --start-state, --pre-raise-hold, '
                     '--diag-rigid-base, --static-holds, --correct, --waist-search, --dock-start, --staged, --push or the injected offsets')
        if any(float(v) != 0. for v in a.err_mm):
            ap.error('--oracle-replan adds no error to the truth; drop --err-mm')
        print('ORACLE DIAGNOSTIC, NOT POLICY (--oracle-replan): ' + ORACLE_LABEL, file=sys.stderr)
    if a.static_holds and a.replan:
        ap.error('--static-holds is not combined with --replan (the replan runs after every raise trim segment)')
    if a.milestone and a.pre_raise_hold is not None:
        ap.error('--milestone is not defined with --pre-raise-hold (the grip offset is taken from the recorded hold)')
    if a.milestone and a.waist_search:
        ap.error('--milestone plans with the fixed torso (the milestone call ignores --waist-search); drop one')
    global LEFT_OFF_RAD, LEFT_RAMP_S, SETTLE_REPLAN_S, SETTLE_REPLAN_DY, REHEARSAL_END_INSERT, RACK_NONCOLLIDE
    # DEVELOPMENT (REPLAN_NOTES items A to C): refusals first, then the module settings for this process
    if not (np.isfinite(a.left_shoulder_pitch_offset) and abs(a.left_shoulder_pitch_offset) <= 0.3):
        ap.error('--left-shoulder-pitch-offset must be finite with |value| <= 0.3 rad')
    if not (np.isfinite(a.left_ramp_s) and a.left_ramp_s > 0.):
        ap.error('--left-ramp-s must be a positive number of seconds')
    if a.settle_replan is not None:
        if not (np.isfinite(a.settle_replan) and a.settle_replan > 0.):
            ap.error('--settle-replan must be a positive number of seconds')
        if not (a.milestone and a.mode == 'insert' and a.stand == 'gate'):
            ap.error('--settle-replan needs --milestone, --mode insert and --stand gate')
        if not (a.base_comp and a.base_comp_guard and a.base_comp_rehearsal and a.planted_base is not None):
            ap.error('--settle-replan needs --base-comp, --base-comp-guard, --base-comp-rehearsal and --planted-base')
        if a.raise_hold_s is not None or a.milestone_reestimate or getattr(a, 'replan', False) or a.oracle_replan \
                or a.start_state is not None:
            ap.error('--settle-replan is not combined with --raise-hold-s, --milestone-reestimate, --replan, --oracle-replan or --start-state')
    if not (np.isfinite(a.settle_replan_dy) and abs(a.settle_replan_dy) <= 0.03):
        ap.error('--settle-replan-dy must be finite with |value| <= 0.03 m')
    if a.settle_replan_dy != 0.0 and a.settle_replan is None:
        ap.error('--settle-replan-dy needs --settle-replan')
    if a.settle_hold_override_s is not None and a.settle_replan is None:
        ap.error('--settle-hold-override-s needs --settle-replan')
    if a.settle_waist_hold and a.settle_replan is None:
        ap.error('--settle-waist-hold needs --settle-replan')
    if (a.settle_sonic_ref_frozen or a.settle_legs_hold or a.settle_stop_after_align) and a.settle_replan is None:
        ap.error('--settle-sonic-ref-frozen, --settle-legs-hold and --settle-stop-after-align need --settle-replan')
    if a.settle_sonic_ref_frozen and a.sonic_ref != 'live':
        ap.error('--settle-sonic-ref-frozen needs --sonic-ref live')
    if a.settle_sequence is not None and (a.settle_replan is None or a.sonic_ref != 'live'):
        ap.error('--settle-sequence needs --settle-replan and --sonic-ref live')
    if a.settle_sequence is not None and a.settle_stand_test is not None:
        ap.error('--settle-sequence and --settle-stand-test are alternatives')
    if a.settle_stand_test is not None and a.settle_replan is None:
        ap.error('--settle-stand-test needs --settle-replan')
    if a.settle_stand_test is not None and (a.settle_arm_only_from_capture or a.settle_legs_hold
                                            or a.settle_stop_after_align or a.settle_waist_hold or a.settle_hold_override_s is not None):
        ap.error('--settle-stand-test is not combined with the other amend. 8 to 11 settle diagnostics')
    if a.settle_gate_log_only and a.settle_replan is None:
        ap.error('--settle-gate-log-only needs --settle-replan')
    if a.settle_arm_only_from_capture and a.settle_replan is None:
        ap.error('--settle-arm-only-from-capture needs --settle-replan')
    if a.settle_waist_speed_limit is not None and a.settle_replan is None:
        ap.error('--settle-waist-speed-limit needs --settle-replan')
    if a.settle_waist_speed_limit is not None and not (np.isfinite(a.settle_waist_speed_limit) and 0.01 <= a.settle_waist_speed_limit <= 1.0):
        ap.error('--settle-waist-speed-limit must be finite in [0.01, 1.0] rad/s')
    if a.rehearsal_end_insert and a.settle_replan is None:
        ap.error('--rehearsal-end-insert needs --settle-replan')
    if a.rehearsal_rack_noncollide and not a.rehearsal_end_insert:
        ap.error('--rehearsal-rack-noncollide needs --rehearsal-end-insert (the diagnostic is only defined to the end of insert)')
    LEFT_OFF_RAD = float(a.left_shoulder_pitch_offset)
    global LEFT_OFFSETS
    LEFT_OFFSETS = None
    if a.left_offset_joints:
        LEFT_OFFSETS = {}
        for item in a.left_offset_joints.split(','):
            if '=' not in item:
                ap.error('--left-offset-joints needs NAME=RAD pairs')
            nm, val = item.split('=', 1)
            if nm.strip() not in LEFT_ARM_NAMES or not (np.isfinite(float(val)) and abs(float(val)) <= 0.3):
                ap.error('--left-offset-joints: %s is not a left-arm joint or |value| > 0.3 rad' % nm)
            LEFT_OFFSETS[nm.strip()] = float(val)
    LEFT_RAMP_S = float(a.left_ramp_s)
    SETTLE_REPLAN_S = None if a.settle_replan is None else float(a.settle_replan)
    SETTLE_REPLAN_DY = float(a.settle_replan_dy)
    REHEARSAL_END_INSERT = bool(a.rehearsal_end_insert)
    RACK_NONCOLLIDE = bool(a.rehearsal_rack_noncollide)
    global START_JOINTS, START_HAND, PLAN_HOLD, START_STATE, DIAG_ON, DIAG_LAST
    DIAG_ON, DIAG_LAST = False, None          # set on only after the refusals below pass
    if a.diag_rigid_base:
        if not a.milestone or a.stand != 'gate':
            ap.error('--diag-rigid-base needs --milestone and --stand gate (the weld target is the gate plan base)')
        if a.replan or a.pre_only or a.start_state is not None or a.pre_raise_hold is not None:
            ap.error('--diag-rigid-base is not combined with --replan, --pre-only, --start-state or --pre-raise-hold')
        DIAG_ON = True
        print('DIAGNOSTIC INSTRUMENT ON (--diag-rigid-base): ' + DIAG_LABEL, file=sys.stderr)
    RAISE_PATH.clear()          # DEVELOPMENT (39ae amend. 4): no record carries over from an earlier call in this process
    STATIC_HOLD_PLAN.clear()
    START_HAND = a.dock_start_hand
    if a.start_state is not None:
        if a.start_t is None:
            ap.error('--start-state needs --start-t')
        if a.dock_start is not None or a.pre_raise_hold is not None:
            ap.error('--start-state replaces the dock and transition starts; do not combine it with --dock-start or --pre-raise-hold')
        if a.pre_raise_hold is not None and a.pre_raise_direction == 'forward':
            ap.error('--start-state cannot be combined with the forward transition (mixed frames)')
        _tz = np.load(a.start_state, allow_pickle=True)
        _i = int(np.argmin(np.abs(_tz['time'] - float(a.start_t))))
        START_STATE = np.asarray(_tz['qpos'][_i], float)
        if a.start_left == 'hold':
            # the engine's left arm at dock collides with the left hip in the planner (see the dock-start notes); use the hold left arm
            _hq = hold_frames(model(scene_for('S15', 'standard', True, ROOT)), a.hold_run)[0]
            START_STATE[22:36] = _hq[22:36]          # qpos 22..35 = joints 15..28 (left arm and left hand)
    if a.raise_s is not None:
        from . import insert_plan as _ipl
        _ipl.RAISE_S = float(a.raise_s)
    if a.pre_raise_hold is not None:
        _traj = np.load(a.pre_raise_hold, allow_pickle=True)['qpos']
        PLAN_HOLD = np.asarray(_traj[450, :50], float)
    if a.dock_start is not None:
        START_JOINTS = np.load(a.dock_start)
        assert START_JOINTS.shape == (43,), START_JOINTS.shape
    global FREE_SETTLE_S, POLICY_LOG
    POLICY_LOG = bool(a.policy_log)
    global PLANTED_BASE
    PLANTED_BASE = a.planted_base
    if a.policy_log and (not a.log_rack or a.stand == 'none'):
        ap.error('--policy-log needs --log-rack and a stand')
    if a.free_settle_s is not None:
        FREE_SETTLE_S = float(a.free_settle_s)
    if standoff_cfg is not None or a.raise_hold_s is not None or a.settle_replan is not None:
        FREE_SETTLE_S = 0.0          # DEVELOPMENT (--standoff-raise, --raise-hold-s): the run ends after the hold (no free settle)
    if a.place and a.dy is None and a.push == 'old':
        ap.error('--place needs --dy or --mode insert (the grid search does not plan the place stages)')
    if a.dy is None and a.dz:
        ap.error('--dz needs --dy (the grid search chooses dz itself)')
    from .base_comp import ENABLED as _BC_ENV
    from .transfer_place import WAIST_SEARCH as _WS_ENV
    a.waist_search = bool(a.waist_search or _WS_ENV)   # TRIM_PLACE_WAIST_SEARCH=1 turns it on too (default off)
    a.base_comp = bool(a.base_comp or _BC_ENV)     # TRIM_PLACE_BASE_COMP=1 turns it on too (default off)
    if (a.base_comp_bound_mm is None) != (a.base_comp_bound_deg is None):
        ap.error('--base-comp-bound-mm and --base-comp-bound-deg are given together')
    if a.base_comp_bound_mm is not None and not (a.base_comp and np.isfinite(a.base_comp_bound_mm) and np.isfinite(a.base_comp_bound_deg)
                                                  and a.base_comp_bound_mm > 0 and a.base_comp_bound_deg > 0):
        ap.error('--base-comp-bound-mm/-deg need --base-comp and positive values')
    if a.base_comp_bound_mm is not None and a.base_comp_wide:
        ap.error('--base-comp-bound-mm is not combined with --base-comp-wide')
    if (a.base_comp_every != 20 or a.base_comp_lead_tau or a.base_comp_waist_lp_tau is not None or a.base_comp_ref_planned) and not a.base_comp:
        ap.error('the NOTES 39bw flags need --base-comp')
    if not np.isfinite(a.base_comp_lead_tau):
        ap.error('--base-comp-lead-tau must be finite')
    if a.base_comp_every < 1 or a.base_comp_lead_tau < 0 or (a.base_comp_waist_lp_tau is not None and not a.base_comp_waist_lp_tau > 0):
        ap.error('--base-comp-every >= 1, --base-comp-lead-tau >= 0, --base-comp-waist-lp-tau > 0')
    if a.base_comp_rehearsal and not (a.base_comp and a.base_comp_guard and a.planted_base is not None):
        ap.error('--base-comp-rehearsal needs --base-comp, --base-comp-guard and --planted-base')
    if a.base_comp_standoff_mm and not a.base_comp:
        ap.error('--base-comp-standoff-mm needs --base-comp')
    if a.base_comp_standoff_mm and not a.base_comp_rehearsal:
        ap.error('--base-comp-standoff-mm needs --base-comp-rehearsal (the guard must be re-referenced to the planned hand)')
    if a.base_comp_standoff_mm and abs(a.base_comp_standoff_mm) + 10. > (a.base_comp_bound_mm or (30. if a.base_comp_wide else 15.)):
        ap.error('--base-comp-standoff-mm plus 10 mm must stay within the correction bound (--base-comp-bound-mm or the default 15 mm; wide 30 mm)')
    if not np.isfinite(a.base_comp_standoff_mm) or abs(a.base_comp_standoff_mm) > 100.:
        ap.error('--base-comp-standoff-mm must be finite and within 100 mm')
    if a.base_comp_ref_planned and a.sonic_ref != 'live':
        ap.error('--base-comp-ref-planned needs --sonic-ref live (the reference is written only in live mode)')
    if a.planted_base is not None and a.base_comp_lead_tau > 0 and a.base_comp_every % 10 != 0:
        ap.error('--base-comp-every must be a multiple of 10 with --planted-base and a lead (the estimate steps every 10 ticks)')
    if a.base_comp_waist_lp_tau is not None and a.base_comp_no_waist:
        ap.error('--base-comp-waist-lp-tau is not combined with --base-comp-no-waist')
    if a.base_comp_no_waist and not a.base_comp:
        ap.error('--base-comp-no-waist needs --base-comp')
    if a.base_comp_guard and (a.planted_base is None or not a.no_truth_plan):
        ap.error('--base-comp-guard needs --planted-base and --no-truth-plan (the policy in-hand estimate)')
    if a.planted_base is not None and (not a.base_comp or a.stand == 'none' or (a.raise_hold_s is None and a.settle_replan is None)):
        ap.error('--planted-base needs --base-comp, a stand and --raise-hold-s or --settle-replan')
    if a.base_comp and a.stand == 'none':
        ap.error('--base-comp needs a stand (the base comes from the stand sensors)')
    if a.stand != 'none' and (a.mode != 'insert' or a.push == 'replan' or a.stall_detector or a.replan or a.correct or a.release == 'limp'):
        ap.error('--stand needs --mode insert and none of --push replan, --stall-detector, --replan, --correct, limp release')
    if a.push == 'replan':
        if not a.place:
            ap.error('--push replan needs --place (release and settle come first)')
        if a.release == 'limp':
            ap.error('--push replan needs the open release (fingers are passive after limp)')
        if a.dy is not None:
            ap.error('--push replan replaces the old push: drop --dy')
        a.mode = 'insert'      # plan to the stop, release and settle; the push is planned after the retract
    root = ROOT
    nudge_used = bool(a.retract_nudge_mm or a.retract_nudge_dir is not None or a.hand_part_override_mm)
    if nudge_used and (not a.retract_reverse or a.mode != 'insert' or a.replan or a.push == 'replan'):
        ap.error('--retract-nudge-mm, --retract-nudge-dir and --hand-part-override-mm need --mode insert --retract-reverse '
                 '(not with --replan or --push replan)')
    if a.retract_nudge_dir is not None and not a.retract_nudge_mm:
        ap.error('--retract-nudge-dir needs --retract-nudge-mm > 0')
    if (a.finger_open is not None or a.release_order is not None) and (a.mode != 'insert' or a.place or a.replan
                                                                      or a.push == 'replan' or a.release == 'limp'):
        ap.error('--finger-open and --release-order need --mode insert without --place, --replan, --push replan or --release limp')
    if a.seed is not None and hold_seed(a.hold_run) != a.seed:
        ap.error('--seed %d does not match the hold run seed %d' % (a.seed, hold_seed(a.hold_run)))
    exec_base = None
    if a.exec_base_ey is not None or a.exec_base_yaw_deg is not None or a.exec_base_dr is not None:
        exec_base = base_pose_offset(a.exec_base_ey or 0., a.exec_base_yaw_deg or 0., dr_m=a.exec_base_dr or 0.)
    if a.raise_hold_s is not None:
        if not (np.isfinite(a.raise_hold_s) and a.raise_hold_s > 0.):
            ap.error('--raise-hold-s must be a positive number of seconds')
        if a.standoff_raise or a.char_cmd is not None or a.stop_after is not None:
            ap.error('--raise-hold-s is not combined with --standoff-raise, --char-cmd or --stop-after')
        if not (a.milestone and a.mode == 'insert' and a.stand in ('gate', 'hold')):
            ap.error('--raise-hold-s needs --milestone, --mode insert and --stand gate or hold')
        if a.free_settle_s is not None:
            ap.error('--raise-hold-s has no free settle; drop --free-settle-s')
        if a.start_state is not None or a.oracle_replan or a.milestone_reestimate:
            ap.error('--raise-hold-s is not combined with --start-state, --oracle-replan or --milestone-reestimate')
        if a.exec_base_dr is not None and not np.isfinite(a.exec_base_dr):
            ap.error('--exec-base-dr must be finite')
        for name in ('static_holds', 'diag_rigid_base', 'pre_raise_hold', 'place'):   # boolean flags only
            if getattr(a, name, None):
                ap.error('--raise-hold-s is not combined with --%s' % name.replace('_', '-'))
    if a.raise_plan_ref and a.raise_hold_s is None and a.settle_replan is None:
        ap.error('--raise-plan-ref needs --raise-hold-s or --settle-replan (the reference raise is guarded and cut there)')
    if a.raise_plan_ref and a.standoff_raise:
        ap.error('--raise-plan-ref is not combined with --standoff-raise')
    if a.offset_range_m or a.offset_lat_m or a.offset_yaw_deg:
        # DEVELOPMENT (sweep): the executed base and the planner base are both the offset base (replan from it)
        if exec_base is not None or a.exec_base_ey is not None or a.plan_base_ey is not None:
            raise SystemExit('--offset-* replaces --exec-base-* and --plan-base-*; do not combine them')
        off = base_pose_offset(a.offset_lat_m, a.offset_yaw_deg, dr_m=a.offset_range_m)
        exec_base = off
    plan_base = None
    if a.offset_range_m or a.offset_lat_m or a.offset_yaw_deg:
        plan_base = exec_base
    elif (a.plan_base_ey is not None or a.plan_base_yaw_deg is not None or a.plan_base_dz_mm or a.plan_base_pitch_deg
            or a.plan_base_roll_deg):
        plan_base = base_pose_offset(a.plan_base_ey or 0., a.plan_base_yaw_deg or 0., a.plan_base_dz_mm or 0.,
                                     a.plan_base_pitch_deg or 0., a.plan_base_roll_deg or 0.)
    grasp_rec = None
    policy_T = None
    try:
        if a.no_truth_plan:
            # DEVELOPMENT (NOTES 39ae amend. 10): the policy's own grasp-time estimate; the truth is not read by the planner
            hold_g = Path(a.hold_run) if a.hold_run else HOLD_RUN
            seed_g = a.seed if a.seed is not None else hold_seed(hold_g)
            cand_g = next((c for c in json.loads(CANDIDATE_LIB.read_text())['candidates'] if c['id'] == a.candidate), None)
            if cand_g is None:
                raise ValueError('candidate %s is not in %s' % (a.candidate, CANDIDATE_LIB))
            if a.no_truth_source == 'nominal':
                policy_T = np.linalg.inv(np.asarray(cand_g['T_part_hand'], float))
                grasp_rec = dict(ok=True, source='nominal library grasp (inverse of the candidate T_part_hand, the estimator prior)',
                                 sensing=False)
            else:
                policy_T, grasp_rec = grasp_time_estimate(root, cand_g, hold_g, seed_g, dense_assoc=a.milestone_dense_assoc)
                grasp_rec['source'] = 'grasp-time estimate (policy sensors)'
                if policy_T is None:
                    frame_reasons = [(f.get('ok'), f.get('reason'), f.get('inliers')) for f in (grasp_rec or {}).get('frames', [])]
                    raise Unreachable('no grasp-time estimate (policy estimator refused every frame): %s' % frame_reasons)
        planner, segs, rep, grid, q_hold, T_truth, slots = plan_variant(root, a.candidate, a.dest, a.err_mm, a.dy, a.dz,
                                                                        a.squeeze, a.raise_order, a.mode, a.zc, a.place,
                                                                        a.open_order, a.lean, a.release,
                                                                        open_frac=a.open_frac,
                                                                        insert_depth_m=a.insert_depth_mm * 1e-3,
                                                                        part_roll_deg=a.part_roll_deg, walk_back_m=a.walk_back_m,
                                                                        stop_m=a.insert_stop_m, retract_reverse=a.retract_reverse,
                                                                        retract_nudge_m=a.retract_nudge_mm * 1e-3,
                                                                        retract_nudge_dir=a.retract_nudge_dir,
                                                                        hand_part_override_mm=a.hand_part_override_mm,
                                                                        hold_run=a.hold_run,
                                                                        waist_search=a.waist_search,
                                                                        finger_open=None if a.finger_open is None else tuple(a.finger_open),
                                                                        release_order=a.release_order,
                                                                    est_dt_mm=a.est_dt_mm, est_rot_deg=a.est_rot_deg,
                                                                    plan_base=plan_base, staged=a.staged,
                                                                    inhand_dt_mm=a.inhand_mm, inhand_rot_deg=a.inhand_deg,
                                                                        milestone=a.milestone,
                                                                        no_truth=a.no_truth_plan, policy_T=policy_T)
        if grasp_rec is not None:
            # EVALUATION ONLY: the recorded hold truth against the policy estimate, read after the plan is made
            grasp_rec['truth_evaluation_only'] = error_vs_truth(policy_T, T_truth)
        planned_stages = [r for r in (rep.get('stages') or []) if r.get('stage') in ('nudge', 'retract')]
        overlap = [r['hand_part_min_mm'] for r in planned_stages if r.get('hand_part_min_mm') is not None]
        racks = [r['hand_rack_min_mm'] for r in (rep.get('stages') or []) if r.get('hand_rack_min_mm') is not None]
        planned = dict(planned_overlap_mm=min(overlap) if overlap else None, planned_hand_rack_min_mm=min(racks) if racks else None)
    except Unreachable as exc:
        out = Path(a.out)
        out.mkdir(parents=True, exist_ok=True)
        rec = dict(label=a.label, plan_failed=str(exc), no_truth_plan=bool(a.no_truth_plan), **reference_mode_record(a.sonic_ref), est_dt_mm=a.est_dt_mm, est_rot_deg=a.est_rot_deg,
                   exec_base_ey=a.exec_base_ey, exec_base_yaw_deg=a.exec_base_yaw_deg, hand_part_override_mm=a.hand_part_override_mm,
                   plan_base_ey=a.plan_base_ey, plan_base_yaw_deg=a.plan_base_yaw_deg)
        rec = oracle_output(rec, a.oracle_replan)
        (out / (a.label + '.json')).write_text(json.dumps(rec, indent=1, default=float))
        print(json.dumps(rec, default=float))
        return
    cand = next(c for c in json.loads(CANDIDATE_LIB.read_text())['candidates'] if c['id'] == a.candidate)
    exec_plan = {}      # the report of the plan that runs (--stand gate plans from the settled base)
    cmd = next(s for s in segs if s[0] == 'raise trim')[2][-1][-7:]
    stand_fn, segs_arg, warm = None, segs, None
    if a.stand != 'none':
        import os
        from .insert_stand import make_stand_fn
        base_draw = DOCK_BASE if plan_base is None else plan_base
        if not a.stand_cold and a.stand != 'nominal' and not (a.stand == 'sonic_only' and a.arm == 'carry'):
            if a.warm_json is None:
                ap.error('warm start needs --warm-json (or --stand-cold)')
            from .insert_stand import load_warm
            warm = load_warm(a.warm_json)
        if a.stand == 'sonic_only':
            from .insert_stand import make_sonic_only_fn, load_record_state
            if a.arm == 'carry' and a.state_record is None:
                ap.error('--arm carry needs --state-record')
            state = load_record_state(a.state_record, a.state_t) if a.arm == 'carry' else None
            stand_fn = make_sonic_only_fn(root, os.environ['TRIM_MODELS'], base_draw, a.only_s, arm=a.arm, state=state,
                                          warm=warm if a.arm == 'insert' else None)
        else:
            stand_fn = make_stand_fn(root, os.environ['TRIM_MODELS'], base_draw, a.stand, a.stand_pre_s, a.stand_plan_s,
                                     warm=warm, lead_s=a.stand_lead_s, hold_at=a.hold_at,
                                     settle_wait=True if a.settle_wait else None,
                                     tilt_gate=True if a.milestone_tilt else None)

        def plan_with(base):
            out = plan_variant(root, a.candidate, a.dest, a.err_mm, a.dy, a.dz, a.squeeze, a.raise_order, a.mode, a.zc, a.place,
                                a.open_order, a.lean, a.release, open_frac=a.open_frac,
                                insert_depth_m=a.insert_depth_mm * 1e-3, part_roll_deg=a.part_roll_deg, walk_back_m=a.walk_back_m,
                                stop_m=a.insert_stop_m, retract_reverse=a.retract_reverse,
                                retract_nudge_m=a.retract_nudge_mm * 1e-3, retract_nudge_dir=a.retract_nudge_dir,
                                hand_part_override_mm=a.hand_part_override_mm, hold_run=a.hold_run,
                                finger_open=None if a.finger_open is None else tuple(a.finger_open),
                                release_order=a.release_order, est_dt_mm=a.est_dt_mm, est_rot_deg=a.est_rot_deg,
                                plan_base=base, waist_search=a.waist_search, staged=a.staged,
                                inhand_dt_mm=a.inhand_mm, inhand_rot_deg=a.inhand_deg, milestone=a.milestone,
                                no_truth=a.no_truth_plan, policy_T=policy_T)
            # the executed plan's own report (the planned report above is the nominal-base plan, not the one that runs)
            exec_plan.update(rep=dict(out[2]), planner=out[0])
            return out[1]

        reest_ctx = {}     # DEVELOPMENT (NOTES 39ae amend. 8): the gate's plan base, read by the re-estimate hook after the plan
        def segs_for(bench, info):
            info['t_insert_start'] = float(bench.d.time)
            if a.stand == 'sonic_only':
                return []                           # stand test only: no insert, no free settle motion
            if a.stand in ('gate', 'hold'):
                if info.get('measured_base') is None:
                    return []                       # level gate timed out: no insert (recorded in info['failed'])
                rule = (info.get('gate') or {}).get('rule') or 'band'   # the rule the stand's gate actually used
                try:
                    # planned after the gate's measured base and the settle (same skill, no restart)
                    plan_b = np.asarray(info['measured_base'], float).copy()
                    if a.raise_plan_ref:
                        # DEVELOPMENT (NOTES 39br task B): the raise is planned from the recorded present-stand base
                        plan_b = np.asarray(RAISE_PLAN_BASE_REF, float).copy()
                    if standoff_cfg is not None:
                        # DEVELOPMENT (--standoff-raise): the raise is planned from the present insert stand (the measured stand-off
                        # base moved forward by METRES); the joint samples are then executed from the stand-off base
                        plan_b[0] += float(standoff_cfg['M'])
                    segs_ok = plan_with(plan_b)
                    if a.raise_hold_s is not None:
                        # DEVELOPMENT (NOTES 39br task B): the raise guard at the executed base, then the raise and the hold only
                        # x, y, yaw: the executed base (or the nominal dock base); height from the gate's measured base.
                        # The measured base's tilt is NOT included (open item in NOTES 39br task B).
                        guard_base = np.asarray(DOCK_BASE if exec_base is None else exec_base, float).copy()
                        guard_base[2] = float(info['measured_base'][2])
                        info['raise_guard'] = raise_guard_record(guard_base, segs_ok, exec_plan['planner'])
                        if not info['raise_guard']['ok']:
                            raise ValueError('raise guard: %s' % info['raise_guard']['reason'])
                        segs_ok = raise_hold_segments(segs_ok, a.raise_hold_s)
                    info['plan_base_used'] = [float(v) for v in plan_b]   # DEVELOPMENT (39ae amend. 2): set only when the plan succeeds
                    reest_ctx['plan_base_used'] = np.asarray(info['plan_base_used'], float)   # DEVELOPMENT (39ae amend. 8)
                    if standoff_cfg is not None and a.stand_servo is not None:
                        def _verdict(base7, _pw=plan_with):
                            # DEVELOPMENT (NOTES 39bo): the gate's plan closure at another base; exec_plan is restored after it
                            snap = dict(exec_plan)
                            try:
                                segs_v = _pw(np.asarray(base7, float))
                                return dict(ok=bool(segs_v), n_segments=len(segs_v), error=None)
                            except Exception as exc:
                                return dict(ok=False, n_segments=0, error=str(exc)[:200])
                            finally:
                                exec_plan.clear()
                                exec_plan.update(snap)
                        bench.plan_fn = _verdict
                    raise_path_record(bench, segs_ok)           # DEVELOPMENT (39ae amend. 4): planned net and path rotation, evaluation only
                    if standoff_cfg is not None:
                        segs_ok = standoff_segments(bench, segs_ok, standoff_cfg['M'])
                        bench.standoff['plan_base_used'] = [float(v) for v in info['plan_base_used']]
                    if a.static_holds:
                        segs_ok = static_hold_split(bench, segs_ok)   # DEVELOPMENT (39ae amend. 4): still holds along the raise
                    if DIAG_ON:
                        # DEVELOPMENT (39ae amend. 6, diagnostic instrument): weld engaged at the pose now, ramped to the plan base;
                        # a dwell with the arm still at the first planned posture comes before the first planned segment
                        bench.diag_engage(np.asarray(info['plan_base_used'], float))
                        a0 = np.asarray(segs_ok[0][2], float)[:1]
                        f0 = np.asarray(segs_ok[0][3], float)[:1]      # same feed-forward as the first posture (gravity and load)
                        segs_ok = [('engage dwell', DIAG_ENGAGE_S, np.repeat(a0, 2, axis=0), np.repeat(f0, 2, axis=0))] + list(segs_ok)
                    bench.plan_base = np.asarray(info['plan_base_used'], float)          # DEVELOPMENT (39ae amend. 7): evaluation reference, set only after the plan is complete
                    if bench.base_comp is not None:
                        bench.base_comp.plan_frame = bench.plan_base.copy()   # NOTES 39by: stand-off frame
                except (Unreachable, ValueError) as exc:     # ValueError: the static-hold split refused (no crossing)
                    info['failed'] = 'gate plan: ' + str(exc)[:200]
                    if isinstance(info.get('gate'), dict):
                        info['gate'].update(planned=False, pass_rule=None, plan_reason=str(exc)[:200])
                    return []
                if isinstance(info.get('gate'), dict):
                    # which way the gate passed: the settle rule (band or tilt) and a planner plan at the measured tilt
                    info['gate'].update(planned=True, pass_rule=rule + '+planner' if info['gate'].get('status') == 'ready' else None,
                                        waist_search_requested=bool(a.waist_search))
                return segs_ok
            return segs
        segs_arg = segs_for
        if a.pre_raise_hold is not None:
            # DEVELOPMENT: reversed recorded transition (carry -> hold) before the planned segments; the bench starts at the dock
            _traj = np.load(a.pre_raise_hold, allow_pickle=True)['qpos']
            _rows = np.array(_traj[488:449:-1, :50], float) if a.pre_raise_direction == 'reverse' else np.array(_traj[450:489, :50], float)   # reverse: carry back to hold; forward: hold to carry (0.04 s grid)
            if a.pre_hand == 'closed':
                _rows[:, 43:50] = planner.closed_posture(cand)      # the hand keeps its commanded closure, as the planned segments do
            # 'recorded': the engine's own recorded finger angles (its carry hand command, as sensed)
            _n = len(_rows)
            _sec = float(a.pre_raise_s) if a.pre_raise_s is not None else (_n - 1) * 0.04
            _m = model(scene_for('S15', 'standard', True, ROOT))
            _dk = mj.MjData(_m)
            _coms = []
            _T = hold_frames(_m, a.pre_raise_hold_run or a.hold_run)[1]          # truth wrist-to-part transform (hold), as the planner
            for _q in _rows:
                _dk.qpos[:50] = _q
                mj.mj_kinematics(_m, _dk)
                _tw = np.eye(4); _tw[:3, :3] = _dk.xmat[_m.body('right_wrist_yaw_link').id].reshape(3, 3)
                _tw[:3, 3] = _dk.xpos[_m.body('right_wrist_yaw_link').id]
                _tp = _tw @ _T
                _coms.append(_tp[:3, 3] + _tp[:3, :3] @ planner.com)   # the part's COM point, as run_variant uses
            _ang, _ff = planner.arm.bank(_rows, [planner.mass] * _n, _coms)
            _pre = ('pre-raise to hold', _sec, np.asarray(_ang, float), np.asarray(_ff, float))
            _inner = segs_for
            def segs_arg(bench, info, _inner=_inner, _pre=_pre):
                if a.pre_only:
                    return [_pre]                     # diagnostic: the reversed or forward transition alone, no plan
                inner = list(_inner(bench, info))
                return [_pre] + inner if inner else inner      # no pre-step when the gate or the plan stopped the insert
    rest = (make_rest(root, cand, a.dest, a.err_mm, a.mode, a.dy, a.dz, a.raise_order, cmd, a.zc, a.place,
                                                  a.open_order, a.lean,
                                                  a.release, plan_base=plan_base)
            if a.replan else None)
    reest_fn = None
    if a.oracle_replan:
        # ORACLE DIAGNOSTIC, NOT POLICY (NOTES 39bd): the replan at the align-end hold uses the recorded in-hand truth
        reest_fn = make_oracle_replan(root, a.dest, cand, q_hold, reest_ctx, zc=a.zc)
    elif a.milestone_reestimate:
        # DEVELOPMENT (NOTES 39ae amend. 8): the hold run's wrist root and calibration are read, never written
        hold_dir_ = Path(a.hold_run) if a.hold_run else HOLD_RUN
        seed_ = a.seed if a.seed is not None else hold_seed(hold_dir_)
        if a.milestone_reestimate_fuse:
            reest_fn = make_reestimate_fused(root, cand, a.dest, q_hold, hold_dir_, seed_, reest_ctx,
                                             fuse=a.milestone_reestimate_fuse, zc=a.zc, dense_assoc=a.milestone_dense_assoc)
        else:
            reest_fn = make_reestimate(root, cand, a.dest, q_hold, hold_dir_, seed_, reest_ctx, zc=a.zc,
                                       dense_assoc=a.milestone_dense_assoc)
    push_fn, post_fn = make_push(planner, cand, a.err_mm) if a.push == 'replan' else (None, None)
    sep_fn = make_separate(planner, cand, a.err_mm) if a.push == 'replan' else None
    if a.pre_raise_hold is not None and a.pre_raise_direction == 'forward':
        # DEVELOPMENT: forward replay starts from the bench hold (hold run), not from the recorded row
        q_hold = np.array(hold_frames(model(scene_for('S15', 'standard', True, ROOT)), a.hold_run)[0], float)
    if a.pre_raise_hold is not None and a.stand == 'none':
        ap.error('--pre-raise-hold needs a stand (--stand gate)')
    if a.pre_raise_hold is not None and a.pre_raise_direction == 'reverse':
        # DEVELOPMENT: the bench starts at the dock joints (waist, right arm, right hand; left arm at the hold), the planner
        # planned from the recorded hold (PLAN_HOLD) and the reversed transition joins them
        if START_JOINTS is None:
            ap.error('--pre-raise-hold needs --dock-start')
        keep = np.zeros(43, bool)
        keep[list(range(12, 15)) + list(range(29, 36))] = True
        if a.dock_start_hand == 'dock':
            keep[36:43] = True
        q_hold = np.array(q_hold, float)
        q_hold[7:50] = np.where(keep, START_JOINTS, q_hold[7:50])
    settle_fn = None
    if SETTLE_REPLAN_S is not None:
        # DEVELOPMENT (REPLAN_NOTES item B): the replan's plan reference is the raise reference (--raise-plan-ref), plus the
        # planted-foot change since the settle capture (policy side); the in-hand pose is the labelled stand-in
        if not a.raise_plan_ref:
            ap.error('--settle-replan needs --raise-plan-ref (the plan reference of the replan is the raise reference)')
        if a.settle_inhand is None:
            ap.error('--settle-replan needs --settle-inhand standin or library (no default)')
        if a.settle_base is None:
            ap.error('--settle-replan needs --settle-base standin or nominal (no default)')
        if not np.all(np.isfinite(a.settle_base_err)) or not np.all(np.isfinite(a.settle_inhand_err)):
            ap.error('--settle-base-err and --settle-inhand-err must be finite')
        if np.any(np.abs(a.settle_base_err[:3]) > 100.) or np.any(np.abs(a.settle_base_err[3:]) > 10.) or \
                np.any(np.abs(a.settle_inhand_err[:3]) > 10.) or np.any(np.abs(a.settle_inhand_err[3:]) > 10.):
            ap.error('settle errors: |translation| <= 100 mm for the base, <= 10 mm for the in-hand pose; |rotation| <= 10 deg')
        if a.settle_base == 'nominal' and any(float(v) != 0.0 for v in a.settle_base_err):
            ap.error('--settle-base-err is used with --settle-base standin only')
        if a.settle_hold_override_s is not None and not (np.isfinite(a.settle_hold_override_s) and 0.0 < a.settle_hold_override_s <= 10.0):
            ap.error('--settle-hold-override-s must be finite and in (0, 10] s')
        settle_fn = make_settle_replan(root, cand, a.dest, q_hold, RAISE_PLAN_BASE_REF, zc=a.zc, inhand=a.settle_inhand,
                                       base_mode=a.settle_base, base_err=a.settle_base_err, inhand_err=a.settle_inhand_err,
                                       hold_override_s=a.settle_hold_override_s, waist_hold=a.settle_waist_hold,
                                       waist_speed_limit=a.settle_waist_speed_limit, arm_only_from_capture=a.settle_arm_only_from_capture,
                                       gate_enforce=not a.settle_gate_log_only, sonic_ref_frozen=a.settle_sonic_ref_frozen,
                                       legs_hold=a.settle_legs_hold, stop_after_align=a.settle_stop_after_align,
                                       stand_test=stand_test_spec(a.settle_stand_test), sequence=sequence_spec(a.settle_sequence))
    res = run_variant(planner, segs_arg, q_hold, T_truth, slots[a.dest], slots, a.label, cand, rest_fn=rest, settle_fn=settle_fn, base_comp=a.base_comp,
                      grip_off=(getattr(planner, 'milestone_grip_off', None) if a.milestone else None),
                      comp_stages=(BASE_COMP_STAGES_SUPPORTED if a.milestone else None), reest_fn=reest_fn,
                      corr=a.correct, limp=(a.release == 'limp'), push_fn=push_fn, post_fn=post_fn,
                      push_cap=a.push_cap_rad, sep_fn=sep_fn, err_mm=a.err_mm, trace_part=a.trace_part, pad_log=a.pad_log, exec_base=exec_base, trace_from=a.trace_from, log_rack=a.log_rack, stall_detect=a.stall_detector,
                   stall_thresh=a.stall_thresh_rad, stall_ticks=a.stall_ticks, stand_fn=stand_fn, warm=warm,
                      wide_bounds=a.base_comp_wide, tilt_trace=a.tilt_trace,
                      live_ref=(a.sonic_ref == 'live'), standoff=standoff_cfg,
                      bounds=(None if a.base_comp_bound_mm is None else (1e-3 * a.base_comp_bound_mm, np.radians(a.base_comp_bound_deg))),
                      use_waist=not a.base_comp_no_waist, guard=a.base_comp_guard, guard_in_hand=policy_T,
                      every=a.base_comp_every, lead_tau=a.base_comp_lead_tau, waist_lp_tau=a.base_comp_waist_lp_tau,
                      ref_planned=a.base_comp_ref_planned, rehearsal=a.base_comp_rehearsal,
                      rehearsal_standoff_mm=a.base_comp_standoff_mm)
    if isinstance(res.get('stand'), dict):
        from .insert_stand import summarise
        res['stand_arm'] = a.stand if not (a.stand == 'hold' and a.hold_at == 'lead_end') else 'hold_lead_end_diagnostic'
        res['stand'] = summarise(res['stand'], res['stand'].get('t_insert_start'))
        for key in ('failed', 'stand_fail', 'fall_t'):
            if res['stand'].get(key) is not None and res['stand'].get(key) is not False:
                # amend. 11 review: a fall (truth tilt or height trip, stand fall_t) is a failure of the run, not only a note
                if key == 'failed':
                    reason = res['stand'][key]
                elif key == 'stand_fail':
                    reason = 'stand: %s' % (res['stand'][key],)
                else:
                    reason = 'stand: fall at %s s (truth tilt or height trip)' % (res['stand'][key],)
                res['failed'] = list(res.get('failed') or []) + [str(reason)[:200]]
                res['placed'] = False
    trace = res.pop('part_trace', None)
    res['push'] = a.push
    res['push_cap_rad'] = a.push_cap_rad
    res['finger_limit_Nm'] = planner.arm.limit[-7:].round(3).tolist()
    res['z_c'] = a.zc
    res['place'] = a.place
    res['open_order'] = a.open_order
    res['lean_wall'] = a.lean
    res['release'] = a.release
    res['open_frac'] = a.open_frac
    res['finger_open'] = a.finger_open
    res.update(planned)
    res['est_dt_mm'] = a.est_dt_mm
    res['est_rot_deg'] = a.est_rot_deg
    res['exec_base'] = None if exec_base is None else [float(v) for v in exec_base]
    res['plan_base'] = None if plan_base is None else [float(v) for v in plan_base]
    # DEVELOPMENT (NOTES 39ae amendment 2): the base the gate-planned segments used (the stand's measured base); plan_base above is
    # the command-line draw base and is not the planning base when --stand gate plans after the gate
    res['plan_base_used'] = (res.get('stand') or {}).get('plan_base_used') if isinstance(res.get('stand'), dict) else None
    res['release_order'] = a.release_order
    res['retract_nudge_mm'] = a.retract_nudge_mm
    res['retract_nudge_dir'] = a.retract_nudge_dir
    res['hand_part_override_mm'] = a.hand_part_override_mm
    res['seed'] = hold_seed(a.hold_run)
    res['hold_run'] = str(a.hold_run or HOLD_RUN)
    res['bench_pin_base'] = bool(_os_bench.environ.get('TRIM_BENCH_PIN_BASE', '0') == '1')
    res['milestone'] = bool(a.milestone)
    res['no_truth_plan'] = bool(a.no_truth_plan)
    res.update(reference_mode_record(a.sonic_ref))     # 39bi: the SONIC reference mode of this run, recorded in the result
    # the planner's in-hand input: the policy grasp-time estimate when --no-truth-plan (evaluation error only in the record)
    res['grasp_estimate'] = grasp_rec
    # DEVELOPMENT (NOTES 39ae amendment 4, evaluation only): the planned raise's rotation, and the static-hold record if on
    if RAISE_PATH and isinstance(exec_plan.get('rep'), dict):
        RAISE_PATH['pitch_phase_deg'] = exec_plan['rep'].get('raise_pitch_deg')    # the planner's phase-A pitch (insert_plan)
    res['raise_path'] = dict(RAISE_PATH) if RAISE_PATH else None
    res['static_holds'] = [dict(h) for h in STATIC_HOLD_PLAN] if a.static_holds else None
    res['static_hold_stages'] = [dict(r.get('static_hold') or {}, stage=r.get('stage'), slip_mm_max=r.get('slip_mm_max'))
                                 for r in (res.get('segments') or []) if str(r.get('stage', '')).startswith('static hold')
                                 ] if a.static_holds else None
    if a.milestone:
        _er = exec_plan.get('rep') or rep
        res['executed_plan'] = dict(stages=[st.get('stage') for st in _er.get('stages', [])], failure=_er.get('failure'),
                                    retract_reversed=_er.get('retract_reversed'), setdown_margin=_er.get('setdown_margin'),
                                    grip_off_rad=np.round(np.asarray(planner.milestone_grip_off, float), 4).tolist())
    res['plan_overrides'] = rep.get('overrides', [])
    res['nudge_dir'] = rep.get('nudge_dir')
    res['nudge_mm'] = rep.get('nudge_mm')
    res['free_settle_s'] = FREE_SETTLE_S
    res['stop_support'] = rep.get('stop_support')
    res['plan'] = dict(push=rep.get('push'), walk_drop_m=rep.get('walk_drop_m'), stop_origin_x=rep.get('stop_origin_x'),
                       hand_rack_min_mm=rep.get('hand_rack_min_mm'), clear_rack_min_mm=rep.get('clear_rack_min_mm'),
                       err_mm=a.err_mm, squeeze=a.squeeze, raise_order=a.raise_order, grid=grid,
                       stages=[{k: v for k, v in st.items()} for st in rep.get('stages', [])])
    if a.diag_rigid_base:
        res = diag_guard(res)
        res['diag_rigid_base'] = diag_record(DIAG_LAST)
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    standoff_trace = res.pop('standoff_log', None)      # DEVELOPMENT (--standoff-raise): the 10 ms log goes to its own file
    res = oracle_output(res, a.oracle_replan)
    (out / (a.label + '.json')).write_text(json.dumps(res, indent=1, default=float))
    if standoff_trace is not None:
        (out / (a.label + '_standoff_trace.json')).write_text(json.dumps(standoff_trace, default=float))
    if trace is not None:
        trace = oracle_output(trace, a.oracle_replan)
        (out / (a.label + '_part_trace.json')).write_text(json.dumps(trace, default=float))
    keys = ('label', 'part_rack_ticks', 'hand_rack_ticks', 'part_robot_ticks', 'grip_before')
    if not a.diag_rigid_base:
        keys = keys[:1] + ('placed', 'failed', 'lean_side', 'partner_free_width_mm', 'mouth_setback_mm',
                           'final_half_second_span_mm', 'final_half_second_angle_deg') + keys[1:]
    printed = {k: res.get(k) for k in keys}
    print(json.dumps(oracle_output(printed, a.oracle_replan), default=float))


if __name__ == '__main__':
    main()
