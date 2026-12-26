"""Run B, own measurements and laws for run_b_live (DEVELOPMENT, simulation only, used only with TRIM_RUN_B=1).

  load_stage1         rows of stage 1 from a file with a given hash; label 'development: path for one stand'
  StandStill          is the robot at rest: wrist against each foot (encoders) and mean gyro vector over 0.3 s
  StandOdometry       pelvis pose in the rack frame while the feet stand: rest record + movement seen by the leg encoders and the IMU
  ArmFeedforward      gravity and speed torque of the 8 path joints + weight of the held part (own model)
  PathLaw             leg law of stage 1 and both legs: armhold_law table with the settings of the bench

INPUTS: joints, rates, gyro, policy attitude, rest record, wrist estimate, files of the design. The MuJoCo model is a robot model without
simulation: every quantity is computed from these inputs in an MjData object of its own.
"""
import hashlib
import io

import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation as Rot

from . import armhold_law as AH
from .insert_cont import PATH_JOINTS
from .run_b_flow import RuleRefusal
from .standlqr import LEG_NAMES, ankle_rel, pelvis_estimate

G = 9.81
ROW_S = 0.01
WRIST = 'right_wrist_yaw_link'
# Leg law of stage 1 and both legs, as on the bench (bench14: att 0.0, react 1, no integral, 1.5 s blend, 3.0 s stand after the path)
ATT_WEIGHT, REACT, KI_ATT, BLEND_S, STAND_S = 0.0, True, 0.0, 1.5, 3.0
# TRIM_LEG_FORCES, a setting of the run: give the legs the velocity forces of the arm and the inertia of the part in advance, too (field uv of a table, armhold_law.planned_forces), in the tables named here. off (default): no table has the field and every torque is
# the same bit for bit. stage1: only the table of stage 1, the law has zeros in both legs. all: both tables. Only the law from stage 1 on has this setting; the take-over law stands on two equal rows, there both forces are zero.
# The limits are 1.7 times the largest value of the two paths of f1 and S13 v6; a table above its limit is refused by name (SPEC_leg_law_forces_v5.txt, c0dc2d3f, section 2)
FORCES_SETTING, FORCES_IN, FORCES_MAX_NM = 'TRIM_LEG_FORCES', dict(off=(), stage1=('stage1',), all=('stage1', 'legs')), dict(stage1=0.35, legs=0.11)
STILL_1_S = 2.0                      # standstill after stage 1 in its table (bench path: 9.56 s to 11.56 s)
LEAD_S = 0.5                         # standstill in front of leg 1 in the table of the legs: the 50 ms mean of the arm acceleration needs rows at rest before the
                                     # motion (without it the reaction torque of the arm starts with a step)
REST_MARGIN_S = 0.05                 # the table time rests this long before the next motion (outside that mean)
JOIN_RAD = 5e-4                      # the nominal path starts at the end of stage 1 (as run_b_live.JOIN_RAD)


GRIP_MOVED_RAD = 0.050               # fingers of the grip between table and start of the leg law: largest creep in dry run A 9 mrad (the part turns in the hand)
ONE_MOMENT_S = 0.1                   # stand and part pose of a stage 1 file belong to the same moment
STAND_ERROR_MM, STAND_ERROR_DEG = (0.4, 0.1, 1.4), 0.01      # error of the own stand estimate against the true stand (rack axes; one development walk, evaluation)
PICTURE_ERROR_MM, PICTURE_ERROR_DEG = 1.8, 0.10      # error of the wrist picture against the true part pose (same walk); the turning in the
                                     # hand since the picture is not in it: the row check of stage 1 tests it with the live values


def forces_setting(env):
    """TRIM_LEG_FORCES: off (also when it is not set), stage1 or all. Any other word is refused, empty text too, so that a misspelt one does not run as off."""
    v = env.get(FORCES_SETTING, 'off')
    if v not in FORCES_IN:
        raise ValueError('%s must be off, stage1 or all (got %r)' % (FORCES_SETTING, v))
    return v


class StandLost(RuleRefusal):
    """The robot no longer stands as in the leg table, or the fingers have moved: a named limit."""


def _rot(q):
    w, x, y, z = np.asarray(q, float)
    return Rot.from_quat([x, y, z, w])


def _wxyz(R):
    x, y, z, w = R.as_quat()
    return np.array([w, x, y, z])


def load_stage1(path, sha256):
    """Rows of stage 1 up to its stop (the standstill after it belongs to the flow), columns in PATH_JOINTS order. The file is read once, its
    hash must be the given one. Returns dict(t, q, W, pelvis_pos, pelvis_quat, t_stand_s, t_part_s, spread, sha256, label); W and the pelvis are the
    planned ones, t_stand_s and t_part_s the times (s, clock of the run they come from) at which this stand and this part pose were true."""
    try:
        with open(path, 'rb') as f:
            data = f.read()
    except OSError as e:
        raise ValueError('stage 1 file refused: %s: %s' % (type(e).__name__, e)) from None
    s = stage1_rows(data, sha256)
    ts, tp = s['t_stand_s'], s['t_part_s']
    if ts is None or tp is None or not np.isfinite(ts) or not np.isfinite(tp):
        raise ValueError('stage 1 file refused: time of the stand (t_stand_s) or of the part pose (t_part_s) missing')
    if abs(ts - tp) > ONE_MOMENT_S + 1e-9:
        raise ValueError('stage 1 file refused: stand of %.2f s and part pose of %.2f s are not from one moment (limit %.1f s)' % (ts, tp, ONE_MOMENT_S))
    for key, need, unit in (('W_spread_axis_mm', PICTURE_ERROR_MM, 'mm'), ('W_spread_axis_deg', PICTURE_ERROR_DEG, 'deg'),
                            ('B_spread_axis_mm', STAND_ERROR_MM, 'mm'), ('B_spread_axis_deg', STAND_ERROR_DEG, 'deg')):
        have = s[key]
        if have is None or have.shape != (3,) or not np.all(np.isfinite(have)):
            raise ValueError('stage 1 file refused: %s missing (error that the plan covers, per axis)' % key)
        if np.any(have < np.asarray(need) - 1e-9):
            raise ValueError('stage 1 file refused: the plan covers %s %s per axis (%s), the own estimate needs %s' % (have.tolist(), unit, key, need))
    return s


def stage1_rows(data, sha256):
    """Content of the file without the rule of the one moment (older bench files have no times): for calculations, never for a live run."""
    h = hashlib.sha256(data).hexdigest()
    if not sha256 or len(sha256) != 64 or h != sha256:
        raise ValueError('stage 1 file refused: sha256 %s is not the given %s' % (h[:16], (sha256 or 'none')[:16]))
    try:
        return _rows(data, h)
    except ValueError as e:
        raise e if str(e).startswith('stage 1 file refused') else ValueError('stage 1 file refused: %s' % e) from None
    except Exception as e:                                    # a key is missing or has another size
        raise ValueError('stage 1 file refused: %s: %s' % (type(e).__name__, e)) from None


def _rows(data, h):
    z = np.load(io.BytesIO(data), allow_pickle=False)
    names = [str(n) for n in z['joint_names']]
    if sorted(names) != sorted(PATH_JOINTS):
        raise ValueError('stage 1 file refused: joint names %s' % names)
    t, q = np.asarray(z['t'], float), np.asarray(z['q'], float)[:, [names.index(n) for n in PATH_JOINTS]]
    n = int(np.searchsorted(t, float(z['stop_reached_t']) + 1e-9, side='right'))
    if n < 2 or not (np.all(np.isfinite(t)) and np.all(np.isfinite(q)) and np.all(np.diff(t) > 0)):
        raise ValueError('stage 1 file refused: rows invalid')
    if np.abs(q[n - 1:] - q[n - 1]).max() > 1e-9:
        raise ValueError('stage 1 file refused: the joints still move after stop_reached_t')
    W = np.asarray(z['W'], float)
    if W.shape != (4, 4) or not all(np.all(np.isfinite(np.asarray(z[k], float))) for k in ('W', 'base_ref_pos', 'base_ref_quat')):
        raise ValueError('stage 1 file refused: part pose or pelvis pose missing or not finite')
    first = lambda a: np.asarray(a, float)[0] if np.asarray(a).ndim == 2 else np.asarray(a, float)
    when = {k: float(z[k]) if k in z.files else None for k in ('t_stand_s', 't_part_s')}
    when.update({k: np.asarray(z[k], float) if k in z.files else None for k in ('W_spread_axis_mm', 'W_spread_axis_deg', 'B_spread_axis_mm', 'B_spread_axis_deg')})
    return dict(when, t=t[:n] - t[0], q=q[:n], W=W, pelvis_pos=first(z['base_ref_pos']), pelvis_quat=first(z['base_ref_quat']),
                sha256=h, label='stage 1: development, path for one stand (sha256 %s)' % h[:16])


REST_WINDOW_S = 0.3                  # rule "robot at rest" for the picture at the 0.20 m stop (23 Dec): all samples of this window
REST_WRIST_MM_S = 0.5                # wrist against the left foot and against the right foot: slope of a straight line through the samples
SOLE_TILT_DEG, SOLE_LEVEL_MM = 0.6, 0.7   # height from the legs: angle of a sole to the horizontal, height left minus right (from the stands of 19 recorded walks, 24 Dec)
REST_GYRO_DEG_S = 0.10               # length of the mean gyro vector of the window, bias removed


class StandStill:
    """Rule "robot at rest": speed of the wrist against each foot (joints of legs, waist and right arm; least squares line per axis, then the length)
    and the mean gyro vector, over the last REST_WINDOW_S.
    gyro_bias (rad/s): mean of an earlier standstill. Zero here, because the simulated gyro has no bias; with a real one it has to be measured first.
    Known limit: the rule sees the motion of the robot, not of the part in the hand. In dry run A (live finger gains, carry
    posture) it passes from 1.3 s after the feet gate on, while the part tip still moves at about 3 mm/s (0.5 s windows, largest 3.6), because the part
    turns in the resting hand; the tip stays below 2.0 mm/s only 3.8 s later. The rule does not guarantee the drift budget of the launch rule."""

    def __init__(self, m, gyro_bias=(0.0, 0.0, 0.0)):
        self.m, self.d, self.bias = m, mj.MjData(m), np.array(gyro_bias, float)
        self.wrist, self.feet = m.body(WRIST).id, [m.body('%s_ankle_roll_link' % s).id for s in ('left', 'right')]
        self.n = int(round(REST_WINDOW_S / AH.DT))
        self.clear()

    def clear(self):
        self.rows = []

    def add(self, t, joints, gyro):
        d = self.d
        d.qpos[:] = 0.0; d.qpos[3] = 1.0; d.qpos[7:50] = joints
        mj.mj_kinematics(self.m, d)
        if self.rows and abs(float(t) - self.rows[-1][0] - AH.DT) > 1e-6:
            self.rows = []                                    # a gap in the samples: the window starts again
        left, right = [d.xmat[f].reshape(3, 3).T @ (d.xpos[self.wrist] - d.xpos[f]) for f in self.feet]
        self.rows.append(np.r_[float(t), left, right, np.asarray(gyro, float)])
        del self.rows[:-self.n]

    def measure(self):
        """dict(ok, wrist_mm_s (left, right), gyro_deg_s), or None while the window is not full."""
        if len(self.rows) < self.n:
            return None
        a = np.array(self.rows)
        t = a[:, 0] - a[:, 0].mean()
        slope = t @ a[:, 1:7] / (t @ t)
        v = [1e3 * float(np.linalg.norm(slope[k:k + 3])) for k in (0, 3)]
        g = float(np.degrees(np.linalg.norm(a[:, 7:].mean(axis=0) - self.bias)))
        return dict(ok=bool(max(v) < REST_WRIST_MM_S and g < REST_GYRO_DEG_S), wrist_mm_s=v, gyro_deg_s=g)


class SoleHeight:
    """Height of the pelvis above the robot's own two soles, along gravity: leg angles (mean over REST_WINDOW_S) and the attitude. Sole of a foot: mean of its four contact spheres; both feet count the same, whatever they carry.
    Used only when both soles are flat and equally high: angle to the horizontal at most SOLE_TILT_DEG, difference at most SOLE_LEVEL_MM. The floor is taken as level. A constant difference to the true height (about 0.6 mm in the
    recordings, the feet sink in) is not corrected."""

    def __init__(self, m):
        self.m, self.d, self.rows, self.n, self.feet = m, mj.MjData(m), [], int(round(REST_WINDOW_S / AH.DT)), []
        for side in ('left', 'right'):
            b = m.body(side + '_ankle_roll_link').id
            g = [i for i in range(m.ngeom) if m.geom_bodyid[i] == b and m.geom_type[i] == mj.mjtGeom.mjGEOM_SPHERE and m.geom_contype[i]]
            if len(g) != 4:
                raise ValueError('height from the legs: %d contact spheres at the %s foot, 4 expected' % (len(g), side))
            self.feet.append((b, g))

    def add(self, joints):
        self.rows.append(np.array(joints, float)); del self.rows[:-self.n]

    def measure(self, quat):
        """dict(ok, height_m, level_mm (left minus right), tilt_deg (left, right)), or None while the window is not full. quat: attitude of the pelvis; its heading does not matter."""
        if len(self.rows) < self.n:
            return None
        d = self.d; d.qpos[:] = 0.0; d.qpos[3:7] = np.asarray(quat, float) / np.linalg.norm(quat); d.qpos[7:50] = np.mean(self.rows, axis=0)
        mj.mj_kinematics(self.m, d)
        h = [-float(np.mean(d.geom_xpos[g][:, 2] - self.m.geom_size[g, 0])) for _, g in self.feet]
        tilt = [float(np.degrees(np.arccos(np.clip(d.xmat[b].reshape(3, 3)[2, 2], -1.0, 1.0)))) for b, _ in self.feet]
        level = 1e3 * (h[0] - h[1])
        return dict(ok=bool(np.all(np.isfinite(h + tilt)) and max(tilt) <= SOLE_TILT_DEG and abs(level) <= SOLE_LEVEL_MM), height_m=float(np.mean(h)), level_mm=level, tilt_deg=tilt)


class RestStand:
    """What the robot itself says about its stand while the rest pose is measured (rest_feet.GateFeeder). The rule StandStill at every tick: a picture counts only from the moment on from which it holds without a break.
    height: z of the record is the height from the legs (SoleHeight), measured only from ticks at which the robot stood; never replaced by the fixed one. why: what is missing now, '' for nothing."""

    def __init__(self, m, height, refuse_s):
        self.rule, self.soles, self.refuse_s = StandStill(m), SoleHeight(m) if height else None, float(refuse_s)      # refuse_s: time limit after the feet gate
        self.t = self.since = self.first = self.last = None
        self.refused, self.heights, self.still_why, self.soles_why = 0, [], '', ''

    @property
    def why(self):
        return '; '.join(x for x in (self.soles_why, self.still_why) if x)

    def step(self, t, joints, gyro):
        """Time since which the robot stands without a break, None while it does not."""
        self.t = float(t); self.rule.add(t, joints, gyro)
        r = self.rule.measure()
        if r is None or not r['ok']:
            self.since = None
            if self.soles is not None:
                self.soles.rows = []
            self.still_why = 'no rest measurement of the last %.1f s' % REST_WINDOW_S if r is None else 'not at rest: wrist against the feet %.2f / %.2f mm/s, mean gyro %.3f deg/s' % (*r['wrist_mm_s'], r['gyro_deg_s'])
            return None
        if self.since is None:
            self.since = float(t); self.first = self.since if self.first is None else self.first
        if self.soles is not None:
            self.soles.add(joints)
        self.still_why, self.last = '', r
        return self.since

    def accept(self, record):
        """The last word on a record that is complete: True, and its fields are filled in; or False, and the robot has to show anew that it stands."""
        record.update(still_first=self.first, still_since=self.since, still=self.last, z_source='fixed')
        if self.soles is None:
            return True
        r = self.soles.measure(record['attitude']); self.heights.append(dict(r or dict(ok=False), at_s=self.t))
        if r is not None and r['ok']:
            record.update(z_fixed=record['z'], z=r['height_m'], z_source='legs', soles=dict(r, mean_of_s=[self.t - (self.soles.n - 1) * AH.DT, self.t]), heights_refused=self.refused); self.soles_why = ''
            return True
        self.refused += 1
        self.soles_why = 'height from the legs refused %d x: ' % self.refused + ('no measurement of the last %.1f s' % REST_WINDOW_S if r is None else 'the soles are not flat and equally high: tilt %.2f / %.2f deg (limit %.1f), left minus right %+.2f mm (limit %.1f)'
                                                                                 % (*r['tilt_deg'], SOLE_TILT_DEG, r['level_mm'], SOLE_LEVEL_MM))
        self.rule.clear()                              # so the next tick is one without standstill: step() drops the joints and the feeder the fits
        return False

    def log(self):
        """For run_b_live.start_conditions, also when there is no record: first pass of the standstill rule and every height that was judged; heights None without the height from the legs."""
        return dict(first_s=self.first, heights=None if self.soles is None else [dict(x) for x in self.heights])


class StandOdometry:
    """Pelvis in the rack frame while both feet stand. anchor(): the accepted rest record and the encoders and policy attitude of the same tick.
    The movement since then comes from the planted ankles (standlqr.pelvis_estimate), turned from the policy's axes to those of the rack."""

    def __init__(self, m, shift_of):
        self.m, self.shift_of = m, shift_of                     # shift_of(path, pelvis_pos, pelvis_quat): base_shift_of of the planner
        self.qadr = np.array([m.joint(n).qposadr[0] for n in LEG_NAMES])
        self.p0 = None

    def _ankles(self, joints):
        return ankle_rel(self.m, self.qadr, np.asarray(joints, float)[self.qadr - 7])

    def anchor(self, record, joints, imu):
        p, a = np.array([record['x'], record['y'], record['z']], float), np.asarray(record['attitude'], float)
        if not (np.all(np.isfinite(p)) and a.shape == (4,) and abs(np.linalg.norm(a) - 1.0) < 1e-3):
            raise ValueError('rest record: position or attitude invalid')
        self.R0, self.ank0 = _rot(imu), self._ankles(joints)
        self.to_rack = _rot(a) * self.R0.inv()
        self.p0 = p

    def pose(self, joints, imu):
        if self.p0 is None:
            raise RuntimeError('pelvis pose asked before the rest record')
        R = _rot(imu)
        moved, _ = pelvis_estimate(self.ank0, self.R0, R, self._ankles(joints))
        return self.p0 + self.to_rack.apply(moved), _wxyz(self.to_rack * R)

    def base_shift(self, paths, joints, imu):
        p, q = self.pose(joints, imu)
        return np.asarray(self.shift_of(paths['path'], p, q), float)


def posture_of(m, joints):
    """Measured angle of every joint that the path does not move, by name: what the planner calls the posture."""
    return {m.joint(i).name: float(np.asarray(joints, float)[m.jnt_qposadr[i] - 7]) for i in range(m.njnt)
            if m.jnt_type[i] == mj.mjtJoint.mjJNT_HINGE and m.joint(i).name not in PATH_JOINTS}


def plan_state(m, stage1, odometry, joints, imu):
    """State for plan_nominal: commanded joints at the waiting point (end of stage 1), measured pelvis now, measured posture of all other joints."""
    p, q = odometry.pose(joints, imu)
    return dict(q_start=np.array(stage1['q'][-1], float), posture=posture_of(m, joints), pelvis_pos=p, pelvis_quat=q)


class ArmFeedforward:
    """Torque of the 8 path joints that carries arm and part at the measured state (bench: qfrc_bias + part load; here from own estimates)."""

    def __init__(self, m, part_kg, part_com):
        self.m, self.d, self.kg, self.com = m, mj.MjData(m), float(part_kg), np.asarray(part_com, float)
        self.dof = np.array([m.joint(n).dofadr[0] for n in PATH_JOINTS])
        self.wrist = m.body(WRIST).id

    def __call__(self, joints, rates, gyro, imu, W):
        m, d = self.m, self.d
        d.qpos[:] = 0.0; d.qpos[3:7] = np.asarray(imu, float) / np.linalg.norm(imu); d.qpos[7:50] = joints
        d.qvel[:] = 0.0; d.qvel[3:6] = gyro; d.qvel[6:49] = rates
        mj.mj_kinematics(m, d); mj.mj_comPos(m, d); mj.mj_comVel(m, d)
        bias = np.zeros(m.nv); mj.mj_rne(m, d, 0, bias)
        R, W = d.xmat[self.wrist].reshape(3, 3), np.asarray(W, float)
        com = d.xpos[self.wrist] + R @ (W[:3, :3] @ self.com + W[:3, 3])
        jp = np.zeros((3, m.nv)); mj.mj_jac(m, d, jp, None, com, self.wrist)
        return bias[self.dof] + self.kg * G * jp[2, self.dof]


def _grid(t):
    if np.abs(t - np.arange(len(t)) * ROW_S).max() > 1e-6:
        raise ValueError('path rows are not on the 10 ms grid')


class PathLaw:
    """Leg law from stage 1 on: ONE law (one start, one integral, one anchor) with two tables. The table of stage 1 needs only the stage 1 rows, the
    stand and the part pose, so it is built beside the plan; the table of both legs is built from the NOMINAL plan (run_b_flow.TABLE_FROM) while
    stage 1 moves, and takes over at the waiting point, where both tables hold the same posture. A corrected leg runs through the nominal rows,
    its time mapped linearly. While the target rests the table time goes on to the end of the standstill in the table (constant rows), as
    on the bench. Only stage 1 has the time line of the bench: its rows equal those of the bench table up to the standstill after it."""
    KEYS = ('t', 'pel', 'legs', 'u0', 'Kp', 'M', 'V', 'arm_rows', 'wy_rows', 'RQ', 'qdd_t', 'qdd')      # what the law reads from a table at each tick

    def __init__(self, m, part_kg, part_com, pelvis, brake_s=None, forces='off'):
        self.m, self.kg, self.com = m, float(part_kg), np.asarray(part_com, float)
        self.brake_s = brake_s                                  # braking time of the arm on a stop (run_b_live.STOP_RAMP_S), only for the forces of TRIM_LEG_FORCES
        if not 0. <= self.kg < np.inf: raise ValueError('mass of the held part: %s kg' % part_kg)
        self.forces = forces_setting({FORCES_SETTING: forces}) if self.kg or forces not in FORCES_IN else 'off'      # the word of the setting for THIS law. A law without a part (mass 0, the hand is open or opens) never has these forces: they are made for the held part, and the arm stands still by then
        self.forces_in = FORCES_IN[self.forces]                  # the tables that have the field uv
        self.pelvis = pelvis                                    # pelvis(joints, imu) -> position over the planted soles, attitude (insert_cont.own_pelvis)
        self.wrist = m.body(WRIST).id
        self.grip = np.array([int(m.jnt_qposadr[i]) - 7 for i in range(m.njnt) if m.joint(i).name.startswith('right_hand_')])
        self.grip_moved = None
        self.law = self.t_done = self.legs = None
        self.part = 1

    def _table(self, t, q, t_end, stand, which):
        joints, imu, W = stand
        p, a = self.pelvis(joints, imu)
        q0 = np.zeros(self.m.nq); q0[:3], q0[3:7], q0[7:50] = p, a, joints
        W = np.asarray(W, float)
        try:
            return AH.build_arm_table(self.m, q0, t, q, list(PATH_JOINTS), 0.0, t_end, self.wrist, self.kg, att_weight=ATT_WEIGHT, react=REACT, ki_att=KI_ATT,
                                      part_com=W[:3, :3] @ self.com + W[:3, 3], pel_shift=np.zeros(3), shift_t=(0.0, 1.0), forces=which in self.forces_in, forces_max_nm=FORCES_MAX_NM[which])
        except AH.ForceLimit as e:                    # a named limit: an orderly refusal, no error of the program
            raise RuleRefusal(str(e)) from e

    def build(self, stage1, joints, imu, W):
        """Job 1 (runs on copies): table and law of stage 1 for this stand. The table ends on an exact row in the standstill."""
        t, q = np.asarray(stage1['t'], float), np.asarray(stage1['q'], float)
        _grid(t)
        stand = (np.array(joints, float), np.array(imu, float), np.array(W, float))
        end = np.ceil((t[-1] + STILL_1_S) / 0.5 - 1e-9) * 0.5
        table = self._table(t, q, end, stand, 'stage1')
        return dict(law=AH.ArmTableLaw(self.m, table, self.wrist, self.kg), table=table, move=(0.0, t[-1]), end=end, stand=stand, q_end=q[-1])

    def build_legs(self, built, path):
        """Job 2: table of leg 1, its stop and leg 2 from the nominal plan, for the same stand and part pose as job 1.
        On purpose NOT with the joints of the moment of this call, unlike every call of the planner: both tables belong to one law with one anchor, and another
        stand in the second one puts a step into the torque where the tables change, which only the bench could judge (coordinator, 24 Dec). Size in run r2,
        largest over all rows and leg joints: with the stand of this call (6 s later) the torque of the table differs by 0.02 Nm, with that of the 0.20 m stop
        (19 s later, part, legs and waist pitch moved) by 0.32 Nm. The law itself reads the measured joints at every tick; the table is its reference."""
        t, q = np.asarray(path['t'], float) - float(path['t'][0]), np.asarray(path['q'], float)
        _grid(t)
        stop, go = int(path['stop_row']), int(path['go_row'])
        if not (0 < stop <= go < len(t) - 1):
            raise ValueError('nominal path: stop_row %d, go_row %d of %d rows' % (stop, go, len(t)))
        if np.abs(q[0] - built['q_end']).max() > JOIN_RAD:
            raise ValueError('nominal path starts %.2f mrad from the end of stage 1' % (1e3 * np.abs(q[0] - built['q_end']).max()))
        lead = int(round(LEAD_S / ROW_S)); q = np.vstack([np.tile(q[0], (lead, 1)), q]); t = np.arange(len(q)) * ROW_S
        end = t[-1] + STAND_S
        return dict(table=self._table(t, q, end, built['stand'], 'legs'), leg1=(t[lead], t[lead + stop]), leg2=(t[lead + go], t[-1]), end=end)

    def start(self, t, s, u_prev, built):
        """Take-over from the H law at standstill: the first torque is the last applied one, the difference leaves over BLEND_S. Refused when the
        stand is no longer the one of the table (5 mrad, 0.2 deg). The fingers of the grip have a coarse limit of their own: they follow the part, which
        turns in the hand while the robot stands, and all of them moved by 10 mrad change the leg torque by 0.0003 N m only. How far a hand closes when
        the part is gone has not been measured, so this limit is no proof that the part is held. grip_moved: the measured value (rad), for the record."""
        law, tb = built['law'], built['table']
        self._settings(tb, 'stage1')
        joints, rates, gyro, imu = s
        joints = np.array(joints, float)
        table = np.asarray(tb['q0'], float)[7:50][self.grip]
        self.grip_moved = float(np.abs(joints[self.grip] - table).max())
        if not self.grip_moved <= GRIP_MOVED_RAD:             # nan is refused too
            raise StandLost('fingers moved: part may have shifted or been lost (%.1f mrad since the table was made, limit %.0f)' % (
                1e3 * self.grip_moved, 1e3 * GRIP_MOVED_RAD))
        joints[self.grip] = table
        moved = law.check_expected(joints, np.array(imu, float))         # the limits of the table law (5 mrad, 0.2 deg), asked here so that a moved stand is told apart from an error
        if moved:
            raise StandLost('take-over check failed: ' + '; '.join(moved))
        law.start(t, joints, np.array(imu, float), u_prev=np.array(u_prev, float), blend_s=BLEND_S, expect=True)
        law.fade_s = self.brake_s
        self.law, self.one, self.t_done, self.legs, self.part, self.seg = law, built, None, None, 1, 'stage1'

    def record(self):
        """For the log of the run: whether the law counts the real left arm (TRIM_LEFT_ARM_TERM, asked of the law itself; None before its start), the word of TRIM_LEG_FORCES (without a part always off, with the reason), and the largest leg torque [Nm] of these forces in each part of the path: of stage 1 in its table, of a leg what the law has for its rows (zeros count as 0). None: no such field, or the table of this part was not used."""
        one, most = getattr(self, 'one', None), lambda uv: None if uv is None else float(np.abs(uv).max()); legs = self.law.uv if self.part == 2 else None
        return dict(left_arm_term=None if self.law is None else bool(self.law.left_on), forces=self.forces, **({} if self.kg else dict(reason='no part')), largest_nm=dict(stage1=None if one is None else most(one['table'].get('uv')), **{leg: None if legs is None else most(legs[self._rows(leg)]) for leg in ('leg1', 'leg2')}))

    def _settings(self, tb, which):
        have = (float(tb['att_weight']), bool(tb['react']), float(tb['ki_att']))
        if have != (ATT_WEIGHT, REACT, KI_ATT):
            raise ValueError('leg law table with att_weight %s, react %s, ki_att %s' % have)
        flag, field = bool(tb['forces']) if 'forces' in tb else False, 'uv' in tb      # a table without the entry was made without them
        if (flag, field) != (which in self.forces_in,) * 2: raise ValueError('leg law table of %s with forces %s, field uv %s; the setting is %s' % (which, flag, 'there' if field else 'missing', self.forces))

    def extend(self, legs):
        """The table of the legs is there; it is used from the first row of leg 1 on."""
        self._settings(legs['table'], 'legs')
        self.legs = legs

    def _rows(self, seg):
        """Every row of the table of the legs that the law uses in this leg: from the last one before it to the first one behind it."""
        (a, b), row = self.legs[seg], np.asarray(self.legs['table']['t'], float)
        return slice(max(np.searchsorted(row, a + 1e-9) - 1, 0), np.searchsorted(row, b - 1e-9) + 1)

    def leg_high(self, seg, length):
        """Asked before a corrected leg starts that lasts length seconds. The table is made for the nominal leg and its limit was looked at there; the law plays it in the time of the corrected leg, and these forces go with the square of that speed.
        '' when they stay within the limit of the legs, or when the legs do not have them; otherwise the named limit. The limit counts for the largest value of this leg, without the bound of the law on its speed (1.5)."""
        if 'legs' not in self.forces_in:
            return ''
        a, b = self.legs[seg]; most, speed = float(np.abs(np.asarray(self.legs['table']['uv'], float)[self._rows(seg)]).max()), (b - a) / float(length)
        if most * speed ** 2 <= FORCES_MAX_NM['legs']:
            return ''
        return 'forces of the planned movement: %s lasts %.2f s, planned %.2f s: leg torque %.3f Nm, limit %.2f Nm' % (seg, length, b - a, most * speed ** 2, FORCES_MAX_NM['legs'])

    def table_time(self, t, seg, clock, length):
        """Row time in the table of this part for the clock of a moving part that lasts length seconds."""
        a, b = self.one['move'] if seg == 'stage1' else self.legs[seg]
        if clock < length - 1e-9:
            self.t_done = None
            return a + (clock if abs(length - (b - a)) < 1e-9 else clock * (b - a) / length)
        if self.t_done is None:
            self.t_done = float(t)
        rest_end = {'stage1': lambda: self.one['end'], 'leg1': lambda: max(b, self.legs['leg2'][0] - REST_MARGIN_S), 'leg2': lambda: self.legs['end']}[seg]()
        return min(b + float(t) - self.t_done, rest_end)

    def torque(self, t, s, seg, clock, length):
        if seg != 'stage1' and self.part == 1:
            if self.legs is None:
                raise RuntimeError('table of the legs missing at the start of leg 1')
            for k in self.KEYS:
                setattr(self.law, k, np.asarray(self.legs['table'][k], float))
            if self.forces_in: self.law.uv = np.asarray(self.legs['table']['uv'], float) if 'legs' in self.forces_in else np.zeros((len(self.law.t), 12))      # not in KEYS, because without the setting no table has it. stage1: the field of stage 1 must not stay in the law
            self.part, self.t_done = 2, None
        ref = self.law.t0 + self.table_time(t, seg, clock, length)
        if seg != self.seg:
            # The law takes the speed of the table time from the last tick and scales the reaction torque of the arm with it. The table time jumps to the
            # first row of a leg here; without this the law would see the jump as speed (2.25 times the torque for one tick).
            a, b = self.legs[seg]
            self.law._last_ref, self.seg = (float(t) - AH.DT, ref - AH.DT * (b - a) / length), seg
        self.law.moving = clock < length - 1e-9
        joints, rates, gyro, imu = s
        return self.law.step(t, np.asarray(joints, float), np.asarray(rates, float), np.asarray(imu, float), np.asarray(gyro, float), t_ref=ref)
