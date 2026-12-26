"""Run B sequence (DEVELOPMENT, flag TRIM_RUN_B, default off). Pure decisions on simulated ticks; no wall clock, no truth.

Order: feet gate -> take-over -> rest record (head camera, accepted) -> nominal stage 1 and stage 2 paths during the standstill
(offline design data, PLAN_TICKS) -> stage 1 -> image at the waiting point -> correction (correct, fixed CORRECT_TICKS slot) ->
entry to the 0.20 m stop -> image at the stop -> correction (leg 2) -> rest.

Injected stage 2 interface: correct(path, base_shift, W_measured, t_image, leg=1, q_now=None) -> dict, or raises PathRefusal(rule, body_pair)
(agreed with a9c448eef63d96086, see CORRECT_SIGNATURE). Its planning_ticks is measured wall ms without a factor; it is logged,
never decided on (the correction always costs CORRECT_TICKS of simulated time).
A refusal that depends on the measured part pose (NEW_PICTURE_RULES) goes back once for a new picture, at the waiting point and at the stop.

Drift rule (coordinator, latest): PART: smallest distance to the side walls and shelf minus PART_OFFSET_MM must be at least
b x (time since the picture, to the end of the 2.5 s stop) + a + body motion of the leg; the time is counted once. a, b and body motion are settings of the run.
HAND, wrist, forearm: smallest distance minus HAND_OFFSET_MM must be at least HAND_ERR_MM + body motion of the leg (no creep term).
correct() returns the raw smallest distances in margins_mm with the keys MARGIN_KEYS (mm, before any offset).
"""
import math
import os

FLAG = os.environ.get('TRIM_RUN_B') == '1'          # default off: the flow is not used unless set
TICK_HZ = 1000
REST_WAIT_TICKS = 4000                              # rest record must be measured within 4 s of the stop
PLAN_TICKS = 8000                                   # nominal planning budget, 8 s simulated (offline design data)
CORRECT_TICKS = 1000                                # fixed correction slot: always this much simulated time (not decided on wall time)
CORRECT_SLOT_TICKS = CORRECT_TICKS  # the correction slot, named (row 0 is commanded when it ends)
W_ESTIMATE_TICKS = 500                              # module default of the flow (a2358a32, 75 of 75 images, median 0.17 s). The RUN uses 1000 (run_b_connection.RUN_SLOTS, coordinator 2026-12-23: 1.0 s at both pictures).
# Drift rule, numbers of the run: a_mm + b_mm_s x time since the picture is how far the part may have moved in the resting hand (farthest point), body_mm how far lean and sag of the
# robot carry the part to the shelf, to the divider and to the opposite wall from the picture to the end of the leg (SIDES), for each leg. Settings of each run without default (run_b_live.DRIFT); the registration names them with their source.
# Up to run r2 they were fixed here: a 2.0 mm (error of the measurement), b 2.0 mm/s (planning value; bench in insertion posture at most 1.48 mm/s), no body motion.
# lag_mm: how far the arm runs behind its command while it moves, by side. It is subtracted from every distance of a leg, because margins_mm is the smallest over the rows of the moving arm.
DRIFT_MAX = dict(a_mm=10.0, b_mm_s=10.0, body_mm=20.0, lag_mm=5.0)      # a larger setting is a slip of the pen
SIDES = ('part_z-', 'part_y-', 'part_y+')           # order of body_mm in each leg: shelf, divider of the slot, opposite wall. The hand takes the largest of the three
HAND_ERR_MM = 2.0                                   # measurement error for hand, wrist and forearm: fixed, they do not slip
PART_OFFSET_MM = 3.0                                # part: smallest raw distance to the side walls and shelf minus this
HAND_OFFSET_MM = 5.0                                # hand, wrist, forearm: smallest raw distance minus this; no creep term
MARGIN_KEYS = ('part_y+', 'part_y-', 'part_z-', 'hand')
TABLE_FROM = 'nominal'                              # balance table of the nominal path; 'corrected' is refused (no partial rebuild)
TABLE_FROMS = ('nominal', 'corrected')
PART_KEYS = ('part_y+', 'part_y-', 'part_z-')
RETRY_MAX = 1
MAX_CORRECT_DELAY_S = 0.05                           # a retry may come up to 50 ticks after the image; the delay is charged in the drift time
STOP_HOLD_S = 2.5                                    # standstill at the 0.20 m stop (leg 1 end time = stop + this)
END_STILL_S = 1.0                                    # planned standstill at full depth after leg 2; the first live runs end there, fingers not opened (coordinator, 23 Dec)
NEW_PICTURE_RULES = ('grasp_contact', 'correction outside the slot', 'leg 2 starts at the stop', 'part_wall', 'part_shelf', 'part_other_rack', 'forearm_rack', 'rest_rack', 'arm_body', 'part_body', 'own_links',
                     'hand_links', 'wrist_links', 'drift rule')      # refusals of a correction that depend on the measured pose: one new picture may change them
STOP_SLACK_S = 0.1                                   # the stop must be reached by the planner's time plus this slack


def ticks_of(d):
    """Tick count of a planner result: top level or in 'info'. None when absent (then the step is refused)."""
    if not isinstance(d, dict):
        return None
    if 'planning_ticks' in d:
        return d['planning_ticks']
    return (d.get('info') or {}).get('planning_ticks')


def drift_numbers(d):
    """The setting dict(a_mm, b_mm_s, body_mm=((shelf, divider, opposite wall) of leg 1, the same of leg 2), lag_mm=(shelf, divider, opposite wall)), complete and sensible, or ValueError by name.
    Zero is refused: nothing of this is known to be zero."""
    try:
        out = dict(a_mm=d['a_mm'], b_mm_s=d['b_mm_s'], body_mm=tuple(tuple(x) for x in d['body_mm']), lag_mm=tuple(d['lag_mm']))
        if set(d) != set(DRIFT_MAX) or [len(x) for x in out['body_mm'] + (out['lag_mm'],)] != [3, 3, 3]:
            raise ValueError
    except (TypeError, ValueError, KeyError):
        raise ValueError('drift rule: a_mm, b_mm_s, body_mm (three sides for each of two legs) and lag_mm (three sides) are needed, no default (got %r)' % (d,)) from None
    for k, v in (('a_mm', out['a_mm']), ('b_mm_s', out['b_mm_s'])) + tuple(('body_mm', v) for x in out['body_mm'] for v in x) + tuple(('lag_mm', v) for v in out['lag_mm']):
        if isinstance(v, bool) or not _n_finite([v], 1) or not 0. < float(v) <= DRIFT_MAX[k]:
            raise ValueError('drift rule: %s must be above 0 and at most %.0f (got %r)' % (k, DRIFT_MAX[k], v))
    return dict(a_mm=float(out['a_mm']), b_mm_s=float(out['b_mm_s']), body_mm=tuple(tuple(float(v) for v in x) for x in out['body_mm']), lag_mm=tuple(float(v) for v in out['lag_mm']))


def body_of(drift, leg, key):
    """Body motion of a leg [mm] for one margin key: part by side, hand the largest (its distance has no direction)."""
    v = drift['body_mm'][leg - 1]
    return max(v) if key == 'hand' else v[SIDES.index(key)]


def lag_of(drift, key):
    """Lag of the moving arm [mm] for one margin key: part by side, hand the largest."""
    return max(drift['lag_mm']) if key == 'hand' else drift['lag_mm'][SIDES.index(key)]


def side_motion(drift, leg):
    """Body motion of a leg plus lag of the arm, by side (SIDES) [mm]: what the drift rule takes off and what the goal choice of the planner knows."""
    return [b + a for b, a in zip(drift['body_mm'][leg - 1], drift['lag_mm'])]


def wait_left(longest_s, before, after, b_mm_s):
    """The ONE place that shortens the longest wait at the 0.20 m stop when the distances of leg 1 are smaller than those the planner calculated it with. longest_s: value of the planner for before; before, after:
    distance of the part by side [mm]. The planner's own formula lies in the pinned file; it takes the smallest of the three sides, so only a change of the smallest one costs time."""
    return float(longest_s) - (min(float(before[k]) for k in SIDES) - min(float(after[k]) for k in SIDES)) / b_mm_s


def need_mm(time_s, a_mm, b_mm_s, body_mm, lag_mm):
    """The ONE sum of the drift rule for a side of the part [mm]: its distance minus PART_OFFSET_MM must reach it. Body motion and lag of the arm are terms of their own."""
    return b_mm_s * time_s + a_mm + body_mm + lag_mm


def drift_ok(time_s, distance_mm, side, a_mm, b_mm_s, body_mm, lag_mm=0.):
    """Rule for one margin key. side in PART_KEYS: distance - PART_OFFSET_MM >= b_mm_s * time_s + a_mm + body_mm + lag_mm,
    with time_s the time since the picture to the end of the stop. side 'hand': distance - HAND_OFFSET_MM >= HAND_ERR_MM + body_mm + lag_mm (no creep).
    a and b are the movement of the part in the hand and the error of its measurement alone, body_mm lean and sag of the robot, lag_mm the arm behind its command while it moves: nothing is counted twice.
    a holds the error of picture, hand fit and stand estimate together.
    Any missing or non-finite input refuses by name."""
    if side not in MARGIN_KEYS:
        return False, 'unknown margin key %r' % (side,)
    if distance_mm is None or isinstance(distance_mm, (str, bytes, list, tuple, dict)):
        return False, '%s distance missing or not a number' % side
    try:
        d = float(distance_mm)
    except (TypeError, ValueError):
        return False, '%s distance missing or not a number' % side
    if not math.isfinite(d):
        return False, '%s distance not finite' % side
    if side == 'hand':
        free = d - HAND_OFFSET_MM
        if not free >= HAND_ERR_MM + body_mm + lag_mm:
            return False, 'hand free distance %.2f mm (distance %.2f - %.1f) below %.1f mm measurement error + %.2f mm body motion + %.2f mm lag of the arm' % (free, d, HAND_OFFSET_MM, HAND_ERR_MM, body_mm, lag_mm)
        return True, ''
    if time_s is None:
        return False, 'drift time missing for %s' % side
    try:
        tt = float(time_s)
    except (TypeError, ValueError):
        return False, 'drift time not a number'
    if not math.isfinite(tt) or tt < 0:
        return False, 'drift time not finite or negative'
    free = d - PART_OFFSET_MM
    if not free >= need_mm(tt, a_mm, b_mm_s, body_mm, lag_mm):
        return False, '%s free distance %.2f mm (distance %.2f - %.1f) below worst-case creep %.2f mm + %.1f mm error + %.2f mm body motion + %.2f mm lag of the arm' % (
            side, free, d, PART_OFFSET_MM, b_mm_s * tt, a_mm, body_mm, lag_mm)
    return True, ''


class RuleRefusal(Exception):
    """A named limit was not kept: an orderly refusal. Every other exception is an error of the program."""


ERROR_RULES = ('missing input', 'planner not released', 'library entry', 'old posture')      # names that the planner uses when its input is wrong: errors of the program, no limits


def is_rule(e):
    return isinstance(e, RuleRefusal) and getattr(e, 'rule', None) not in ERROR_RULES


class PathRefusal(RuleRefusal):
    """Raised by correct() when a rule is broken: terminal (no retry, no search online)."""
    def __init__(self, rule, body_pair):
        super().__init__('%s (%s)' % (rule, body_pair))
        self.rule = rule
        self.body_pair = body_pair


CORRECT_SIGNATURE = """correct(path, base_shift, W_measured, t_image, leg=1, q_now=None, t_start=None, posture=None) -> dict on success:
(t_start: the real tick at which row 0 is commanded, on the clock of t_image; the flow passes row0_time(call time))
  {'path': ..., 'planning_ticks': measured wall ms of the call (logged only, no factor),
   't_to_x0_s': float (leg 1: time from t_image to the front at x = 0; None on leg 2),
   't_to_stop_s': float (time from t_image, or from the stop image on leg 2, to the 0.20 m stop / full depth),
   't_to_stop_end_s': float (the same to the end of the 2.5 s stop; the drift rule uses this one),
   'margins_mm': {'part_y+', 'part_y-', 'part_z-', 'hand'}: raw smallest distances in mm (no offset), each over the whole path}
  or raises PathRefusal(rule, body_pair). path: the nominal dict from plan_nominal (the same dict for both legs);
  base_shift: 6-vector [dx, dy, dz, droll, dpitch, dyaw]: metres and Euler angles (scipy 'zyx' of the rotation from the planned
  pelvis to the measured one, rad) of the pelvis at the time of the image, relative to path['pelvis_pos'] / path['pelvis_quat']
  (rack frame), applied ONCE to the path given in; the planner computes it from the measured pose;
  W_measured: 4x4 wrist-to-part; t_image: simulated seconds;
  q_now: commanded joints, rad, selected by NAME from joint_names: right_shoulder_pitch, right_shoulder_roll, right_shoulder_yaw,
  right_elbow, right_wrist_roll, right_wrist_pitch, right_wrist_yaw, waist_yaw; from v18 also waist_roll (9 values).
  For leg 2 the last commanded row of the corrected leg 1, mandatory. Any exception from correct() is a refusal by name.
  posture: dict(t, joints): every joint that the path does not move (legs, waist roll and pitch, left arm, all fingers) by name, measured at the time t of the
  picture. Mandatory for both legs in connection and planner adapter; one from another moment is refused by name ('old posture'). In run r2 the adapter used the
  posture of the plan, 13 to 21 s old: waist pitch was 4.7 to 8.3 mrad off, 3 to 5 mm at the front of the part.
  The same nominal dict is passed for both legs with leg=1 and leg=2. Leg 2 passes q_now = the last commanded row of leg 1.
  No search online."""


def feed_rest(flow, gate, t_now, gyro, accel, joints, depth=None):
    """Drive the flow's rest state from a RestFromFeetGate (rest_feet.py), one call per control tick. Before take-over the gate
    is stepped (it integrates the gyro) but the flow is not called. Once the flow is in 'rest' the gate's result goes to it;
    'not measured' refuses by name with the gate's reason and refusal counts. Returns the flow result or None."""
    out = gate.step(t_now, gyro, accel, joints, depth=depth)
    if flow.state != 'rest':
        return None
    if out is None:
        return flow.rest(flow.t_takeover, t_now, None)
    if out == 'not measured' or (isinstance(out, dict) and out.get('status') == 'not measured'):
        return flow._refuse('rest pose not measured (gate reason: %s; refusals %s)' % (
            getattr(gate, 'reason', None), getattr(gate, 'refusals', None)), rule=True)
    return flow.rest(flow.t_takeover, t_now, out)


def _n_finite(v, n):    # n finite numbers; q_now is checked against the planner's joint count by the planner
    try:
        vals = [float(x) for x in v]
    except (TypeError, ValueError):
        return False
    return len(vals) == n and all(math.isfinite(x) for x in vals)


def _pelvis_ok(pos, quat):
    if not _n_finite(pos, 3) if pos is not None else True:
        return False
    if pos is None or quat is None or not _n_finite(quat, 4):
        return False
    return abs(sum(float(x) ** 2 for x in quat) - 1.0) < 1e-3


def _six_finite(v):
    try:
        vals = [float(x) for x in v]
    except (TypeError, ValueError):
        return False
    return len(vals) == 6 and all(math.isfinite(x) for x in vals)


def stage2_stub_correct(path, base_shift, W_measured, t_image, leg=1, q_now=None, t_start=None, posture=None):
    """STUB with the agreed signature (see CORRECT_SIGNATURE). Labelled: it returns fixed values, it does not plan.
    It refuses a missing W (rule 'W missing'), so the driver can exercise the refusal path."""
    if W_measured is None:
        raise PathRefusal('W missing', ('wrist', 'part'))
    return {'path': ('stub', path), 'planning_ticks': 300, 't_to_x0_s': 5.0 if leg == 1 else None, 't_to_stop_s': 6.0,
            't_to_stop_end_s': 6.0 + 2.5,
            'margins_mm': {'part_y+': 25.0, 'part_y-': 25.0, 'part_z-': 25.0, 'hand': 25.0}}


DEFAULT_SLOTS = dict(W_ESTIMATE_TICKS=W_ESTIMATE_TICKS, CORRECT_TICKS=CORRECT_TICKS, CORRECT_LEG2_TICKS=None)   # the defaults of the settings record; CORRECT_TICKS: correction of leg 1; None: leg 2 gets the same


def check_slots(slots):
    """The settings record of the slots: positive whole numbers of ticks, within 0.1 to 5 s. Refused by name otherwise."""
    out = {}
    for key in ('W_ESTIMATE_TICKS', 'CORRECT_TICKS', 'CORRECT_LEG2_TICKS'):
        v = (slots or {}).get(key, DEFAULT_SLOTS[key])
        v = out['CORRECT_TICKS'] if v is None and key == 'CORRECT_LEG2_TICKS' else v
        if isinstance(v, bool) or not isinstance(v, int) or not (100 <= v <= 5000):
            raise ValueError('slot %s must be an int of 100 to 5000 ticks (got %r)' % (key, v))
        out[key] = v
    extra = set(slots or {}) - set(DEFAULT_SLOTS)
    if extra:
        raise ValueError('unknown slot keys: %s' % ', '.join(sorted(extra)))
    return out


def row0_time(t_call, correct_ticks=CORRECT_SLOT_TICKS):
    """Time at which row 0 of the corrected path is commanded: the correction call (t_now, up to MAX_CORRECT_DELAY_S after the
    image) plus the correction slot. The same value is used as ready_at. The planner's drift times already include the delay;
    the drift rule still adds the delay (conservative, at most MAX_CORRECT_DELAY_S)."""
    return float(t_call) + correct_ticks / TICK_HZ


class Refused(Exception):
    pass


class RunBFlow:
    def __init__(self, plan_nominal, correct, table_from=TABLE_FROM, slots=None, drift=None, rest_ticks=None):
        self.rest_ticks = REST_WAIT_TICKS if rest_ticks is None else int(rest_ticks)      # longest time from the feet gate to the rest record
        self.slots = check_slots(slots)                 # one settings record: the wrist slot and the correction slot, in ticks
        self.w_ticks = self.slots['W_ESTIMATE_TICKS']
        self.c_ticks = {1: self.slots['CORRECT_TICKS'], 2: self.slots['CORRECT_LEG2_TICKS']}      # leg -> correction slot
        self.plan_nominal = plan_nominal
        self.correct = correct
        self.drift = drift_numbers(drift)               # a, b and body motion of the drift rule: settings of the run, no default
        self.base_shift = None
        self.posture = None                             # joints at the moment of the picture: dict(t, joints)
        self.q_stop = None
        self.correct_result = None
        self.state = 'wait_gate'
        self.reason = None
        self.wall_flags = []
        self.ready_at = None; self.stop_due = None; self.stop_image_due = None
        if table_from not in TABLE_FROMS:
            self.state = 'refused'; self.reason = 'table_from %r unknown' % (table_from,)
        elif table_from == 'corrected':
            self.state = 'refused'; self.reason = 'table_from corrected: no partial rebuild (balance table of the corrected path not available online)'
        self.retries = {'image': 0, 'correct': 0, 'image_stop': 0, 'correct_stop': 0}
        self.log = []
        self.log.append(('slots', dict(self.slots)))     # the settings record goes into the run log

    refused_by_rule = False                         # only a refusal that is marked as a named limit is one; everything else is an error of the program. The evaluation needs the difference

    def _refuse(self, reason, rule=False):
        if self.state != 'refused':                 # refused is terminal: the first reason stays
            self.state = 'refused'
            self.reason = reason
            self.refused_by_rule = rule
            self.log.append(('refused', reason))
        return False

    def _retry_or_refuse(self, key, reason):
        if self.retries[key] < RETRY_MAX:
            self.retries[key] += 1
            self.log.append(('retry', key, reason))
            return False                             # the state stays: the caller repeats the same step once
        return self._refuse('%s (after the one retry)' % reason, rule=True)

    def takeover(self, t):
        if self.state != 'wait_gate':
            return self._refuse('take-over asked in state %s' % self.state)
        self.state = 'rest'; self.t_takeover = t; self.log.append(('takeover', t)); return True

    def rest(self, t_stop, t_now, record):
        """record: accepted rest-pose record {x, y, z, yaw, attitude, sigma, t} or None. The record must be measured within
        the window [t_stop, t_stop + rest_ticks] (both in seconds)."""
        if self.state != 'rest':
            return self._refuse('rest asked in state %s' % self.state)
        window_s = self.rest_ticks / TICK_HZ
        if record is None:
            if round((t_now - t_stop) * TICK_HZ) >= self.rest_ticks:
                return self._refuse('rest pose missing: no accepted record in hand %d ticks after the stop' % self.rest_ticks, rule=True)
            return False
        rt = record.get('t') if isinstance(record, dict) else None
        if rt is None or not math.isfinite(float(rt)) or not (round(t_stop * TICK_HZ) <= round(float(rt) * TICK_HZ) <= round((t_stop + window_s) * TICK_HZ)):
            return self._refuse('rest record outside its window (measured at %s, stop %.3f s)' % (rt, t_stop))
        self.rest_record = dict(record); self.t_rest = t_now; self.state = 'plan'; self.log.append(('rest', t_now)); return True

    def plan(self, t_now, state, W0):
        if self.state != 'plan':
            return self._refuse('plan asked in state %s' % self.state)
        try:
            paths = self.plan_nominal(state, W0)
            if not isinstance(paths, dict) or not _pelvis_ok(paths.get('pelvis_pos'), paths.get('pelvis_quat')):
                return self._refuse('planner not ready: the nominal path has no valid pelvis_pos (3 finite) / pelvis_quat (4 finite, unit norm)')
        except RuleRefusal as e:    # the planner's own refusal by a rule, or a late plan
            return self._refuse('planner not ready: %s' % e, rule=is_rule(e))
        except Exception as e:
            return self._refuse('planner not ready: %s: %s' % (type(e).__name__, e))
        ticks = ticks_of(paths)
        if ticks is None:
            return self._refuse('planner not ready: no planning_ticks in the result')
        if ticks > PLAN_TICKS:
            return self._refuse('planner not ready: %s ticks of %d' % (ticks, PLAN_TICKS), rule=True)
        self.paths = paths; self.state = 'stage1'; self.log.append(('plan', t_now)); return True

    def _picture_slot(self, t_now, t_picture, label):
        """The drift is charged from the PICTURE time. Returns the picture time, or refuses by name when the time from the picture
        to the estimate is not the fixed slot (W_ESTIMATE_TICKS, in ticks). t_picture None: the old call, the slot is taken as
        fixed (t_now minus the slot)."""
        if t_picture is None:
            return float(t_now) - self.w_ticks / TICK_HZ
        try:
            d = (float(t_now) - float(t_picture)) * TICK_HZ
        except (TypeError, ValueError, OverflowError):
            return self._refuse('%s: picture time missing or not a number' % label)
        if not math.isfinite(d):
            return self._refuse('%s: picture time missing or not a finite number' % label)
        slot = int(round(d))
        if slot != self.w_ticks:
            return self._refuse('%s: picture to estimate %d ticks, the fixed slot is %d ticks' % (label, slot, self.w_ticks))
        return float(t_picture)

    def image(self, t_now, W, base_shift=None, t_picture=None, posture=None):
        """Image at the waiting point (the wrist estimate W, ready at t_now). t_picture: the time stamp of the picture the estimate
        was made from; the drift is charged from it, and the time from the picture to t_now must be the fixed slot.
        posture: dict(t, joints) of that picture, passed on to correct(); None only in tests of this module (connection and planner adapter refuse it)."""
        if self.state != 'stage1':
            return self._refuse('image asked in state %s' % self.state)
        if W is None:
            return self._retry_or_refuse('image', 'W refused at the image (no accepted wrist estimate)')
        pic = self._picture_slot(t_now, t_picture, 'image')
        if pic is True or pic is False:
            return pic
        self.correct_result = None                       # a back-out or retry must not reuse an old correction
        if not _six_finite(base_shift):
            return self._refuse('image: base_shift of this image missing or not six finite numbers')
        self.base_shift, self.posture = list(base_shift), posture      # shift and joints of THIS image (leg 1)
        self.q_stop = None                               # the stop joints belong to the correction just made
        self.W_measured = W; self.t_image = t_now; self.t_picture = pic; self.state = 'correct'; self.log.append(('image', t_now)); return True

    def nominal_leg(self, n):
        """plan_nominal returns ONE dict for both legs; leg 1 and leg 2 are both corrected from it (leg=1, leg=2). The base shift
        is applied once per call, to the pelvis pose stored in the path, so the nominal path is never the corrected one."""
        if self.paths is None:
            return None
        return self.paths

    def correct_now(self, t_now):
        if self.state != 'correct':
            return self._refuse('correction asked in state %s' % self.state)
        nom = self.nominal_leg(1)
        if nom is None:
            return self._refuse('correct: nominal path missing from plan_nominal')
        return self._correct_common(t_now, 'correct', nom, self.W_measured, self.t_image, 'entry', 'corrected')

    def set_stop_joints(self, q_now):
        """Commanded joints at the end of the corrected leg 1 (8 values, the last commanded row). Required for leg 2.
        Accepted only in the states after the entry starts; checked by name in correct_stop."""
        if self.state not in ('entry', 'stop_image', 'correct_stop'):
            return self._refuse('stop joints given in state %s (only after the entry starts)' % self.state)
        try:
            self.q_stop = [float(v) for v in q_now]      # a copy: the caller may reuse its buffer
        except (TypeError, ValueError):
            self.q_stop = q_now                          # None or a scalar: refused by name in correct_stop

    def _correct_common(self, t_now, key, path_in, W, t_img, next_state, label, leg=1, q_now=None):
        if self.base_shift is None or not _six_finite(self.base_shift):
            return self._refuse('%s: base shift missing or not six finite numbers (the measured base minus the planned stand)' % key)
        if path_in is None:
            return self._refuse('%s: no path to correct' % key)
        try:
            more = {} if self.posture is None else dict(posture=self.posture)
            t_start = row0_time(t_now, self.c_ticks[leg])                 # the real tick at which row 0 is commanded: the correction call + correction slot (same value as ready_at)
            if leg == 1:
                res = self.correct(path_in, self.base_shift, W, t_img, t_start=t_start, **more)
            else:
                res = self.correct(path_in, self.base_shift, W, t_img, leg=leg, q_now=q_now, t_start=t_start, **more)
        except PathRefusal as e:
            return self._refused_correction(leg, e.rule, 'rule broken after the correction: %s' % e)
        except Exception as e:      # any exception from the planner is a refusal by name (planner errors are deterministic)
            return self._refuse('%s: correction refused: %s: %s' % (key, type(e).__name__, e), rule=is_rule(e))
        if not isinstance(res, dict) or res.get('path') is None:
            return self._refuse('%s: result without a path' % key)
        if not isinstance(res.get('margins_mm'), dict):
            return self._refuse('%s: margins_mm is not a dict' % key)
        ticks = ticks_of(res)
        if ticks is None:
            return self._refuse('correction not ready: no planning_ticks in the result')
        try:
            ticks_f = float(ticks)
        except (TypeError, ValueError):
            return self._refuse('correction not ready: planning_ticks %r not a number' % (ticks,))
        if not math.isfinite(ticks_f) or ticks_f < 0:
            return self._refuse('correction not ready: planning_ticks %r not a wall time' % (ticks,))
        if ticks_f > self.c_ticks[leg]:
            self.wall_flags.append((key, ticks_f))       # logged only: the slot is fixed, no decision depends on wall time
        self.correct_result = dict(res)
        delay_ticks = round((float(t_now) - float(t_img)) * TICK_HZ)
        delay = delay_ticks / TICK_HZ
        if delay_ticks < 0 or delay_ticks > round(MAX_CORRECT_DELAY_S * TICK_HZ):
            return self._refuse('%s: correction asked %.3f s after the image (allowed 0 to %.2f s)' % (key, delay, MAX_CORRECT_DELAY_S))
        ok, why = self._drift_rule(res, leg, delay)
        if not ok:
            return self._refused_correction(leg, 'drift rule' if ' free distance ' in why else '', '%s: %s' % (key, why))
        setattr(self, 'corrected' if leg == 1 else 'corrected_stop', res)
        ready_at = row0_time(t_now, self.c_ticks[leg])
        self.ready_at = ready_at
        longest = res.get('picture_max_s')               # planner v18: the longest wait at the stop for which leg 1 keeps the drift rule; before: the planned standstill
        if leg == 1 and longest is not None and not (_n_finite([longest], 1) and float(longest) >= 0):
            return self._refuse('%s: picture_max_s %r is not a time' % (key, longest))
        if leg == 1 and longest is not None:            # the planner counts this wait with a and b only: the body motion shortens it
            m = res['margins_mm']; longest = self.correct_result['picture_max_s'] = wait_left(longest, m, {k: float(m[k]) - body_of(self.drift, 1, k) - lag_of(self.drift, k) for k in SIDES}, self.drift['b_mm_s'])
            if longest < 0.:
                return self._refuse('%s: no time for the picture at the stop with the body motion %s mm and the lag of the arm %s mm' % (key, self.drift['body_mm'][0], self.drift['lag_mm']), rule=True)
        self.stop_image_due = None if leg != 1 else float(t_img) + (float(res['t_to_stop_end_s']) if longest is None else
                                                                    float(res['t_to_stop_s']) + float(longest) + self.w_ticks / TICK_HZ)
        self.stop_due = float(t_img) + float(res['t_to_stop_s']) + STOP_SLACK_S     # validated by the drift rule above
        self.state = next_state
        self.log.append((label, t_now, ready_at, res.get('t_to_x0_s'), res.get('t_to_stop_s'), ticks_f, res.get('wall_ms')))   # wall_ms: log only, never a time in the plan
        return True

    def _refused_correction(self, leg, rule, reason):
        """Correction refused, at the waiting point (leg 1) or at the 0.20 m stop (leg 2): a rule that depends on the measured pose allows one new picture
        and one new correction, two pictures at each place in all (a refused estimate counts too). Everything else is final."""
        if rule in NEW_PICTURE_RULES:
            key, state = ('image', 'stage1') if leg == 1 else ('image_stop', 'stop_image')
            if self.retries[key] < RETRY_MAX:
                self.retries[key] += 1
                self.correct_result, self.state = None, state
                self.log.append(('retry', 'correct' if leg == 1 else 'correct_stop', reason))
                return False
            reason += ' (after the one new picture)'
        return self._refuse(reason, rule=bool(rule) and rule not in ERROR_RULES)      # no name: the result of the planner was not usable

    def _drift_rule(self, res, leg, delay_s=0.0):
        """Coordinator rule, counted once from t_image (leg 2: from the stop image): the time to the end of the stop is the
        whole drift time (the correction slot and the standstill are inside it). Part sides get the creep term; the hand does not."""
        mg = res.get('margins_mm') or {}
        t_end = res.get('t_to_stop_end_s')
        t_stop = res.get('t_to_stop_s')
        try:
            t_end_f = float(t_end); t_stop_f = float(t_stop)
        except (TypeError, ValueError):
            return False, 'drift rule (leg %d): stop times missing or not numbers' % leg
        if not (math.isfinite(t_end_f) and math.isfinite(t_stop_f)):
            return False, 'drift rule (leg %d): stop times not finite' % leg
        if t_stop_f < self.c_ticks[leg] / TICK_HZ - 1e-9:
            return False, 'drift rule (leg %d): stop time %.3f s shorter than the correction slot (the slot is inside the planner times)' % (leg, t_stop_f)
        hold = STOP_HOLD_S if leg == 1 else 0.0
        if t_end_f < t_stop_f + hold - 1e-9:
            return False, 'drift rule (leg %d): end of the stop %.3f s before the stop %.3f s + hold %.1f s' % (leg, t_end_f, t_stop_f, hold)
        if leg == 1:
            t_pic, t_img = getattr(self, 't_picture', None), getattr(self, 't_image', None)
        else:
            t_pic, t_img = getattr(self, 't_stop_picture', None), getattr(self, 't_stop_image', None)
        slot = self.w_ticks / TICK_HZ if (t_pic is None or t_img is None) else (float(t_img) - float(t_pic))
        t_drift = slot + float(delay_s) + t_end_f   # charged from the picture: the estimate slot once; the correction slot is inside t_end (from t_image)
        for key in MARGIN_KEYS:
            ok, why = drift_ok(t_drift, mg.get(key), key, self.drift['a_mm'], self.drift['b_mm_s'], body_of(self.drift, leg, key), lag_of(self.drift, key))
            if not ok:
                return False, 'drift rule (leg %d): %s' % (leg, why)
        self.reserve_mm = {k: float(mg[k]) - PART_OFFSET_MM - need_mm(t_drift, self.drift['a_mm'], self.drift['b_mm_s'], body_of(self.drift, leg, k), lag_of(self.drift, k)) for k in SIDES}
        return True, ''

    def moved_before_row_0(self, leg, moved_mm):
        """Body motion is allowed for from the picture to the end of the leg, so what the part has moved before row 0 is a part of it. What lies above the allowance of its side is taken off the reserve that the drift rule
        found there; the reserve must stay at 0 or above. In leg 1 it shortens the longest wait at the stop as well, because that wait uses up the smallest reserve. moved_mm: measured shift by side, positive towards it.
        Returns (values by side, '' or what is missing). The hand has no direction: its allowance is the largest of the leg."""
        body = {k: body_of(self.drift, leg, k) for k in SIDES}; over = {k: 0. if moved_mm[k] <= body[k] else float(moved_mm[k]) - body[k] for k in SIDES}      # a value that is not finite stays one
        left = {k: self.reserve_mm[k] - over[k] for k in SIDES}
        text = ['part %.2f mm towards %s, %.2f mm more than the body motion allowed for, reserve of the drift rule %.2f mm' % (moved_mm[k], w, over[k], self.reserve_mm[k]) for k, w in zip(SIDES, ('the shelf', 'the divider', 'the opposite wall')) if not left[k] >= 0.]
        longest = self.correct_result.get('picture_max_s')
        if leg == 1 and longest is not None and not text and any(over.values()):
            m = self.correct_result['margins_mm']; free = {k: float(m[k]) - body[k] - lag_of(self.drift, k) for k in SIDES}; new = wait_left(longest, free, {k: free[k] - over[k] for k in SIDES}, self.drift['b_mm_s'])
            self.stop_image_due += new - float(longest); self.correct_result['picture_max_s'] = new
            if not new >= 0.: text.append('no time is left for the picture at the stop')
        return dict(body_mm=body, reserve_mm=dict(self.reserve_mm), left_mm=left), ', '.join(text)

    def entry_done(self, t_now):
        """Entry to the 0.20 m stop finished (the stop reached). Stop image and second correction follow."""
        if self.state != 'entry':
            return self._refuse('entry done asked in state %s' % self.state)
        if t_now < self.ready_at - 1e-9:
            return self._refuse('entry done at %.3f s before the correction slot ends at %.3f s' % (t_now, self.ready_at))
        if t_now > self.stop_due + 1e-9:
            return self._refuse('stop reached at %.3f s, after the planner stop time %.3f s' % (t_now, self.stop_due), rule=True)
        self.state = 'stop_image'; self.log.append(('stop', t_now)); return True

    def image_stop(self, t_now, W, base_shift=None, t_picture=None, posture=None):
        if self.state != 'stop_image':
            return self._refuse('stop image asked in state %s' % self.state)
        if t_now > self.stop_image_due + 1e-9:
            return self._refuse('stop image at %.3f s, after the drift budget ends at %.3f s' % (t_now, self.stop_image_due), rule=True)
        if W is None:
            return self._retry_or_refuse('image_stop', 'W refused at the stop image')
        if not _six_finite(base_shift):
            return self._refuse('image_stop: base_shift of the stop image missing or not six finite numbers')
        pic = self._picture_slot(t_now, t_picture, 'image_stop')
        if pic is True or pic is False:
            return pic
        self.base_shift, self.posture = list(base_shift), posture      # shift (relative to the planned pelvis) and joints of THIS stop image (leg 2)
        self.W_stop = W; self.t_stop_image = t_now; self.t_stop_picture = pic; self.state = 'correct_stop'; self.log.append(('stop_image', t_now)); return True

    def correct_stop(self, t_now):
        if self.state != 'correct_stop':
            return self._refuse('stop correction asked in state %s' % self.state)
        nom = self.nominal_leg(2)
        if nom is None:
            return self._refuse('correct_stop: nominal path missing from plan_nominal')
        if self.q_stop is None or not (_n_finite(self.q_stop, 8) or _n_finite(self.q_stop, 9)):   # 8 (v17) or 9 (v18 with waist roll), by name
            return self._refuse('correct_stop: commanded joints at the stop (q_now, 8 finite values) missing')
        return self._correct_common(t_now, 'correct_stop', nom, self.W_stop, self.t_stop_image, 'done',
                                    'stop_corrected', leg=2, q_now=self.q_stop)

    def guard(self, t_now, alarm):
        """Guard alarm: active from the plan on, before and after the 0.20 m stop. Entry alarm: back out to the waiting
        point (one new image and one retry); a second alarm refuses (stop outside the slot, fingers not opened, run failed)."""
        if self.state == 'refused' or self.state == 'back_out':
            return self.state == 'back_out'     # a held alarm during the back-out is not a second alarm
        if not alarm:
            return False
        if self.state == 'entry' and not self.entry_alarm_used:
            self.entry_alarm_used = True
            self.state = 'back_out'
            self.log.append(('back_out', t_now))
            return True
        self._refuse('guard alarm at %.3f s in state %s' % (t_now, self.state))
        return True

    def arrived_waiting_point(self, t_now):
        """The back-out reached the waiting point: the next image is the one retry."""
        if self.state != 'back_out':
            return self._refuse('arrival asked in state %s' % self.state)
        self.state = 'stage1'; self.log.append(('arrived', t_now)); return True

    entry_alarm_used = False
