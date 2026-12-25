"""Run B planner adapter: slot_plan v18 (plan_nominal, correct) behind the calls that run_b_flow.RunBFlow makes. Wiring only.

Pinned to three planner files (PINNED: names and sha256, branch dev/slot-plan-v18). They are read once, checked, and exactly the checked bytes are run;
another file is refused by name. The library entry of the stand (entry file, also given with its sha256) replaces the search over arm postures.

Two clocks. The planner counts from the PICTURE (t_image there) and wants row 0 row0_s later: estimate slot + correction slot. The flow counts from the end of
the estimate (t_image here) and adds the estimate slot itself in its drift rule. So the picture time goes in and the estimate slot is taken off all
times that come back: the drift is counted once, from the picture.

Joints. The planner has nine columns (its COMMAND: right arm, waist yaw, waist roll), the driver moves the first eight. Waist roll stays with the hold law of the
carry; the planner gets its measured angle: at the plan from the posture, for leg 2 from the encoders at the second picture (ninth value of q_now). A path in which waist roll moves is refused by name: it is not wired. The entry of stand 25 has no lean.

All other joints (legs, waist pitch and roll, left arm, fingers) are measured again for EVERY call: at the plan in state['posture'], for each correction in posture = dict(t, joints) of the
picture. No angle of the plan is kept, with one exception: the outline of the hand for the CHOICE of the goal comes from the fingers of the plan; every distance is measured with those of the picture. Up to run r2 the corrections took the posture of the plan: waist pitch, held by a spring without a gravity share, had moved by 8.2 mrad when
the arm reached forward, and the planner saw 18.4 mm between part and shelf where there were 13.0. A posture from before the picture is refused by name ('old posture').

  plan_nominal(state, W0) -> dict(path, planning_ticks, pelvis_pos, pelvis_quat, wall_ms); state: q_start (8), posture (dict), pelvis_pos, pelvis_quat
  correct(paths, base_shift, W, t_image, leg, q_now, t_start, posture) -> dict(path, planning_ticks, t_to_x0_s, t_to_stop_s, t_to_stop_end_s, margins_mm, picture_max_s,
      wall_ms). t_start is rounded UP to the next 10 ms tick. path['posture'], path['lean_rows'], path['pelvis_pos'] and path['pelvis_quat'] of the result are those that were used.
The launch rule (margins and t_to_stop_end_s) stays in run_b_flow. No release is planned: the first live runs end END_STILL_S after full depth.
"""
import hashlib
import io
import math
import sys
import types
from pathlib import Path

import numpy as np

from . import run_b_flow as RBF

PINNED = (('slot_release', 'aa250638230dbe4b5988a08df23bdb2931313cc189e732244ad16b0f01357939'),      # in the order in which they need each other
          ('slot_plan', '9b579f55f94295418ea46871721912430099fca315b1b92f91875bc2b16b5ec4'),
          ('slot_library', 'deb687dccba1ca0062a56820411dd72a6fd946a34ec27808e8ef4deb0596fc04'))
PINNED_SHA256 = PINNED[1][1]
TICK_S = 0.01                   # planner rows are on a 10 ms grid
PICTURE_S = 1.5                 # longest wait from the 0.20 m stop to the second picture that the path of leg 1 is planned for (the driver asks at 1.49 s at the latest)
LEAN = 'waist_roll_joint'
LEAN_TOL_RAD = 1e-6


def _load_sp(folder=None):
    """The planner module, run from the bytes that were checked; .slot_library is the module of the library. A missing or different file is refused by name."""
    folder = Path(folder or Path(__file__).parent)
    data = {}
    for name, sha in PINNED:                                  # all files are checked before the first one runs
        f = folder / (name + '.py')
        if not f.is_file():
            raise RBF.PathRefusal('planner not released', '%s.py is missing' % name)
        data[name] = f.read_bytes()
        check_release(name, data[name])
    return run_checked(data, folder)


def check_release(name, data):
    """Refuse a planner file whose sha256 is not the pinned one."""
    have, want = hashlib.sha256(data).hexdigest(), dict(PINNED)[name]
    if have != want:
        raise RBF.PathRefusal('planner not released', '%s.py: sha256 %s is not the pinned %s' % (name, have[:12], want[:12]))


def run_checked(data, folder):
    """Run the given bytes as the modules of this package, so that their imports of each other find these and no file."""
    package, made = __package__ or 'trimstack', {}
    before = {n: sys.modules.get('%s.%s' % (package, n)) for n, _ in PINNED}
    parent = sys.modules[package]
    attr = {n: getattr(parent, n, None) for n, _ in PINNED}
    try:
        for name, _ in PINNED:
            full = '%s.%s' % (package, name)
            m = types.ModuleType(full)
            m.__file__, m.__package__ = str(folder / (name + '.py')), package
            sys.modules[full] = made[name] = m
            setattr(parent, name, m)
            exec(compile(data[name], m.__file__, 'exec'), m.__dict__)
    finally:                                                  # nothing outside this loader sees another module than before
        for name, _ in PINNED:
            full = '%s.%s' % (package, name)
            if before[name] is None:
                sys.modules.pop(full, None)
            else:
                sys.modules[full] = before[name]
            if attr[name] is None:
                if hasattr(parent, name):
                    delattr(parent, name)
            else:
                setattr(parent, name, attr[name])
    sp = made['slot_plan']
    sp.slot_library = made['slot_library']
    return sp


def times_of_the_entry(z, slots):
    """The times that the entry was planned with, against those of the run; '' or what differs. Entry files up to f1 have no slot_leg2_s: they were planned with one time for both legs. They may lack still_s, too."""
    est, legs = slots['W_ESTIMATE_TICKS'] / RBF.TICK_HZ, [slots[k] / RBF.TICK_HZ for k in ('CORRECT_TICKS', 'CORRECT_LEG2_TICKS')]
    have = {k: float(z[k]) for k in ('row0_s', 'picture_s', 'still_s', 'slot_leg2_s') if k in z}; old = 'slot_leg2_s' not in have
    if old and 'row0_s' in have:
        have['slot_leg2_s'] = have['row0_s'] - est
    want = dict(row0_s=est + legs[0], slot_leg2_s=legs[1], picture_s=PICTURE_S, still_s=RBF.END_STILL_S)
    bad = [k for k in want if (k in have or not (old and k == 'still_s')) and not abs(have.get(k, float('nan')) - want[k]) < 1e-6]
    return ', '.join('%s: file %s, run %.3f s' % (k, 'does not name it' if k not in have else '%.3f s%s' % (have[k], ' (one time for both legs)' if old and k == 'slot_leg2_s' else ''), want[k]) for k in bad)


def load_entry(sp, path, sha256, slots):
    """Library entry of the stand from its file, read once, hash checked. slots: settings record of the run; an entry that was planned with other times is refused."""
    data = Path(path).read_bytes()
    have = hashlib.sha256(data).hexdigest()
    if not sha256 or have != sha256:
        raise RBF.PathRefusal('library entry', 'sha256 %s is not the given %s' % (have[:16], (sha256 or 'none')[:16]))
    with np.load(io.BytesIO(data), allow_pickle=False) as z:
        z = {k: z[k] for k in z.files}
    other = times_of_the_entry(z, RBF.check_slots(slots))
    if other:
        raise RBF.PathRefusal('library entry', 'planned with other times: %s' % other)
    entry = sp.slot_library.load(z)
    if entry['lean'] != 0.0:
        raise RBF.PathRefusal('waist roll not wired', 'lean %.3f rad in the library entry' % entry['lean'])
    return entry


def ceil_tick(t):
    """Round a time UP to the next 10 ms tick (float64; a small tolerance keeps exact ticks exact)."""
    return math.ceil(float(t) / TICK_S - 1e-7) * TICK_S


def _flow_refusal(exc):
    """The refusal of the planner with everything it says: bodies, measured value, limit, row."""
    more = ['%s %s' % (k, ('%.2f' % v) if isinstance(v, float) else v) for k, v in ((k, getattr(exc, k, None)) for k in ('value', 'limit', 'row', 'detail')) if v not in (None, '')]
    pair = getattr(exc, 'body_pair', None)
    return RBF.PathRefusal(getattr(exc, 'rule', 'planner'), ', '.join([str(pair)] + more) if more else pair)


def _joints(q, n):
    q = np.asarray(q, float)
    if q.shape != (n,) or not np.all(np.isfinite(q)):
        raise RBF.PathRefusal('missing input', 'joints: %d finite values expected, got shape %s' % (n, q.shape))
    return q


def _posture_of_picture(posture, names, t_picture):
    """The joints that were measured at the picture, complete and not older than it."""
    try:
        t, joints = float(posture['t']), {str(k): float(v) for k, v in posture['joints'].items()}
    except (TypeError, ValueError, KeyError, AttributeError):
        raise RBF.PathRefusal('missing input', 'posture: dict(t, joints) of the picture expected') from None
    if not t >= t_picture - 0.5 / RBF.TICK_HZ:            # nan is refused too
        raise RBF.PathRefusal('old posture', 'joints of %.3f s for the picture of %.3f s' % (t, t_picture))
    if set(joints) != set(names) or not np.all(np.isfinite(list(joints.values()))):
        raise RBF.PathRefusal('missing input', 'posture: %d finite joints with the names of the plan expected (not in both: %s)' % (len(names), ', '.join(sorted(set(joints) ^ set(names))[:5]) or 'none'))
    return joints


def _no_lean(path, lean):
    rows = np.asarray(path['lean_rows'], float)
    if len(rows) != len(path['q']) or not np.all(np.abs(rows - lean) <= LEAN_TOL_RAD):       # not a number is a refusal too
        raise RBF.PathRefusal('waist roll not wired', 'the path moves waist roll by up to %.4f rad' % float(np.max(np.abs(rows - lean))))


def set_goal_choice(SP, taken_mm=None, lift_mm=0.):
    """How the planner chooses the goal of a leg, set in the module that was loaded for this run (the pinned file is not touched). Its own rule takes the goal with the largest smallest reserve, but it does not know
    the motion of the body and the lag of the arm. taken_mm (run_b_flow.SIDES, for each leg): the sum of both; the rule sees the slot narrower by it, on each side by its own; the drift rule of the flow subtracts the same afterwards.
    The hand is chosen with the numbers of the sides too, while the flow takes the largest of the leg for it: the flow stays the judge. lift_mm: the goal of the 0.20 m stop this much higher than the
    choice (rule_margin_mm and table of the goal are those before the lift); it can go beyond the 15 mm within which the planner itself lifts. All distance rules of the planner and of the flow follow
    unchanged. taken_mm None and lift 0: the function of the planner itself."""
    if taken_mm is None and not lift_mm:
        if hasattr(SP, 'choose'):
            SP.choose = getattr(SP.choose, 'released', SP.choose)
        return
    if not {'choose', 'STOP_FRONT', 'END_FRONT'} <= set(vars(SP)):
        raise RBF.PathRefusal('planner not released', 'no choose, STOP_FRONT and END_FRONT in the planner')
    plain = getattr(SP.choose, 'released', SP.choose)          # never on top of an earlier setting
    taken = ((0.,) * 3,) * 2 if taken_mm is None else taken_mm

    def choose(T_now, W, part_thin, hand_thin, slot, x0, x1, clock, **kw):
        if x1 not in (SP.STOP_FRONT, SP.END_FRONT):
            raise RBF.PathRefusal('planner not released', 'goal choice to the front depth %r m' % (x1,))
        leg = 1 if x1 == SP.STOP_FRONT else 2
        shelf, divider, wall = (1e-3 * v for v in taken[leg - 1])
        near = {k: (np.array(low, float), np.array(high, float)) for k, (low, high) in slot.items()}
        near['target_row1_shelf'][1][2] += shelf; near['target_divider_D01'][1][1] += divider; near['target_cheek0_1'][0][1] -= wall
        goal = plain(T_now, W, part_thin, hand_thin, near, x0, x1, clock, **kw)
        if leg == 1 and lift_mm:
            goal.update(z=goal['z'] + 1e-3 * lift_mm, height_mm=goal['height_mm'] + lift_mm, lift_mm=float(lift_mm))
        return goal
    choose.released = plain
    SP.choose = choose


def make_planner(model, grasp_links, sp=None, slots=None, entry=None, still_s=RBF.END_STILL_S, drift=None, goal=None):
    """plan_nominal and correct for the flow. slots: settings record of the run (run_b_connection.RUN_SLOTS); entry: load_entry().
    goal: dict(body, lift_mm) of run_b_live.goal_rules: body True: body motion and lag of the arm of drift count in the choice of the goal too; None: the planner as it is."""
    if not grasp_links:
        raise RBF.PathRefusal('missing input', 'grasp_links')
    if entry is None:
        raise RBF.PathRefusal('missing input', 'library entry (without it the planner searches longer than its slot)')
    SP = _load_sp() if sp is None else sp
    slots = RBF.check_slots(slots)
    est_s, slot_s = slots['W_ESTIMATE_TICKS'] / RBF.TICK_HZ, {1: slots['CORRECT_TICKS'] / RBF.TICK_HZ, 2: slots['CORRECT_LEG2_TICKS'] / RBF.TICK_HZ}
    if slot_s[2] > slot_s[1]:
        raise RBF.PathRefusal('missing input', 'slots: the correction of leg 2 may not have more time than that of leg 1 (the nominal path is planned with the longer one)')
    row0_s = {leg: est_s + v for leg, v in slot_s.items()}
    try:
        geo = SP.Geometry(model, [str(n) for n in list(grasp_links)])
    except SP.PathRefusal as exc:
        raise _flow_refusal(exc)
    drift = RBF.drift_numbers(drift)                           # the same numbers in planner and rule: the planner has its own two constants for the choice of the goal and the longest wait at the stop.
    if not {'DRIFT', 'MEAS_ERR'} <= set(vars(SP)):             # They are set in the module that was loaded for this run; the pinned file is not touched.
        raise RBF.PathRefusal('planner not released', 'no DRIFT and MEAS_ERR in the planner')
    SP.DRIFT, SP.MEAS_ERR = drift['b_mm_s'], drift['a_mm']
    goal = goal or dict(body=False, lift_mm=0.)
    set_goal_choice(SP, [RBF.side_motion(drift, leg) for leg in (1, 2)] if goal['body'] else None, goal['lift_mm'])
    kept = {}

    def plan_nominal(state, W0):
        posture = dict(state['posture'])
        if LEAN not in posture:
            raise RBF.PathRefusal('missing input', 'posture ' + LEAN)
        q_start = np.r_[_joints(state['q_start'], 8), float(posture[LEAN])]
        try:
            r = SP.plan_nominal(geo, q_start, posture, np.asarray(state['pelvis_pos'], float), np.asarray(state['pelvis_quat'], float),
                                np.asarray(W0, float), row0_s=row0_s[1], slot_s=slot_s[1], picture_s=PICTURE_S, still_s=still_s, release_rule=None, entry=entry)
        except SP.PathRefusal as exc:
            raise _flow_refusal(exc)
        path = r['path']
        _no_lean(path, posture[LEAN])
        kept['names'] = frozenset(posture)                     # the names only: the angles are measured again at each picture
        return dict(path=path, planning_ticks=r['planning_ticks'], wall_ms=r.get('wall_ms'),
                    pelvis_pos=[float(v) for v in path['pelvis_pos']], pelvis_quat=[float(v) for v in path['pelvis_quat']])

    def correct(paths, base_shift, W, t_image, leg=1, q_now=None, t_start=None, posture=None):
        if t_start is None:
            raise RBF.PathRefusal('missing input', 't_start')     # the real time of row 0 (run_b_flow.row0_time); no default
        if 'names' not in kept:
            raise RBF.PathRefusal('missing input', 'plan_nominal() was not called')
        posture = _posture_of_picture(posture, kept['names'], float(t_image) - est_s)
        # row0_s and slot_s are those of the SECOND picture for both legs: with them the planner calculates the standstill at the 0.20 m stop and the longest wait there.
        # The time of leg 1 itself comes from t_start; the planner takes any t_start from row0_s on, so a t_start before the end of the slot of leg 1 is refused here.
        if float(t_start) - float(t_image) < slot_s[leg] - 1e-6:
            raise RBF.PathRefusal('missing input', 't_start: %.3f s after the estimate, the slot of leg %d is %.3f s' % (float(t_start) - float(t_image), leg, slot_s[leg]))
        kw, lean = dict(leg=leg, t_start=ceil_tick(t_start), row0_s=row0_s[2], slot_s=slot_s[2], release_rule=None, posture=posture), posture[LEAN]
        if leg == 2:
            kw.update(q_now=_joints(q_now, 9))
            if abs(kw['q_now'][8] - lean) > LEAN_TOL_RAD:      # both come from the encoders of the picture
                raise RBF.PathRefusal('old posture', 'waist roll %.6f rad in q_now, %.6f rad in the posture of the picture' % (kw['q_now'][8], lean))
        try:
            r = SP.correct(paths['path'], np.asarray(base_shift, float), np.asarray(W, float), float(t_image) - est_s, **kw)      # time of the picture
        except SP.PathRefusal as exc:
            raise _flow_refusal(exc)
        _no_lean(r['path'], lean)
        since = lambda v: None if v is None else float(v) - est_s                                    # back to the clock of the flow
        return dict(path=r['path'], planning_ticks=int(round(1e3 * slot_s[leg])), t_to_x0_s=since(r['t_to_x0_s']), t_to_stop_s=since(r['t_to_stop_s']),
                    t_to_stop_end_s=since(r['t_to_stop_end_s']), margins_mm=dict(r['margins_mm']), picture_max_s=r.get('picture_max_s'), wall_ms=r.get('wall_ms'))

    return plan_nominal, correct
