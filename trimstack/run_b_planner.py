"""Run B planner adapter: slot_plan v18 (plan_nominal, correct) behind the calls that run_b_flow.RunBFlow makes. Wiring only.

Pinned to three planner files (PINNED: names and sha256, branch dev/slot-plan-v18). They are read once, checked, and exactly the checked bytes are run;
another file is refused by name. The library entry of the stand (entry file, also given with its sha256) replaces the search over arm postures.

Two clocks. The planner counts from the PICTURE (t_image there) and wants row 0 row0_s later: estimate slot + correction slot. The flow counts from the end of
the estimate (t_image here) and adds the estimate slot itself in its drift rule. So the picture time goes in and the estimate slot is taken off all
times that come back: the drift is counted once, from the picture.

Joints. The planner has nine columns (its COMMAND: right arm, waist yaw, waist roll), the driver moves the first eight. Waist roll stays with the hold law of the
carry; the planner gets its measured angle: at the plan from the posture, for leg 2 from the encoders at the second picture (ninth value of q_now). A path in which waist roll moves is refused by name: it is not wired. The entry of stand 25 has no lean.

  plan_nominal(state, W0) -> dict(path, planning_ticks, pelvis_pos, pelvis_quat, wall_ms); state: q_start (8), posture (dict), pelvis_pos, pelvis_quat
  correct(paths, base_shift, W, t_image, leg, q_now, t_start) -> dict(path, planning_ticks, t_to_x0_s, t_to_stop_s, t_to_stop_end_s, margins_mm, picture_max_s,
      wall_ms). t_start is rounded UP to the next 10 ms tick. Leg 2 gets q_now and the posture of the plan.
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


def load_entry(sp, path, sha256):
    """Library entry of the stand from its file, read once, hash checked."""
    data = Path(path).read_bytes()
    have = hashlib.sha256(data).hexdigest()
    if not sha256 or have != sha256:
        raise RBF.PathRefusal('library entry', 'sha256 %s is not the given %s' % (have[:16], (sha256 or 'none')[:16]))
    with np.load(io.BytesIO(data), allow_pickle=False) as z:
        entry = sp.slot_library.load({k: z[k] for k in z.files})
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


def _no_lean(path, lean):
    rows = np.asarray(path['lean_rows'], float)
    if len(rows) != len(path['q']) or not np.all(np.abs(rows - lean) <= LEAN_TOL_RAD):       # not a number is a refusal too
        raise RBF.PathRefusal('waist roll not wired', 'the path moves waist roll by up to %.4f rad' % float(np.max(np.abs(rows - lean))))


def make_planner(model, grasp_links, sp=None, slots=None, entry=None, still_s=RBF.END_STILL_S):
    """plan_nominal and correct for the flow. slots: settings record of the run (run_b_connection.RUN_SLOTS); entry: load_entry()."""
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
    kept = {}

    def plan_nominal(state, W0):
        posture = kept['posture'] = dict(state['posture'])     # a copy: a later change by the caller does not reach leg 2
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
        return dict(path=path, planning_ticks=r['planning_ticks'], wall_ms=r.get('wall_ms'),
                    pelvis_pos=[float(v) for v in path['pelvis_pos']], pelvis_quat=[float(v) for v in path['pelvis_quat']])

    def correct(paths, base_shift, W, t_image, leg=1, q_now=None, t_start=None):
        if t_start is None:
            raise RBF.PathRefusal('missing input', 't_start')     # the real time of row 0 (run_b_flow.row0_time); no default
        posture = kept.get('posture')
        if posture is None:
            raise RBF.PathRefusal('missing input', 'plan_nominal() was not called')
        # row0_s and slot_s are those of the SECOND picture for both legs: with them the planner calculates the standstill at the 0.20 m stop and the longest wait there.
        # The time of leg 1 itself comes from t_start; the planner takes any t_start from row0_s on, so a t_start before the end of the slot of leg 1 is refused here.
        if float(t_start) - float(t_image) < slot_s[leg] - 1e-6:
            raise RBF.PathRefusal('missing input', 't_start: %.3f s after the estimate, the slot of leg %d is %.3f s' % (float(t_start) - float(t_image), leg, slot_s[leg]))
        kw, lean = dict(leg=leg, t_start=ceil_tick(t_start), row0_s=row0_s[2], slot_s=slot_s[2], release_rule=None), posture[LEAN]
        if leg == 2:
            kw.update(q_now=_joints(q_now, 9), posture=posture)
            lean = kw['q_now'][8]
        try:
            r = SP.correct(paths['path'], np.asarray(base_shift, float), np.asarray(W, float), float(t_image) - est_s, **kw)      # time of the picture
        except SP.PathRefusal as exc:
            raise _flow_refusal(exc)
        _no_lean(r['path'], lean)
        since = lambda v: None if v is None else float(v) - est_s                                    # back to the clock of the flow
        return dict(path=r['path'], planning_ticks=int(round(1e3 * slot_s[leg])), t_to_x0_s=since(r['t_to_x0_s']), t_to_stop_s=since(r['t_to_stop_s']),
                    t_to_stop_end_s=since(r['t_to_stop_end_s']), margins_mm=dict(r['margins_mm']), picture_max_s=r.get('picture_max_s'), wall_ms=r.get('wall_ms'))

    return plan_nominal, correct
