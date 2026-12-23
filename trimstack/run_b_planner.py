"""Run B planner adapter: slot_plan (plan_nominal, correct) behind the calls that run_b_flow.RunBFlow makes.

Wiring only. No live run uses it yet. The adapter is pinned to the released planner:
  slot_plan.py at commit e1a7e98 (dev/slot-plan), sha256 PINNED_SHA256 below.
The module is imported lazily (make_planner), and its file hash is checked before any call; a different file is refused by name.
This commit does not contain slot_plan.py itself (it is merged from dev/slot-plan when the coordinator releases the run).

Conversions:
  plan_nominal(state, W0) -> dict(path, planning_ticks, pelvis_pos, pelvis_quat, wall_ms); state holds q_start, posture (dict),
      pelvis_pos, pelvis_quat. The posture of the plan is kept for leg 2.
  correct(paths, base_shift, W, t_image, leg, q_now, t_start) -> dict(path, planning_ticks, t_to_x0_s, t_to_stop_s,
      t_to_stop_end_s, margins_mm, wall_ms). t_start is rounded UP to the next 10 ms tick (the planner refuses earlier times);
      float64 arrays; grasp_links as a list; leg 2 gets the q_now and the plan's posture.
The launch rule (margins and t_to_stop_end_s) stays in run_b_flow. The standstill passed to correct() is run_b_flow.STOP_HOLD_S.
No names are taken from code; without grasp_links the planner is refused by name.
"""
import hashlib
import math

import numpy as np

from . import run_b_flow as RBF

PINNED_SHA256 = '176129e07c83e201bd0c52085dadae7a946a00a4265ff268f7af96ea3d98aedd'   # slot_plan.py at e1a7e98
TICK_S = 0.01                                                                           # planner rows are on a 10 ms grid


def _load_sp():
    """Load the planner module from the bytes that are checked: find the file, read it, check its hash, then run exactly those
    bytes in a new module. A missing file or another file is refused by name (no import of unchecked code)."""
    import importlib.util
    import types
    spec = importlib.util.find_spec('trimstack.slot_plan') if __package__ else importlib.util.find_spec('slot_plan')
    if spec is None or not spec.origin:
        raise RBF.PathRefusal('planner not released', 'slot_plan.py is missing')
    with open(spec.origin, 'rb') as fh:
        data = fh.read()
    return load_checked(data, spec.origin, types)


def load_checked(data, origin, types=None):
    """Run the given bytes as a module, after check_release(data). Used by _load_sp and by the test."""
    import types as _types
    check_release(data)
    m = (types or _types).ModuleType('trimstack.slot_plan')
    m.__file__ = origin
    exec(compile(data, origin, 'exec'), m.__dict__)
    return m


def check_release(data):
    """Refuse a planner file whose sha256 is not the pinned release (bytes in, nothing else)."""
    h = hashlib.sha256(data).hexdigest()
    if h != PINNED_SHA256:
        raise RBF.PathRefusal('planner not released', 'sha256 %s is not the pinned %s' % (h[:12], PINNED_SHA256[:12]))


def ceil_tick(t):
    """Round a time UP to the next 10 ms tick (float64; a small tolerance keeps exact ticks exact)."""
    return math.ceil(float(t) / TICK_S - 1e-7) * TICK_S


def _flow_refusal(exc):
    return RBF.PathRefusal(getattr(exc, 'rule', 'planner'), getattr(exc, 'body_pair', None))


def make_planner(model, grasp_links, sp=None, correct_ticks=None):
    if not grasp_links:
        raise RBF.PathRefusal('missing input', 'grasp_links')
    SP = _load_sp() if sp is None else sp
    want = RBF.CORRECT_TICKS if correct_ticks is None else correct_ticks   # the flow's correction slot (its settings record)
    planner_slot = getattr(SP, 'CORRECT_TICKS', None)
    if planner_slot != want:      # a planner with a fixed slot refuses a different slot by name
        raise RBF.PathRefusal('planner slot differs', 'planner CORRECT_TICKS %r, flow CORRECT_TICKS %r' % (planner_slot, want))
    links = [str(n) for n in list(grasp_links)]
    try:
        geo = SP.Geometry(model, links)
    except SP.PathRefusal as exc:
        raise _flow_refusal(exc)
    kept = {}

    def plan_nominal(state, W0):
        kept['posture'] = dict(state['posture'])     # a copy: a later change by the caller does not reach leg 2
        try:
            r = SP.plan_nominal(geo, np.asarray(state['q_start'], float), state['posture'],
                                np.asarray(state['pelvis_pos'], float), np.asarray(state['pelvis_quat'], float),
                                np.asarray(W0, float))
        except SP.PathRefusal as exc:
            raise _flow_refusal(exc)
        path = r['path']
        return dict(path=path, planning_ticks=r['planning_ticks'], wall_ms=r.get('wall_ms'),
                    pelvis_pos=[float(v) for v in path['pelvis_pos']], pelvis_quat=[float(v) for v in path['pelvis_quat']])

    def correct(paths, base_shift, W, t_image, leg=1, q_now=None, t_start=None):
        if t_start is None:
            raise RBF.PathRefusal('missing input', 't_start')     # the real time of row 0 (run_b_flow.row0_time); no default
        kw = dict(leg=leg, still_s=RBF.STOP_HOLD_S, t_start=ceil_tick(t_start))
        if leg == 2:
            kw['q_now'] = np.asarray(q_now, float)
            kw['posture'] = kept.get('posture')
        try:
            r = SP.correct(paths['path'], np.asarray(base_shift, float), np.asarray(W, float), float(t_image), **kw)
        except SP.PathRefusal as exc:
            raise _flow_refusal(exc)
        return dict(path=r['path'], planning_ticks=r['planning_ticks'], t_to_x0_s=r['t_to_x0_s'],
                    t_to_stop_s=r['t_to_stop_s'], t_to_stop_end_s=r['t_to_stop_end_s'], margins_mm=dict(r['margins_mm']),
                    wall_ms=r.get('wall_ms'))

    return plan_nominal, correct
