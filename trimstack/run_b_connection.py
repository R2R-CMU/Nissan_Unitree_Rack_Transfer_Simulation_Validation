"""Run B connection: the live sequence rest -> plan -> stage 1 -> picture -> correction -> entry (leg 1) -> stop picture ->
correction (leg 2) or refusal by name, driven by explicit calls. The live caller is run_b_live.RunBLive.

Rules enforced here (the live caller cannot bypass them):
  - the connection is built only when run_b_flow.FLAG is set (TRIM_RUN_B=1); otherwise make_connection refuses,
  - every picture (leg 1 and leg 2) must carry its picture time stamp; a missing one is refused by name here,
    before the flow is called (the flow alone would take t_picture=None as correct),
  - every picture must carry the joints of its own moment (posture: dict(t, joints), the time equal to the picture's to half a tick): the planner
    calculates with them. A missing one and one of another moment are refused by name here, before the flow is called, and an older one again in the planner adapter,
  - the flow's own refusals end the run in state 'refused' with the first reason (leg 2 refused by its rule name).
The first registered flow run stops after leg 1 (state 'stop_image'); leg 2 is then 'done' or 'refused' by name.
"""
from . import run_b_flow as RBF


RUN_SLOTS = dict(W_ESTIMATE_TICKS=1000, CORRECT_TICKS=1000, CORRECT_LEG2_TICKS=1000)    # the slots up to f1, 1.0 s each; the part pose keeps its 1.0 s, those of the corrections are a setting of the run (run_b_live.slot_rule). Rule (coordinator 2026-12-23): the larger of 1.3 x the 95 % value and 1.05 x the largest of the calculations that run at the same simulated time, up to the next 0.5 s
                                                                  # pictures; written into the registration


def make_connection(plan_nominal, correct, flag=None, slots=None, drift=None, rest_ticks=None):
    """drift: numbers of the drift rule, see run_b_flow.drift_numbers; missing values and zero are refused there. rest_ticks: time limit of the rest record, None: that of the flow."""
    on = RBF.FLAG if flag is None else flag
    if not on:
        raise RuntimeError('run B connection refused: flag off (TRIM_RUN_B is not 1)')
    return RunBConnection(RBF.RunBFlow(plan_nominal, correct, slots=dict(RUN_SLOTS, **(slots or {})), drift=drift, rest_ticks=rest_ticks))   # partial record: the rest from RUN_SLOTS


class RunBConnection:
    def __init__(self, flow):
        self.flow = flow

    @property
    def state(self):
        return self.flow.state

    @property
    def reason(self):
        return getattr(self.flow, 'reason', None)

    def _no_picture(self, label):
        self.flow._refuse('%s: picture time stamp missing (live caller must give t_picture)' % label)
        return False

    def _posture_ok(self, label, posture, t_picture):
        try:
            off, n = float(posture['t']) - float(t_picture), len(posture['joints'])
        except (TypeError, ValueError, KeyError):
            off = n = None
        if not n:
            self.flow._refuse('%s: joints of the picture missing (live caller must give posture: t, joints)' % label)
        elif not abs(off) <= 0.5 / RBF.TICK_HZ:                    # nan is refused too
            self.flow._refuse('%s: old posture: its joints are of %.3f s, the picture is of %.3f s' % (label, float(posture['t']), float(t_picture)))
        else:
            return True
        return False

    def refuse(self, reason, rule=False):
        """A refusal by name that comes from the live driver (late result, sensor, leg law, time limit); the first reason stays. rule: a named limit, otherwise an error."""
        return self.flow._refuse(reason, rule)

    def takeover(self, t):
        return self.flow.takeover(t)

    def rest(self, t_stop, t_now, record):
        return self.flow.rest(t_stop, t_now, record)

    def plan(self, t_now, state, W0):
        return self.flow.plan(t_now, state, W0)

    def picture(self, t_now, W, base_shift, t_picture, posture=None):
        if t_picture is None:
            return self._no_picture('image')
        if W is not None and not self._posture_ok('image', posture, t_picture):      # W None: no correction follows
            return False
        return self.flow.image(t_now, W, base_shift, t_picture=t_picture, posture=posture)

    def correct(self, t_now):
        return self.flow.correct_now(t_now)

    def entry_done(self, t_now, q_stop):
        """The stop reached at t_now with the joints q_stop (the stop joints are taken from the continuation)."""
        self.flow.set_stop_joints(q_stop)
        if self.flow.state == 'refused':
            return False
        return self.flow.entry_done(t_now)

    def picture_stop(self, t_now, W, base_shift, t_picture, posture=None):
        if t_picture is None:
            return self._no_picture('image_stop')
        if W is not None and not self._posture_ok('image_stop', posture, t_picture):
            return False
        return self.flow.image_stop(t_now, W, base_shift, t_picture=t_picture, posture=posture)

    def correct_stop(self, t_now):
        return self.flow.correct_stop(t_now)

    def guard(self, t_now, alarm):
        return self.flow.guard(t_now, alarm)

    def arrived_waiting_point(self, t_now):
        """The back-out reached the waiting point: the one retry image may follow."""
        return self.flow.arrived_waiting_point(t_now)
