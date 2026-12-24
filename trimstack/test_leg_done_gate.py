"""leg_done_gate (carry.py): the feet-gate trigger after the transit legs, including trim bursts and continuations.

Cases: plain end of lat_hold; running burst; burst accepted; floor stop, burst, accept, rest of the leg, stand;
range_trim k=0 without motion; range_trim with one and with two bursts; failed burst; stage failed; flags off equal to
the old rule on every prefix of the flags-off leg sequence (stage not done; see the done-stage note in the test).
Run: python -B -m trimstack.test_leg_done_gate
"""
import unittest

from .carry import leg_done_gate

LH = dict(kind='lat_hold', ok=True)
STAND = ('stand', 30.)


def old_rule(results, plan, act, stage):
    res = results
    return (bool(res) and res[-1].get('kind') == 'lat_hold' and bool(res[-1].get('ok'))
            and not any(a[0] == 'lat_hold' for a in plan) and stage != 'failed'
            and act is not None and act[0] == 'stand')


class SignalWithoutRunB(unittest.TestCase):
    def test_signal_that_goes_away_changes_nothing(self):
        """Only run B takes the end of the walk back. Any other mode keeps the first end of the last leg, as before."""
        import os
        if not os.environ.get('TRIM_ROOT'):
            self.skipTest('TRIM_ROOT unset')
        import numpy as np
        from . import insert_cont as IC
        from .test_run_b_live import FF, KD, KP, LIM, MODEL, StubBal
        for insert in (None, dict(module=None, arm_delay_s=2., cap_s=60., seated_hold_s=3., state_mode='own')):
            c = IC.Continuation(None, MODEL, np.zeros(12, int), lambda t, j, q: StubBal(np.full(12, 2.)), (KP, KD), LIM, np.full(12, 200.), IC.feet_fn(MODEL), log=lambda *a: None, hold_s=1., insert=insert)
            z, q = np.zeros(43), np.array([1., 0., 0., 0.])
            for k, done in enumerate((False, True, True, False, False)):
                c.update(k * 1e-3, z, z, np.zeros(3), q, done, np.full(12, 1.5), FF)
            self.assertEqual(c.t_leg, .001)


class LegDoneGate(unittest.TestCase):
    def test_plain_end_of_lat_hold(self):
        self.assertTrue(leg_done_gate([LH], [STAND], ('stand', 0.), 'nav'))

    def test_running_burst_is_not_done(self):
        res = [LH, dict(kind='range_move', ok=True)]
        self.assertFalse(leg_done_gate(res, [STAND], ('walk_hold',), 'nav'))

    def test_burst_accepted_then_trailing_stand(self):
        res = [LH, dict(kind='range_move', ok=True), dict(kind='range_check', ok=True)]
        self.assertTrue(leg_done_gate(res, [STAND], ('stand', 0.), 'nav'))

    def test_floor_stop_burst_accept_rest_of_leg_then_stand(self):
        # the rest of the leg is a new lat_hold after the accepted burst: not done until it ends
        res = [dict(kind='lat_hold', ok=False), dict(kind='range_move', ok=True), dict(kind='range_check', ok=True)]
        self.assertFalse(leg_done_gate(res, [('lat_hold', -0.4, 3., 0.09, 0.34), STAND], ('stand', 0.), 'nav'))
        res += [dict(kind='lat_hold', ok=True)]
        self.assertTrue(leg_done_gate(res, [STAND], ('stand', 0.), 'nav'))

    def test_range_trim_k0_without_motion(self):
        res = [LH, dict(kind='range_trim', ok=True, reason='none')]
        self.assertTrue(leg_done_gate(res, [STAND], ('stand', 0.), 'nav'))

    def test_range_trim_with_one_burst(self):
        res = [LH, dict(kind='range_trim', ok=True, reason='move'), dict(kind='range_move', ok=True),
               dict(kind='range_trim', ok=True, reason='accept')]
        self.assertTrue(leg_done_gate(res, [STAND], ('stand', 0.), 'nav'))
        self.assertFalse(leg_done_gate(res[:3], [('range_trim', 2), STAND], ('stand', 0.), 'nav'))

    def test_range_trim_with_two_bursts(self):
        res = [LH, dict(kind='range_move', ok=True), dict(kind='range_trim', ok=True, reason='move'),
               dict(kind='range_move', ok=True), dict(kind='range_trim', ok=True, reason='accept')]
        self.assertTrue(leg_done_gate(res, [STAND], ('stand', 0.), 'nav'))

    def test_failed_burst_does_not_open_the_gate(self):
        res = [LH, dict(kind='range_move', ok=False)]
        self.assertFalse(leg_done_gate(res, [STAND], ('stand', 0.), 'nav'))
        self.assertFalse(leg_done_gate(res, [], ('stand', 0.), 'nav'))

    def test_stage_failed_never_opens(self):
        self.assertFalse(leg_done_gate([LH], [STAND], ('stand', 0.), 'failed'))

    def test_flags_off_equals_old_rule_on_every_prefix(self):
        # flags-off leg sequence: stand 2 s, lat_hold, stand 2 s, lat_hold, stand 30 s; every prefix of results and
        # every action state is compared with the old expression (stage not done: see the note below)
        events = [dict(kind='lat_hold', ok=True), None]
        plan_tail = [('lat_hold', -0.4, 12., 0.09, 0.34), ('stand', 2.), ('stand', 30.)]
        for n_done in range(0, 3):
            results = []
            for k in range(n_done):
                results.append(dict(kind='lat_hold', ok=True))
            for stage_act in ((('stand', 0.), 'nav'), (('walk_hold',), 'nav'), (('stand', 0.), 'failed')):
                for plan in (plan_tail, [STAND], []):
                    act, stage = stage_act
                    self.assertEqual(leg_done_gate(results, plan, act, stage), old_rule(results, plan, act, stage),
                                     (results, plan, act, stage))

    def test_note_done_stage_differs_from_old_rule(self):
        # documented difference, coordinator decision: the stage done with the action not a stand opens the gate here
        self.assertTrue(leg_done_gate([LH], [], ('instant',), 'done'))
        self.assertFalse(old_rule([LH], [], ('instant',), 'done'))


# Recorded walks: kind and end time (s) of every leg, from the leg record of the run. The plan steps are those of navigation.py: the walk ends
# -> rest and trim check go in front of the plan in the same tick; the check says 'move' -> trim step, settling, next check in the same tick.
TWO_LEGS = [('lat_hold', 29.34), ('range_trim', 30.34)]                                                 # seed 25, dry run A
FOUR_LEGS = [('lat_hold', 28.74), ('range_trim', 29.74), ('range_move', 32.58), ('range_trim', 34.08)]     # seed 31, v14


def walk_ticks(legs, until=1.0, dt=.02):
    """(t, results, plan, act) at every navigation tick from 0.5 s before the end of the first leg to `until` s after the last one."""
    results, plan, act, todo = [], [STAND], ('walk_hold',), list(legs)
    for k in range(int(round((legs[-1][1] + until - legs[0][1] + .5) / dt)) + 1):
        t = legs[0][1] - .5 + k * dt
        if todo and t >= todo[0][1] - 1e-6:                              # a leg ends, or a check decides
            kind = todo.pop(0)[0]
            results.append(dict(kind=kind, ok=True))
            if kind == 'lat_hold':
                plan[:0] = [('stand', 1.), ('range_trim', 0)]; act = None
            elif kind == 'range_move':
                act = None                                               # the settling stand and the next check are in the plan already
            else:
                plan.pop(0)                                              # the check itself
                plan[:0] = [('trim_move', 1., 1., 0.), ('stand', .5), ('range_trim', 1)] if todo else []
                act = ('instant',)
        elif act is None or act[0] == 'instant':                         # the next item starts
            act = ('walk_hold',) if plan[0][0] == 'trim_move' else ('stand', t)
            plan.pop(0)
        yield round(t, 3), list(results), list(plan), act


class LastLeg(unittest.TestCase):
    """The first wrist picture of run B follows this gate (+ 0.2 s with both feet flat): it must wait for the LAST leg."""
    def test_opens_after_the_last_leg_only(self):
        for legs in (TWO_LEGS, FOUR_LEGS):
            ticks = list(walk_ticks(legs))
            self.assertEqual([r['kind'] for r in ticks[-1][1]], [k for k, _ in legs])
            stands = sum(1 for t, r, p, a in ticks if len(r) < len(legs) and a is not None and a[0] == 'stand')
            self.assertGreater(stands, 40, 'the walk stands between the legs')
            opens = [t for t, r, p, a in ticks if leg_done_gate(r, p, a, 'nav')]
            self.assertAlmostEqual(opens[0], legs[-1][1] + .02, places=6)               # dry run A: signal recorded at 30.36 s


if __name__ == '__main__':
    unittest.main()
