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


if __name__ == '__main__':
    unittest.main()
