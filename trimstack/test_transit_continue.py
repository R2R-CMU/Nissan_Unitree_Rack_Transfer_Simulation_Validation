"""No-physics tests of the continuation rule (TRIM_TRANSIT_CONTINUE). The decision is a pure function (navigation.cont_decision);
the executor applies it to the plan (regain failure drops the plan, so the robot stands and no leg runs near the rack)."""
import unittest
from trimstack import navigation as nav


class ContDecision(unittest.TestCase):
    def test_floor_stop_with_legs_left_continues(self):
        self.assertEqual(nav.cont_decision('lat_hold', True, 'hard', True, 5.0, 0), 'continue')

    def test_floor_stop_after_two_continuations_is_exhausted(self):
        self.assertEqual(nav.cont_decision('lat_hold', True, 'hard', True, 5.0, nav.CONT_MAX), 'exhausted')

    def test_regain_timeout_drops_the_plan(self):
        self.assertEqual(nav.cont_decision('range_regain', False, None, True, 0., 1), 'regain_fail')

    def test_regain_reached_is_no_action(self):
        self.assertIsNone(nav.cont_decision('range_regain', True, None, True, 0., 1))

    def test_target_reached_or_time_done_is_no_action(self):
        self.assertIsNone(nav.cont_decision('lat_hold', True, 'hard', False, 5.0, 0))   # y target already passed
        self.assertIsNone(nav.cont_decision('lat_hold', True, 'hard', True, 0.3, 0))     # less than 0.5 s left

    def test_other_causes_are_not_continued(self):
        self.assertIsNone(nav.cont_decision('lat_hold', True, None, True, 5.0, 0))      # time or y stop
        self.assertIsNone(nav.cont_decision('lat_hold', True, 'avg', True, 5.0, 0))     # no average control in this patch

    def test_defaults_off(self):
        self.assertFalse(nav.CONTINUE)
        self.assertFalse(nav.HEADING0)
        self.assertEqual(nav.CONT_MAX, 2)
        self.assertAlmostEqual(nav.CONT_REGAIN_TO, 0.45)   # the one range constant (post_leg.RANGE_TARGET_M)
        self.assertAlmostEqual(nav.CONT_REGAIN_VX, 0.20)



class ContDecisionMore(unittest.TestCase):
    def test_not_settled_stop_is_not_continued(self):
        self.assertIsNone(nav.cont_decision('lat_hold', False, 'hard', True, 5.0, 0))


if __name__ == '__main__':
    unittest.main()
