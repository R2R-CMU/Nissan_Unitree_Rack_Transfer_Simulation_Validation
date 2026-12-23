"""Stall rule for walk primitives (flag on): measured travel below 3 cm after 1.5 s of command."""
import unittest

from trimstack import stall as S


class StallRule(unittest.TestCase):
    def test_no_verdict_before_the_stall_time(self):
        self.assertEqual(S.check(1.4, 0.0, 0.20, levels=())[0], 'ok')

    def test_enough_travel_is_fine(self):
        self.assertEqual(S.check(3.0, 0.05, 0.20, levels=())[0], 'ok')

    def test_stalled_with_no_measured_level_fails_at_once(self):
        self.assertEqual(S.check(1.5, 0.01, 0.20, levels=())[0], 'fail')

    def test_stalled_raises_once_to_the_next_measured_level(self):
        verdict, speed = S.check(1.6, 0.01, 0.20, levels=(0.20, 0.28, 0.40))
        self.assertEqual((verdict, speed), ('raise', 0.28))

    def test_stall_at_the_top_level_fails(self):
        self.assertEqual(S.check(2.0, 0.0, 0.40, levels=(0.20, 0.28, 0.40))[0], 'fail')

    def test_empty_table_by_default(self):
        self.assertEqual(S.STALL_LEVELS, ())


if __name__ == '__main__':
    unittest.main()
