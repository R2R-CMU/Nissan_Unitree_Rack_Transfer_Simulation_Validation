"""Lateral safety net decision (closeout.lateral_plan) and coverage table (coordinator 2026-12-22)."""
import math, unittest
from trimstack import closeout as C

ROW = (0.28, 2.0, 0.56, 0.03)     # test pulse row: speed, duration, travel, spread (not a calibrated table)


class LateralPlan(unittest.TestCase):
    def test_within_final_leg_is_none(self):
        self.assertEqual(C.lateral_plan(0.05, 0), ('none', None))
        self.assertEqual(C.lateral_plan(-0.06, 0), ('none', None))

    def test_no_calibrated_rows_holds(self):
        # PULSE_TABLE is empty today: no move can be commanded, so every offset outside the final leg holds
        self.assertEqual(C.lateral_plan(0.45, 0), ('hold', 'lateral_uncorrectable'))

    def test_turn_walk_with_a_row(self):
        act = C.lateral_plan(0.45, 0, table=[ROW])
        self.assertEqual(act[0], 'turn_walk')
        self.assertAlmostEqual(act[1], 0.45 - C.FINAL_LEG_LAT_M, places=9)   # aim at the nearest band point

    def test_move_below_clean_walk_holds(self):
        self.assertEqual(C.lateral_plan(0.20, 0, table=[ROW]), ('hold', 'lateral_uncorrectable'))

    def test_one_correction_only(self):
        self.assertEqual(C.lateral_plan(0.45, 1, table=[ROW]), ('hold', 'lateral_uncorrectable'))

    def test_sign_follows_error(self):
        act = C.lateral_plan(-0.40, 0, table=[ROW])
        self.assertEqual(act[0], 'turn_walk')
        self.assertLess(act[1], 0)

    def test_nan_holds(self):
        self.assertEqual(C.lateral_plan(float('nan'), 0), ('hold', 'lateral_uncorrectable'))


if __name__ == '__main__':
    unittest.main()


class PostureGuard(unittest.TestCase):
    def test_reached_walks(self):
        self.assertEqual(C.posture_check(0.02, 0.01, 1), ('walk', None))

    def test_wrist_failure_is_a_retry_not_a_walk(self):
        self.assertEqual(C.posture_check(0.30, 0.01, 1), ('retry', 'arm_not_reached'))

    def test_second_failure_holds_with_reason(self):
        self.assertEqual(C.posture_check(0.30, 0.01, 2), ('hold', 'arm_not_reached'))
        self.assertEqual(C.posture_check(0.01, 0.20, 2), ('hold', 'waist_not_reached'))

    def test_nan_is_unreadable(self):
        self.assertEqual(C.posture_check(float('nan'), 0.0, 2), ('hold', 'posture_unreadable'))


class HoldBandFrame(unittest.TestCase):
    """Review 2026-12-22 finding 1: the hold judge's lateral is goal minus navigation lateral (not the post edge frame)."""
    def test_band_uses_navigation_lateral(self):
        from trimstack import carry
        goal = (-0.42, 0.02)
        band = carry._co_hold_band(goal)
        for y in (-0.02, 0.02, 0.06):
            ey = goal[1] - y
            lo, hi = band(ey)
            w_lo, w_hi = C.window_band(y)
            self.assertAlmostEqual(lo, w_lo - C.GOAL_RANGE_M, places=9)
            self.assertAlmostEqual(hi, w_hi - C.GOAL_RANGE_M, places=9)
