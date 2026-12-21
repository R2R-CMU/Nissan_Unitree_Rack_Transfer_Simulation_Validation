"""TRIM_DEST_BRAKE_LAT_FLOOR (default off): brake-hold lateral floor. Unit tests on a stub approach. No simulator."""
import unittest

import numpy as np

from . import navigation as nav


class _Stub:
    def __init__(self, ey, window=(0.03, 0.0524)):
        self.nom = None
        self.stage = 'SONIC brake and settle'
        self.t = 1.0
        self.last_seen = 0.99
        self.range = 0.0
        self.goal = np.array([0.0, ey])     # ey = goal[1] - y with y = 0
        self.y = 0.0
        self.window = window
        self.brake_hold = True
        self.LAT_GAIN = 1.35
        self.LAT_CLIP = .135


class BrakeLatFloorTests(unittest.TestCase):
    def setUp(self):
        self._saved = nav.BRAKE_LAT_FLOOR

    def tearDown(self):
        nav.BRAKE_LAT_FLOOR = self._saved

    def _vy(self, ey, floor, window=(0.03, 0.0524)):
        nav.BRAKE_LAT_FLOOR = floor
        twist = nav._brake_hold_twist(_Stub(ey, window), 0.0)
        return float(twist[1])

    def test_default_is_off(self):
        import os
        if 'TRIM_DEST_BRAKE_LAT_FLOOR' not in os.environ:
            self.assertEqual(nav.BRAKE_LAT_FLOOR, 0.0)

    def test_off_leaves_proportional_command(self):
        self.assertAlmostEqual(self._vy(0.04, 0.0), 1.35 * 0.04, places=9)
        self.assertAlmostEqual(self._vy(-0.04, 0.0), -1.35 * 0.04, places=9)

    def test_floor_raises_outside_window_in_error_direction(self):
        self.assertAlmostEqual(self._vy(0.04, 0.15), 0.15, places=9)
        self.assertAlmostEqual(self._vy(-0.04, 0.15), -0.15, places=9)

    def test_no_floor_inside_window(self):
        self.assertAlmostEqual(self._vy(0.025, 0.15), 1.35 * 0.025, places=9)

    def test_floor_above_clip_when_outside(self):
        self.assertAlmostEqual(self._vy(0.10, 0.15), 0.15, places=9)

    def test_deadband_still_zero(self):
        self.assertEqual(self._vy(0.015, 0.15), 0.0)

    def test_window_below_deadband_does_not_fire_inside_deadband(self):
        # window 0.015 < deadband 0.02: an error of 0.018 is inside the deadband and must stay zero
        self.assertEqual(self._vy(0.018, 0.15, window=(0.015, 0.05)), 0.0)
        self.assertEqual(self._vy(-0.018, 0.15, window=(0.015, 0.05)), 0.0)

    def test_window_none_uses_deadband(self):
        self.assertEqual(self._vy(0.015, 0.15, window=None), 0.0)
        self.assertAlmostEqual(self._vy(0.04, 0.15, window=None), 0.15, places=9)

    def test_no_floor_without_transfer_brake_hold(self):
        nav.BRAKE_LAT_FLOOR = 0.15
        st = _Stub(0.04)
        st.brake_hold = False
        import os
        old = os.environ.get('NAV3_BRAKE_HOLD')
        os.environ['NAV3_BRAKE_HOLD'] = '1'
        try:
            twist = nav._brake_hold_twist(st, 0.0)
        finally:
            if old is None:
                os.environ.pop('NAV3_BRAKE_HOLD', None)
            else:
                os.environ['NAV3_BRAKE_HOLD'] = old
        self.assertAlmostEqual(float(twist[1]), 1.35 * 0.04, places=9)


if __name__ == '__main__':
    unittest.main()
