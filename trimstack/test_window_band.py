"""TRIM_DEST_WINDOW_BAND (default off): dock range acceptance is the 39o reach band, ex in [-0.07, +0.06]. Stub-based unit tests."""
import unittest

import numpy as np

from . import navigation as nav


class _Stub:
    def __init__(self, ex, ey=0.0, yaw=0.0, t=10.0):
        self.goal = np.array([-0.51, 0.065])     # ex = range + goal[0]
        self.range = float(ex - self.goal[0])
        self.y = float(self.goal[1] - ey)        # ey = goal[1] - y
        self.t = float(t)
        self.last_seen = float(t)
        self.window = (0.03, 0.0524)
        self.range_tol = 0.05
        self.retry_ex_m = 0.03


class WindowBandFlagTests(unittest.TestCase):
    def setUp(self):
        from . import carry
        self.carry = carry
        self._saved = (nav.DEST_WINDOW_BAND, nav.ABOVE_ON, carry.DOCK_ACCEPT_TIGHT, carry.INSERT_X)

    def tearDown(self):
        nav.DEST_WINDOW_BAND, nav.ABOVE_ON, self.carry.DOCK_ACCEPT_TIGHT, self.carry.INSERT_X = self._saved

    def test_flag_off_is_no_op(self):
        nav.DEST_WINDOW_BAND = False
        nav.ABOVE_ON = True
        self.carry.DOCK_ACCEPT_TIGHT = True
        self.carry._window_band_flags_check()          # does not raise

    def test_refuses_above_threshold(self):
        nav.DEST_WINDOW_BAND, nav.ABOVE_ON = True, True
        with self.assertRaises(ValueError):
            self.carry._window_band_flags_check()

    def test_refuses_accept_tight(self):
        nav.DEST_WINDOW_BAND, nav.ABOVE_ON = True, False
        self.carry.DOCK_ACCEPT_TIGHT = True
        with self.assertRaises(ValueError):
            self.carry._window_band_flags_check()

    def test_refuses_other_insert_x(self):
        nav.DEST_WINDOW_BAND, nav.ABOVE_ON = True, False
        self.carry.DOCK_ACCEPT_TIGHT = False
        self.carry.INSERT_X = -0.45
        with self.assertRaises(ValueError):
            self.carry._window_band_flags_check()

    def test_accepts_clean_combination(self):
        nav.DEST_WINDOW_BAND, nav.ABOVE_ON = True, False
        self.carry.DOCK_ACCEPT_TIGHT = False
        self.carry.INSERT_X = -0.51
        self.carry._window_band_flags_check()


class WindowBandTests(unittest.TestCase):
    def setUp(self):
        self._saved = nav.DEST_WINDOW_BAND

    def tearDown(self):
        nav.DEST_WINDOW_BAND = self._saved

    def ok(self, ex, ey=0.0, yaw=0.0):
        return nav.DestApproach._window_ok(_Stub(ex, ey, yaw), yaw)

    def test_mapping_edges(self):
        # ex = -dx: the rack front is at x = 0, DOCK_BASE x = -0.51, range = 0.51 - dx
        self.assertAlmostEqual(-7 * 0.01, nav.WINDOW_BAND_EX[0])     # dx +7 cm
        self.assertAlmostEqual(-0.07, nav.WINDOW_BAND_EX[0])        # lower edge: dx +7 cm (39o band dx -7..+8 shrunk 1 cm)
        self.assertAlmostEqual(0.05, nav.WINDOW_BAND_EX[1])          # upper edge cut to +0.05 (review M1)

    def test_flag_off_keeps_symmetric_tolerance(self):
        nav.DEST_WINDOW_BAND = False
        self.assertTrue(self.ok(-0.049))
        self.assertFalse(self.ok(-0.06))
        self.assertFalse(self.ok(0.06))

    def test_flag_on_brake_end_inside_band_is_ready_no_retry(self):
        nav.DEST_WINDOW_BAND = True
        self.assertTrue(self.ok(-0.06))          # ready: _window_ok true, so no retry is started
        self.assertTrue(self.ok(0.045))

    def test_flag_on_brake_end_outside_band_retries(self):
        nav.DEST_WINDOW_BAND = True
        self.assertFalse(self.ok(-0.08))         # retry, as before
        self.assertFalse(self.ok(0.065))

    def test_flag_on_edges_inclusive(self):
        nav.DEST_WINDOW_BAND = True
        # just inside each edge (float rounding in range + goal[0] makes the exact edge unreliable)
        self.assertTrue(self.ok(-0.0699))
        self.assertTrue(self.ok(0.0499))

    def test_upper_edge_coupled_corner_not_ready(self):
        # review M1: ex 0.055 with ey -0.025 is inside the old edge but the planner refuses there; must retry, not go ready
        nav.DEST_WINDOW_BAND = True
        self.assertFalse(self.ok(0.055, ey=-0.025))
        self.assertFalse(self.ok(0.0505))

    def test_lateral_and_yaw_unchanged(self):
        nav.DEST_WINDOW_BAND = True
        self.assertFalse(self.ok(-0.06, ey=0.05))  # lateral bound 0.03 still applies
        self.assertFalse(self.ok(-0.06, yaw=0.1))  # yaw bound 0.0524 still applies

    def test_stale_view_not_ready(self):
        nav.DEST_WINDOW_BAND = True
        s = _Stub(-0.06)
        s.last_seen = s.t - 1.0
        self.assertFalse(nav.DestApproach._window_ok(s, 0.0))


if __name__ == '__main__':
    unittest.main()
