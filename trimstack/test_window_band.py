"""TRIM_DEST_WINDOW_BAND (NOTES 39p, 39q): per-grasp reach band, aim-coordinate gate, flag refusals. Stub-based unit tests."""
import json
import os
import tempfile
import unittest
from unittest import mock

import numpy as np

from . import navigation as nav
from . import window_band as wb
from . import carry


class _Stub:
    def __init__(self, ex, ey=0.0, yaw=0.0, t=10.0, band=None):
        self.goal = np.array([-0.51, 0.065])     # ex = range + goal[0]
        self.range = float(ex - self.goal[0])
        self.y = float(self.goal[1] - ey)        # ey = goal[1] - y
        self.t = float(t)
        self.last_seen = float(t)
        self.window = (0.03, 0.0524)
        self.range_tol = 0.05
        self.retry_ex_m = 0.03
        self.band = band


class DeriveTests(unittest.TestCase):
    def test_grasp_37_8290(self):
        d = wb.derive('part1-37-8290-c80')          # NOTES 39o: lateral |dy|<=3 and yaw +-2.5 at dy 0 give dx -3..+8
        self.assertEqual((d['dx_lo'], d['dx_hi']), (-2, 7))
        self.assertAlmostEqual(d['ex_lo'], -0.07)
        self.assertAlmostEqual(d['ex_hi'], 0.02)
        self.assertAlmostEqual(d['centre'], -0.025)

    def test_grasp_83_66784(self):
        d = wb.derive('part1-83-66784-c80')         # NOTES 39q: lateral |dy|<=3 gives dx 2..10 (open at 10)
        self.assertEqual((d['dx_lo'], d['dx_hi']), (3, 9))
        self.assertAlmostEqual(d['ex_lo'], -0.09)
        self.assertAlmostEqual(d['ex_hi'], -0.03)
        self.assertAlmostEqual(d['centre'], -0.06)

    def test_unknown_grasp_has_no_band(self):
        self.assertIsNone(wb.derive('part1-unknown-c80'))
        self.assertIsNone(wb.derive(None))

    def test_aim_coordinate_bands_inside_brake_hold(self):
        # both windows, re-expressed about the centre, stay at or below BRAKE_HOLD_X_M (no forward push inside the window)
        for g in ['part1-37-8290-c80', 'part1-83-66784-c80']:
            d = wb.derive(g); c = d['centre']
            self.assertLessEqual(d['ex_hi'] - c, nav.BRAKE_HOLD_X_M, g)


class WindowGateTests(unittest.TestCase):
    def setUp(self):
        self._saved = nav.DEST_WINDOW_BAND

    def tearDown(self):
        nav.DEST_WINDOW_BAND = self._saved

    def ok(self, ex, ey=0.0, yaw=0.0, band=None):
        return nav.DestApproach._window_ok(_Stub(ex, ey, yaw, band=band), yaw)

    def test_band_gate_in_aim_coordinate(self):
        nav.DEST_WINDOW_BAND = True
        band = (-0.03, 0.03)                        # 83-66784 in the aim coordinate
        self.assertTrue(self.ok(0.02, band=band))   # ready at the brake end, no retry
        self.assertFalse(self.ok(0.04, band=band))  # retries
        self.assertFalse(self.ok(-0.04, band=band))

    def test_coupled_corner_inside_band_not_ready_outside_lateral(self):
        nav.DEST_WINDOW_BAND = True
        band = (-0.045, 0.045)                      # 37-8290 in the aim coordinate
        self.assertTrue(self.ok(0.044, ey=-0.025, band=band))
        self.assertFalse(self.ok(0.044, ey=-0.035, band=band))   # lateral bound unchanged

    def test_lateral_and_yaw_unchanged(self):
        nav.DEST_WINDOW_BAND = True
        band = (-0.03, 0.03)
        self.assertFalse(self.ok(0.0, ey=0.05, band=band))
        self.assertFalse(self.ok(0.0, yaw=0.1, band=band))

    def test_no_band_falls_back_to_range_tol(self):
        nav.DEST_WINDOW_BAND = True
        self.assertTrue(self.ok(-0.049, band=None))
        self.assertFalse(self.ok(-0.06, band=None))

    def test_flag_off_ignores_band(self):
        nav.DEST_WINDOW_BAND = False
        self.assertTrue(self.ok(0.04, band=(-0.03, 0.03)))   # band ignored: fixed range_tol 0.05, so 0.04 is ready
        self.assertFalse(self.ok(0.06, band=(-0.03, 0.03)))  # and 0.06 is not


class FlagRefusalTests(unittest.TestCase):
    def setUp(self):
        self._saved = (nav.DEST_WINDOW_BAND, nav.ABOVE_ON, carry.DOCK_ACCEPT_TIGHT, carry.INSERT_X)

    def tearDown(self):
        nav.DEST_WINDOW_BAND, nav.ABOVE_ON, carry.DOCK_ACCEPT_TIGHT, carry.INSERT_X = self._saved

    def test_flag_off_is_no_op(self):
        nav.DEST_WINDOW_BAND, nav.ABOVE_ON, carry.DOCK_ACCEPT_TIGHT = False, True, True
        carry._window_band_flags_check()

    def test_refuses_above_threshold(self):
        nav.DEST_WINDOW_BAND, nav.ABOVE_ON, carry.DOCK_ACCEPT_TIGHT = True, True, False
        with self.assertRaises(ValueError):
            carry._window_band_flags_check()

    def test_refuses_accept_tight(self):
        nav.DEST_WINDOW_BAND, nav.ABOVE_ON, carry.DOCK_ACCEPT_TIGHT = True, False, True
        with self.assertRaises(ValueError):
            carry._window_band_flags_check()

    def test_refuses_other_insert_x(self):
        nav.DEST_WINDOW_BAND, nav.ABOVE_ON, carry.DOCK_ACCEPT_TIGHT = True, False, False
        carry.INSERT_X = -0.45
        with self.assertRaises(ValueError):
            carry._window_band_flags_check()

    def test_accepts_clean_combination(self):
        nav.DEST_WINDOW_BAND, nav.ABOVE_ON, carry.DOCK_ACCEPT_TIGHT = True, False, False
        carry.INSERT_X = -0.51
        carry._window_band_flags_check()


class TransferStartDestTests(unittest.TestCase):
    """Binding test (review M1): drives TransferMission._start_dest with the navigation's _start_dest stubbed."""
    def setUp(self):
        self._saved = (nav.DEST_WINDOW_BAND, carry.NavMission._start_dest)
        nav.DEST_WINDOW_BAND = True
        carry.NavMission._start_dest = lambda self_: 'ev'

    def tearDown(self):
        nav.DEST_WINDOW_BAND, carry.NavMission._start_dest = self._saved

    def make(self, grasp):
        import types
        m = carry.TransferMission.__new__(carry.TransferMission)
        m.dest = types.SimpleNamespace(goal=np.array([-0.51, 0.0725]), t=0.0, retry_log=[], retry_ex_m=0.03, band=None)
        pick = types.SimpleNamespace(candidate=None if grasp is None else {'id': grasp})
        m.carry = types.SimpleNamespace(pick=pick, install_ramp_hook=lambda d: None)
        return m

    def test_known_grasp_sets_band_goal_and_retry_bound(self):
        m = self.make('part1-83-66784-c80')
        m._start_dest()
        self.assertAlmostEqual(m.dest.goal[0], -0.51 + 0.06)          # aim at the centre (c = -0.06)
        self.assertAlmostEqual(m.dest.band[0], -0.03)
        self.assertAlmostEqual(m.dest.band[1], 0.03)
        self.assertAlmostEqual(m.dest.retry_ex_m, 0.015)               # quarter of the band width
        self.assertEqual(m.band_record['status'], 'band')

    def test_unknown_grasp_is_logged_and_keeps_range_tol(self):
        m = self.make('part1-unknown-c80')
        m._start_dest()
        self.assertIsNone(m.dest.band)
        self.assertAlmostEqual(m.dest.goal[0], -0.51)
        self.assertTrue(any('no band for grasp' in str(e.get('event', '')) for e in m.dest.retry_log))
        self.assertEqual(m.band_record['status'], 'fixed range_tol')

    def test_no_carry_is_logged_not_raised(self):
        m = self.make(None)
        del m.carry
        m._start_dest()
        self.assertEqual(m.band_record['status'], 'fixed range_tol')

    def test_goal_from_a_file_and_the_band(self):
        """TRIM_ONE_SPEC: goal and window come from the file; together with the band it is refused by name."""
        spec = dict(nav.ONE_SPEC_DEFAULT, range_m=.49, lateral_m=.06, tol_range_m=.02, tol_lat_m=.01)
        with tempfile.TemporaryDirectory() as d:
            path = os.path.join(d, 'spec.json')
            with open(path, 'w') as f: json.dump(spec, f)
            with mock.patch.object(carry, 'ONE_SPEC_PATH', path):
                with self.assertRaisesRegex(ValueError, 'TRIM_ONE_SPEC does not combine with TRIM_DEST_WINDOW_BAND'): self.make('part1-83-66784-c80')._start_dest()
                nav.DEST_WINDOW_BAND = False                          # tearDown puts it back
                m = self.make('part1-83-66784-c80'); m._start_dest()
        self.assertEqual(tuple(m.dest.goal), (-.49, .06)); self.assertEqual((m.dest.range_tol, m.dest.window[0]), (.02, .01)); self.assertEqual([e['spec'] for e in m.dest.retry_log if e.get('event') == 'one spec'], [spec])


if __name__ == '__main__':
    unittest.main()
