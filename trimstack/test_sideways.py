"""Physics-free checks of the sideways transit leg (sideways.py and the lat_hold hooks). Default flags off."""
import os
import types
import unittest
from unittest import mock

import numpy as np

from trimstack import sideways as sw
from trimstack import navigation as nav


class Helpers(unittest.TestCase):
    def test_flags_default_off(self):
        with mock.patch.dict(os.environ, {}, clear=True):
            self.assertFalse(sw.enabled())
            self.assertFalse(sw.dist_enabled())
            self.assertEqual(sw.coast_m(), sw.COAST_M_DEFAULT)

    def test_stop_y_moves_toward_the_target(self):
        # body right (negative speed): the stop comes coast metres before y_stop, i.e. at a larger y
        self.assertAlmostEqual(sw.stop_y(0.02, -0.40, 0.12), 0.14)
        self.assertAlmostEqual(sw.stop_y(0.02, 0.40, 0.12), -0.10)
        self.assertAlmostEqual(sw.stop_y(0.02, -0.40, 0.0), 0.02)

    def test_safety_timer_at_least_1p5_expected(self):
        for y0 in (0.5, 0.35, 0.10):
            exp = sw.expected_s(y0, 0.02)
            self.assertGreaterEqual(sw.safety_timer_s(y0, 0.02), 1.5 * exp - 1e-9)

    def test_correction_only_outside_window(self):
        self.assertIsNone(sw.correction_leg(0.03, 0.02))
        self.assertIsNone(sw.correction_leg(0.06, 0.02))           # 0.04 exactly is inside
        speed, sec = sw.correction_leg(0.10, 0.02)
        self.assertLess(speed, 0)                                   # above target: move toward smaller y (body right)
        self.assertLessEqual(sec, sw.CORRECTION_MAX_S)
        speed, _ = sw.correction_leg(-0.05, 0.02)
        self.assertGreater(speed, 0)
        self.assertGreaterEqual(abs(speed), 0.25)                   # above the dead zone

    def test_speeds_validated(self):
        self.assertEqual(sw.parse_speeds('-0.40'), [-0.40])
        for bad in ('', '0.2', '-0.7', '0', '-0.05', '0.40'):
            with self.assertRaises(ValueError):
                sw.parse_speeds(bad)

    def test_coast_range(self):
        with mock.patch.dict(os.environ, {sw.ENV_COAST: '0.5'}):
            with self.assertRaises(ValueError):
                sw.coast_m()


class BiasReference(unittest.TestCase):
    """Synthetic fits only. Bias = fit minus gyro attitude (rad). The source reference is kept only when the
    destination median agrees within 1 deg; otherwise the destination median is used; both values are logged."""

    def test_agree_keeps_source(self):
        r = sw.choose_bias_reference(0.010, [0.012, 0.009, 0.011])
        self.assertEqual(r['source'], 'source')
        self.assertAlmostEqual(r['chosen'], 0.010)
        self.assertTrue(r['agree'])

    def test_disagree_uses_destination(self):
        r = sw.choose_bias_reference(0.0, [0.05, 0.06, 0.055])     # 0.05 rad is about 2.9 deg
        self.assertEqual(r['source'], 'destination')
        self.assertAlmostEqual(r['chosen'], 0.055)
        self.assertFalse(r['agree'])
        self.assertEqual((r['src'], r['n_dst']), (0.0, 3))           # both values logged

    def test_no_destination_samples_no_reference(self):
        r = sw.choose_bias_reference(0.01, [])
        self.assertEqual(r['source'], 'none')
        self.assertIsNone(r['chosen'])
        self.assertIsNone(r['dst'])

    def test_nonfinite_destination_ignored(self):
        r = sw.choose_bias_reference(0.01, [float('nan'), 0.012])
        self.assertEqual(r['n_dst'], 1)
        self.assertEqual(r['source'], 'source')

    def test_no_source_uses_destination(self):
        r = sw.choose_bias_reference(None, [0.02, 0.02])
        self.assertEqual(r['source'], 'destination')
        self.assertFalse(r['agree'])


class DestBiasCollect(unittest.TestCase):
    """DestApproach._sw_bias_collect on synthetic accepted fits: the reference is chosen after DEST_BIAS_SAMPLES fits
    and both values are logged. Without a source value the destination median is the reference."""

    def run_case(self, src, fits):
        dest = nav.DestApproach.__new__(nav.DestApproach)
        dest.t = 1.0; dest.retry_log = []; dest._sw_bias_ref = None
        dest._sw_bias_pending = dict(src=src, samples=[])
        for b in fits:
            if getattr(dest, '_sw_bias_pending', None) is None:
                break
            dest._sw_bias_collect(b)
        return dest

    def test_agree_uses_source_and_logs_both(self):
        dest = self.run_case(0.010, [0.011, 0.010, 0.012, 0.009, 0.010, 0.5])
        self.assertIsNone(dest._sw_bias_pending)
        self.assertAlmostEqual(dest._sw_bias_ref, 0.010)
        rec = dest.retry_log[-1]
        self.assertEqual((rec['event'], rec['source'], rec['src']), ('sideways bias ref', 'source', 0.010))
        self.assertAlmostEqual(rec['dst'], 0.010)

    def test_disagree_uses_destination(self):
        dest = self.run_case(0.0, [0.05] * 5)
        self.assertAlmostEqual(dest._sw_bias_ref, 0.05)
        self.assertEqual(dest.retry_log[-1]['source'], 'destination')

    def test_no_source_starts_with_destination_reference(self):
        dest = self.run_case(None, [0.02, 0.021, 0.019, 0.02, 0.02])
        self.assertIsNotNone(dest._sw_bias_ref)
        self.assertEqual(dest.retry_log[-1]['source'], 'destination')

    def test_no_reference_before_enough_fits(self):
        dest = self.run_case(0.01, [0.01, 0.01])
        self.assertIsNone(dest._sw_bias_ref)
        self.assertIsNotNone(dest._sw_bias_pending)

    def test_nonfinite_fit_not_counted(self):
        dest = self.run_case(0.01, [float('nan'), 0.01, 0.01, 0.01, 0.01, 0.01])
        self.assertAlmostEqual(dest._sw_bias_ref, 0.01)


class CameraGuard(unittest.TestCase):
    """Camera lateral, alias guard, camera stop and camera correction. The frame numbers are the recorded fits at 25.2 s
    (transit-s9001-first-r1: edge 0.058394; transit-s7-first-r1: edge 0.080854), from the policy-style attitude run.
    The odometry value at 25.2 s is not in the logs; 0.991 is the truth pelvis y used as its stand-in (a check of the
    refusal only, not a measurement)."""

    def test_recorded_frames_at_25_2_are_refused(self):
        cam9001 = sw.camera_lateral(0.058394)            # -0.208394
        self.assertEqual(sw.fit_refusal(cam9001, 0.991), 'odometry lateral above 0.60 m')
        self.assertEqual(sw.fit_refusal(cam9001, 0.50), 'other rack')            # within 0.6 m but 0.71 m apart
        cam7 = sw.camera_lateral(0.080854)               # -0.230854
        self.assertEqual(sw.fit_refusal(cam7, 0.968), 'odometry lateral above 0.60 m')

    def test_consistent_fit_is_accepted(self):
        self.assertIsNone(sw.fit_refusal(sw.camera_lateral(-0.17), 0.10))   # cam 0.02 vs odo 0.10
        self.assertEqual(sw.fit_refusal(0.02, None), 'no odometry lateral')

    def test_camera_stop_needs_three_fits_and_small_odometry(self):
        self.assertEqual(sw.stop_lateral(2, 0.30, 0.10), 0.30)            # two fits: odometry
        self.assertEqual(sw.stop_lateral(3, 0.30, 0.10), 0.10)            # three fits: camera
        self.assertEqual(sw.stop_lateral(3, 0.50, 0.10), 0.50)            # odometry above 0.45: odometry
        self.assertEqual(sw.stop_lateral(5, 0.30, None), 0.30)            # no camera value: odometry

    def test_correction_from_camera_median_and_fallback(self):
        (speed, sec), lat = sw.correction_from_camera([0.10, 0.12, 0.30], 0.02, 0.02)
        self.assertAlmostEqual(lat, 0.12)                                 # median of the stand fits
        self.assertLess(speed, 0)
        self.assertIsNone(sw.correction_from_camera([0.03, 0.02, 0.01], 0.02, 0.02)[0])
        c, lat = sw.correction_from_camera([], 0.15, 0.02)
        self.assertAlmostEqual(lat, 0.15)                                 # no camera fits: odometry


class ResultEntry(unittest.TestCase):
    """navigation.result_entry: the record that Mission.results keeps. The flags-off entry is the stock record."""
    RES = dict(kind='lat_hold', ok=True, reason='settled', yaw_rad=0.1, forward_m=-0.1, duration_s=4.6,
               lateral_m=-0.64)

    def test_flags_off_is_the_stock_record(self):
        with mock.patch.dict(os.environ, {}, clear=True):
            e = nav.result_entry(self.RES, t_end=29.74, item_joints=[0.1], stop_cause='distance')
            self.assertEqual(sorted(e), sorted(['kind', 'ok', 'reason', 'yaw_rad', 'forward_m', 'duration_s', 't_end']))

    def test_transit_flag_adds_the_transit_fields(self):
        with mock.patch.dict(os.environ, {'TRIM_TRANSIT_TEST': '1'}):
            e = nav.result_entry(self.RES, t_end=29.74, item_joints=[0.1], stop_cause='distance')
            self.assertEqual((e['lateral_m'], e['joints_at_start'], e['stop_cause']), (-0.64, [0.1], 'distance'))
            self.assertEqual(e['t_end'], 29.74)


class LatHoldSkill(unittest.TestCase):
    """MissionSkill.lat_hold / _twist on a stub skill (no model): the flag decides the stop and the yaw term."""

    def make(self):
        s = nav.MissionSkill.__new__(nav.MissionSkill)
        s.p = np.array([0.0, 0.5]); s.heading = 0.05; s.yaw_u = 0.05; s.t = 10.0; s.mode = 'idle'
        s.events = []; s.prim = None; s.network = types.SimpleNamespace(heading_hold=None)
        return s

    def test_flag_off_is_the_timed_leg(self):
        with mock.patch.dict(os.environ, {}, clear=True):
            s = self.make(); s.lat_hold(-0.40, 3.0, 0.02)
            self.assertNotIn('dist', s.prim)
            self.assertEqual((s.prim['seconds'], s.prim['y_stop']), (3.0, 0.02))
            self.assertIsNone(s.network.heading_hold)                # no stand reference unless the flag is on
            s.p = np.array([0.0, 0.5])
            np.testing.assert_allclose(s._twist(), [0., -0.40, 0.])   # walking, yaw at reference: no yaw term

    def test_range_floor_is_an_extra_stop_with_its_own_cause(self):
        """TRIM_TRANSIT_NOBACK: the odometry range (-x) below the floor stops the leg (camera and non-camera modes)."""
        for env in ({}, {sw.ENV_DIST: '1', sw.ENV_COAST: '0.12'}):
            with mock.patch.dict(os.environ, env, clear=True):
                s = self.make(); s.lat_hold(-0.40, 10.0, 0.22, range_floor=0.40)
                s.p = np.array([-0.39, 0.6])                          # range 0.39 m, below the 0.40 m floor, lateral far from stop
                np.testing.assert_allclose(s._twist(), [0., 0., 0.])
                self.assertEqual(s.prim['stop_cause'], 'range_floor')
                self.assertTrue(s.prim['stopped'])

    def test_flag_on_stop_by_distance_and_yaw_reference(self):
        with mock.patch.dict(os.environ, {sw.ENV_DIST: '1', sw.ENV_COAST: '0.12'}):
            s = self.make(); s.lat_hold(-0.40, 3.0, 0.02)
            self.assertTrue(s.prim['dist'])
            self.assertAlmostEqual(s.prim['y_stop'], 0.14)            # coast-compensated stop
            self.assertAlmostEqual(s.prim['seconds'], 1.5 * sw.expected_s(0.5, 0.02))
            self.assertIsNone(s.network.heading_hold)                 # set at the stop, not during the walk (no double count)
            s.p = np.array([0.0, 0.2])                                # still short of the stop: keep walking
            self.assertEqual(s._twist()[1], -0.40)
            s.p = np.array([0.0, 0.13])                              # past the coast-compensated stop
            np.testing.assert_allclose(s._twist(), [0., 0., 0.])     # latched zero twist: block() can settle
            self.assertEqual(s.network.heading_hold, 0.05)            # held yaw0 for the brake and the stand
            s.yaw_u = 0.10                                           # sway after the stop must not restart the leg
            np.testing.assert_allclose(s._twist(), [0., 0., 0.])
            self.assertEqual(s.prim['stop_cause'], 'distance')
            s.lat_hold(-0.40, 3.0, 0.02)                             # a second leg clears the previous hold
            self.assertIsNone(s.network.heading_hold)

    def test_timeout_is_the_safety_timer(self):
        with mock.patch.dict(os.environ, {sw.ENV_DIST: '1'}):
            s = self.make(); s.lat_hold(-0.40, 3.0, 0.02)
            self.assertEqual(s._timeout(), nav.MOVE_TIMEOUT + s.prim['seconds'])


if __name__ == '__main__':
    unittest.main()
