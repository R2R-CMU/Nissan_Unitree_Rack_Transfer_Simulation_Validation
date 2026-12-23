import unittest

import numpy as np

from . import gyro_bias as GB
from . import sensor_noise as SN


def _feed(det, seconds, joint_amp, gyro, legs, seed=0, gsd=0.002, qsd=1e-4):
    """joint_amp: a sinusoid of this amplitude (rad) on every joint, 1 Hz; 0 = still."""
    rng = np.random.default_rng(seed)
    t = np.arange(int(round(seconds / 0.001))) * 0.001
    for tt in t:
        q = joint_amp * np.sin(2 * np.pi * tt) * np.ones(43) + rng.normal(0.0, qsd, 43)
        det.push(q, gyro + rng.normal(0.0, gsd, 3), legs)


class StandstillDetection(unittest.TestCase):
    def setUp(self):
        self.loaded = np.array([0.0, 0.0, 0.0, 40.0, 0.0, 0.0, 0.0, 0.0, 0.0, 40.0, 0.0, 0.0])   # both legs loaded (literal)

    def test_still_and_loaded_gives_the_mean_gyro(self):
        det = GB.StandstillBias()
        bias = np.array([0.0017453292, -0.0008726646, 0.0034906585])     # literal: 0.1, -0.05, 0.2 deg/s
        _feed(det, 3.0, 0.0, bias, self.loaded, seed=1)
        est = det.bias()
        self.assertIsNotNone(est)
        np.testing.assert_allclose(est, bias, atol=3 * 0.002 / np.sqrt(3000))

    def test_window_must_be_full(self):
        det = GB.StandstillBias()
        _feed(det, 2.9, 0.0, np.zeros(3), self.loaded)
        self.assertIsNone(det.bias())

    def test_moving_joints_refuse(self):
        det = GB.StandstillBias()
        _feed(det, 3.0, 0.1, np.zeros(3), self.loaded)                   # 0.1 rad swing on every joint
        self.assertIsNone(det.bias())

    def test_one_tick_of_motion_inside_a_full_window_refuses(self):
        det = GB.StandstillBias()
        _feed(det, 3.0, 0.0, np.zeros(3), self.loaded)
        det.push(np.ones(43) * 0.5, np.zeros(3), self.loaded)            # one jump of 0.5 rad
        self.assertIsNone(det.bias())

    def test_unloaded_feet_refuse(self):
        det = GB.StandstillBias()
        _feed(det, 3.0, 0.0, np.zeros(3), np.zeros(12))
        self.assertIsNone(det.bias())

    def test_one_loaded_foot_refuses(self):
        det = GB.StandstillBias()
        one = self.loaded.copy(); one[9] = 0.0
        _feed(det, 3.0, 0.0, np.zeros(3), one)
        self.assertIsNone(det.bias())

    def test_noisy_gyro_refuses(self):
        det = GB.StandstillBias()
        _feed(det, 3.0, 0.0, np.zeros(3), self.loaded, gsd=0.05)
        self.assertIsNone(det.bias())

    def test_medium_profile_encoder_noise_is_accepted(self):
        # the medium profile (sourced gyro, ASSUMED encoder noise 5e-5 rad) is a real standstill for this detector
        m = SN.SensorNoise('medium', 4)
        det = GB.StandstillBias()
        for k in range(3000):
            j, _, g, _ = m.measure(k * 0.001, np.zeros(43), np.zeros(43), np.zeros(3), np.zeros(3))
            det.push(j, g, self.loaded)
        self.assertIsNotNone(det.bias())

    def test_slow_ramp_is_refused(self):
        det = GB.StandstillBias()
        for k in range(3000):                                        # 0.018 rad ramp over 3 s (about 0.34 deg/s)
            det.push(np.ones(43) * 0.018 * k / 3000.0, np.zeros(3), self.loaded)
        self.assertIsNone(det.bias())

    def test_nonfinite_joint_sample_refuses(self):
        det = GB.StandstillBias()
        _feed(det, 3.0, 0.0, np.zeros(3), self.loaded)
        det.push(np.full(43, np.nan), np.zeros(3), self.loaded)
        self.assertIsNone(det.bias())

    def test_default_thresholds_are_the_assumed_ones(self):
        self.assertEqual(GB.POS_SPAN_RAD, 0.002)
        self.assertEqual(GB.GYRO_SD_MAX_RAD_S, 0.02)
        self.assertEqual(GB.LEG_LOAD_MIN_NM, 5.0)


if __name__ == '__main__':
    unittest.main()
