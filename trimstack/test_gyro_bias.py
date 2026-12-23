"""Tests for the leg-chain gyro bias (gyro_bias.py). The model comes from TRIM_ROOT (approach.xml), as in test_foot_flat."""
import dataclasses
import math
import os
import types
import unittest

import mujoco
import numpy as np

from . import gyro_bias as GB

DEG = math.pi / 180
ROOT = os.environ.get('TRIM_ROOT', '')


def _model():
    return mujoco.MjModel.from_xml_path(os.path.join(ROOT, 'approach.xml'))


class ModeTests(unittest.TestCase):
    def test_unset_and_empty_are_off(self):
        self.assertEqual(GB.mode_from_env(None), '')
        self.assertEqual(GB.mode_from_env(''), '')

    def test_legchain_is_on(self):
        self.assertEqual(GB.mode_from_env('legchain'), 'legchain')

    def test_other_values_are_refused_by_name(self):
        for bad in ('standstill', 'on', '1', 'LEGCHAIN'):
            with self.assertRaises(ValueError):
                GB.mode_from_env(bad)


@dataclasses.dataclass(frozen=True, slots=True)
class FrozenSample:
    """stands in for policy.Sample (frozen, slotted): the correction must not assign to it"""
    t: float
    joints: np.ndarray
    gyro: np.ndarray


class CorrectedObsTests(unittest.TestCase):
    def test_frozen_dataclass_sample_is_corrected_by_replacement(self):
        g = np.array([1.0, 2.0, 3.0])
        obs = FrozenSample(t=0.5, joints=np.zeros(43), gyro=g.copy())
        out = GB.corrected_obs(obs, np.array([0.1, 0.2, 0.3]))
        np.testing.assert_allclose(out.gyro, [0.9, 1.8, 2.7])
        self.assertEqual(out.t, 0.5)
        np.testing.assert_array_equal(obs.gyro, g)

    def test_no_bias_gives_the_same_object(self):
        obs = types.SimpleNamespace(gyro=np.array([1.0, 2.0, 3.0]))
        self.assertIs(GB.corrected_obs(obs, None), obs)

    def test_bias_is_removed_and_the_input_is_not_changed(self):
        g = np.array([1.0, 2.0, 3.0])
        obs = types.SimpleNamespace(gyro=g.copy())
        out = GB.corrected_obs(obs, np.array([0.1, 0.2, 0.3]))
        np.testing.assert_allclose(out.gyro, [0.9, 1.8, 2.7])
        np.testing.assert_array_equal(obs.gyro, g)


@unittest.skipUnless(ROOT, 'TRIM_ROOT not set')
class ChainTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.m = _model()
        rng = np.random.default_rng(0)
        cls.q_still = np.zeros(12) + rng.normal(0, 0.05, 12)   # a fixed stance posture (rad)

    def _feed(self, est, joints_fn, gyro_fn, n=GB.N):
        for k in range(n):
            est.push(joints_fn(k), gyro_fn(k))

    def test_planted_bias_no_noise(self):
        for ax in range(3):
            for b_deg in (0.05, 0.1, 0.3):
                bias = np.zeros(3); bias[ax] = b_deg * DEG
                est = GB.LegChainBias(self.m)
                self._feed(est, lambda k: np.r_[self.q_still, np.zeros(31)], lambda k: bias)
                r = est.estimate()
                self.assertTrue(r['ok'], r['reason'])
                np.testing.assert_allclose(r['bias'], bias, atol=1e-9)

    def test_planted_bias_with_encoder_and_gyro_noise(self):
        rng = np.random.default_rng(1)
        bias = np.array([0.1, -0.1, 0.3]) * DEG
        est = GB.LegChainBias(self.m)
        offset = rng.normal(0, 0.005, 43)                          # constant zero error
        self._feed(est,
                   lambda k: np.r_[self.q_still + offset[:12] + rng.normal(0, 5e-5, 12), np.zeros(31)],
                   lambda k: bias + rng.normal(0, 0.014 * DEG * np.sqrt(500), 3))
        r = est.estimate()
        self.assertTrue(r['ok'], r['reason'])
        # tolerance: 4 sigma of the gyro white-noise contribution to a 2 s mean (0.014 deg/s/rtHz, 1 kHz: 0.007 deg/s per window)
        sigma = 0.014 * DEG * np.sqrt(500.0) / np.sqrt(GB.N)
        self.assertLess(np.abs(r['bias'] - bias).max(), 4 * sigma)

    def test_moving_leg_is_refused(self):
        est = GB.LegChainBias(self.m)
        t = np.arange(GB.N) * GB.DT
        ramp = np.radians(0.05) * t                                # 0.05 deg/s on one joint
        self._feed(est, lambda k: np.r_[self.q_still[:4], self.q_still[4] + ramp[k], self.q_still[5:], np.zeros(31)],
                   lambda k: np.zeros(3), n=GB.N)
        r = est.estimate()
        self.assertFalse(r['ok'])
        self.assertIn('leg joints moving', r['reason'])

    def test_left_right_disagreement_is_refused(self):
        est = GB.LegChainBias(self.m)
        self._feed(est, lambda k: np.r_[self.q_still, np.zeros(31)], lambda k: np.zeros(3))
        left = np.array([0.0, 0.0, 0.0]); right = np.array([0.1, 0.0, 0.0]) * DEG
        orig = est._chain_bias
        est._chain_bias = lambda j0, j1, qg, side: left if side == 'L' else right
        try:
            r = est.estimate()
        finally:
            est._chain_bias = orig
        self.assertFalse(r['ok'])
        self.assertIn('differ', r['reason'])

    def test_large_gyro_spread_is_refused(self):
        rng = np.random.default_rng(2)
        est = GB.LegChainBias(self.m)
        self._feed(est, lambda k: np.r_[self.q_still, np.zeros(31)],
                   lambda k: rng.normal(0, 1.0 * DEG, 3))           # 1 deg/s per sample: SE about 0.022 deg/s
        r = est.estimate()
        self.assertFalse(r['ok'])
        self.assertIn('standard error', r['reason'])

    def test_kinematic_rotation_matches_the_gyro_for_a_fixed_foot(self):
        """A stance foot that does not move: the gyro rotation over the window equals the encoder-implied rotation.
        The planted bias must come back exactly; a wrong composition order or an inverted rotation fails here."""
        rng = np.random.default_rng(3)
        q0 = np.zeros(12) + rng.normal(0, 0.1, 12)
        q1 = q0.copy(); q1[:6] += np.array([0.05, -0.04, 0.03, 0.06, -0.02, 0.04])   # left leg moves
        est = GB.LegChainBias(self.m)
        self.assertFalse(np.allclose(est._foot_quat(q0, 'L'), est._foot_quat(q1, 'L')))
        # the rotation the encoders imply for the left chain, as a rate over the window
        qg = np.array([1.0, 0.0, 0.0, 0.0])
        q_start = est._foot_quat(q0, 'L'); q_end = est._foot_quat(q1, 'L')
        q_end_conj = np.zeros(4); mujoco.mju_negQuat(q_end_conj, q_end)
        rk = np.zeros(4); mujoco.mju_mulQuat(rk, q_start, q_end_conj)
        v = np.zeros(3); mujoco.mju_quat2Vel(v, rk, 1.0)
        rate = v / (GB.N * GB.DT)
        planted = np.array([0.1, -0.2, 0.05]) * DEG
        # constant gyro that integrates to the kinematic rotation plus the planted bias
        for _ in range(GB.N):
            mujoco.mju_quatIntegrate(qg, rate + planted, GB.DT)
        bl = est._chain_bias(q0, q1, qg, 'L')
        # rotations do not commute: the recovery is exact to second order, about |rate x bias| T^2 / 12 (0.002 deg/s here).
        # A wrong composition order or an inverted rotation misses by about the rate itself (0.05 rad/s), far above 1e-4.
        np.testing.assert_allclose(bl, planted, atol=1e-4)

    def test_window_wraps_past_the_buffer(self):
        """more samples than one window: the estimate uses only the latest window"""
        bias = np.array([0.1, 0.0, -0.1]) * DEG
        est = GB.LegChainBias(self.m)
        self._feed(est, lambda k: np.r_[self.q_still, np.zeros(31)], lambda k: np.zeros(3), n=GB.N + 500)
        self._feed(est, lambda k: np.r_[self.q_still, np.zeros(31)], lambda k: bias, n=GB.N)
        r = est.estimate()
        self.assertTrue(r['ok'], r['reason'])
        np.testing.assert_allclose(r['bias'], bias, atol=1e-9)

    def test_no_window_yet(self):
        est = GB.LegChainBias(self.m)
        self._feed(est, lambda k: np.r_[self.q_still, np.zeros(31)], lambda k: np.zeros(3), n=10)
        r = est.estimate()
        self.assertFalse(r['ok'])
        self.assertEqual(r['reason'], 'window not full')


if __name__ == '__main__':
    unittest.main()
