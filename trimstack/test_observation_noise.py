"""Tests of the declared observation sensor noise (dev flag observation_noise, default off; NOTES 55.15b).
They call the real engine.stereo_depth_noise."""
import unittest

import numpy as np

from .engine import stereo_depth_noise


def _flat(z=.5, shape=(540, 960)):
    return np.full(shape, z, np.float32)


class ObservationNoiseTest(unittest.TestCase):
    def test_same_seed_same_frame_and_other_seed_differs(self):
        d = _flat()
        a = stereo_depth_noise(d, 7)
        b = stereo_depth_noise(d, 7)
        c = stereo_depth_noise(d, 8)
        self.assertTrue(np.array_equal(a, b))
        self.assertFalse(np.array_equal(a, c))

    def test_sigma_at_half_metre_is_declared_level(self):
        # Flat plane (no edges): only the per-pixel sigma and the 5 % dropout apply.
        out = stereo_depth_noise(_flat(.5), 3)
        ok = out > 0
        # sigma = sqrt(0.6^2 + (0.25*0.08/(f*0.07))^2) mm, f ~ 703 px: about 0.7 mm.
        self.assertAlmostEqual(float(np.std(out[ok] - .5)), 7e-4, delta=1.5e-4)
        self.assertAlmostEqual(float(np.mean(ok)), .95, delta=.01)

    def test_edges_drop_about_half_of_edge_pixels(self):
        d = _flat(.5)
        d[:, 480:] = 1.0            # a 0.5 m step: column 480 is an edge
        out = stereo_depth_noise(d, 5)
        edge_zero = float(np.mean(out[:, 480] == 0))
        self.assertTrue(.4 < edge_zero < .6)

    def test_no_return_stays_zero_and_never_negative(self):
        d = _flat(.5)
        d[:20, :20] = np.nan
        d[100:120, 100:120] = 0.
        out = stereo_depth_noise(d, 2)
        self.assertEqual(out.dtype, np.float32)
        self.assertTrue(np.all(out[:20, :20] == 0))
        self.assertTrue(np.all(out[100:120, 100:120] == 0))
        self.assertTrue((out >= 0).all())
        self.assertTrue(np.isfinite(out).all())

    def test_input_not_mutated_and_far_sigma_follows_range_law(self):
        d = _flat(2.0)
        before = d.copy()
        out = stereo_depth_noise(d, 4)
        self.assertTrue(np.array_equal(d, before))
        ok = out > 0
        # at 2 m: sqrt(0.6^2 + (4*0.08/(703*0.07))^2 * 1e6) mm, about 6.5 mm (disparity term dominates)
        self.assertAlmostEqual(float(np.std(out[ok] - 2.0)), 6.5e-3, delta=6e-4)

    def test_horizontal_edge_drops_about_half(self):
        d = _flat(.5)
        d[300:, :] = 1.0            # horizontal step between rows 299 and 300
        out = stereo_depth_noise(d, 6)
        self.assertTrue(.4 < float(np.mean(out[300, :] == 0)) < .6)

    def test_same_arguments_same_frame_for_list_seed(self):
        d = _flat()
        self.assertTrue(np.array_equal(stereo_depth_noise(d, [90003, 5, 650]), stereo_depth_noise(d, [90003, 5, 650])))
        self.assertFalse(np.array_equal(stereo_depth_noise(d, [90003, 5, 650]), stereo_depth_noise(d, [90003, 6, 650])))


if __name__ == '__main__':
    unittest.main()
