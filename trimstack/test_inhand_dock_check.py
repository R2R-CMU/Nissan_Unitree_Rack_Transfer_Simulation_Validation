"""Tests for the sensor-only acceptance check (no truth is passed or read)."""
import inspect
import unittest

import numpy as np

from trimstack import inhand_dock_check as DC


def _T(x=0., y=0., z=0.):
    T = np.eye(4)
    T[:3, 3] = [x, y, z]
    return T


def _s(T, n=2600, rms=0.45):
    return dict(T=T, n_used=n, rms_mm=rms)


class DockCheckTest(unittest.TestCase):
    def test_agreeing_starts_are_accepted_with_their_mean(self):
        starts = [_s(_T(0.0002 * k, 0, 0)) for k in range(6)]
        out = DC.accept_dock(starts)
        self.assertTrue(out['ok'])
        self.assertAlmostEqual(out['T'][0, 3], 0.0005, places=6)

    def test_wrong_basin_with_few_points_is_not_a_member(self):
        starts = [_s(_T(0.0002 * k, 0, 0)) for k in range(6)] + [_s(_T(0.05, 0, 0), n=630, rms=0.6)]
        out = DC.accept_dock(starts)
        self.assertTrue(out['ok'])
        self.assertLess(abs(out['T'][0, 3]), 0.001)

    def test_disagreeing_starts_are_refused(self):
        starts = [_s(_T(0.0, 0, 0)), _s(_T(0.0, 0, 0)), _s(_T(0.004, 0, 0)), _s(_T(0.004, 0, 0)),
                  _s(_T(0.008, 0, 0)), _s(_T(0.008, 0, 0))]
        self.assertFalse(DC.accept_dock(starts)['ok'])

    def test_too_few_usable_starts_are_refused(self):
        starts = [_s(_T(), n=0, rms=None)] * 7
        self.assertEqual(DC.accept_dock(starts)['reason'], 'too few usable starts')

    def test_signature_has_no_truth(self):
        self.assertEqual(list(inspect.signature(DC.accept_dock).parameters), ['starts', 'rule'])


if __name__ == '__main__':
    unittest.main()
