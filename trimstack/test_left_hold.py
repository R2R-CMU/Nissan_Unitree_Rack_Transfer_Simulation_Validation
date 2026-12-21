"""DEVELOPMENT (TRIM_PLACE_LEFT_HOLD): left-arm ramp target and timing, and the SONIC reference write."""
import os
import types
import unittest

import numpy as np

from . import transfer_place as tplace
from . import carry


class LeftHoldRampTest(unittest.TestCase):
    def test_default_is_off(self):
        self.assertEqual(tplace.LEFT_HOLD, os.environ.get('TRIM_PLACE_LEFT_HOLD', '0') == '1')

    def test_duration(self):
        self.assertEqual(tplace.LEFT_HOLD_S, 1.5)
        self.assertFalse(tplace.left_hold_done(10.0, 10.0))
        self.assertFalse(tplace.left_hold_done(11.49, 10.0))
        self.assertTrue(tplace.left_hold_done(11.5, 10.0))

    def test_endpoints_and_midpoint(self):
        a0 = np.array([0.1, -0.2, 0.3, 0.0, 0.5, -0.5, 1.0])
        a1 = np.array([-0.4, 0.2, 0.0, 1.2, 0.0, 0.0, -1.0])
        np.testing.assert_allclose(tplace.left_hold_ramp(a0, a1, 5.0, 5.0), a0)
        np.testing.assert_allclose(tplace.left_hold_ramp(a0, a1, 6.5, 5.0), a1)
        np.testing.assert_allclose(tplace.left_hold_ramp(a0, a1, 5.75, 5.0), 0.5 * (a0 + a1))

    def test_clamped_and_monotone(self):
        a0, a1 = np.zeros(3), np.ones(3)
        self.assertTrue(np.all(tplace.left_hold_ramp(a0, a1, 4.0, 5.0) == 0.0))   # before t0
        self.assertTrue(np.all(tplace.left_hold_ramp(a0, a1, 9.0, 5.0) == 1.0))   # after the end
        vals = [tplace.left_hold_ramp(a0, a1, 5.0 + k * 0.05, 5.0)[0] for k in range(31)]
        self.assertTrue(all(b >= a for a, b in zip(vals, vals[1:])))


class LeftRefWriteTest(unittest.TestCase):
    def _carry(self, ids, a0, a1, t0):
        c = carry.Carry.__new__(carry.Carry)
        c.nav = types.SimpleNamespace(skill=types.SimpleNamespace(job=types.SimpleNamespace(targetq=np.full(43, 9.0))))
        c.left_ids = ids
        c._left = dict(t0=t0, a0=np.asarray(a0, float), a1=np.asarray(a1, float))
        return c

    def test_no_write_before_start(self):
        c = carry.Carry.__new__(carry.Carry)
        c.nav = types.SimpleNamespace(skill=types.SimpleNamespace(job=types.SimpleNamespace(targetq=np.full(43, 9.0))))
        c.left_ids, c._left = [0, 1], None
        c._left_ref(3.0)
        self.assertTrue(np.all(c.nav.skill.job.targetq == 9.0))

    def test_ramp_writes_only_left_ids_and_holds_after(self):
        ids = [15, 16, 17, 18, 19, 20, 21]
        a0, a1 = np.zeros(7), np.linspace(0.1, 0.7, 7)
        c = self._carry(ids, a0, a1, 2.0)
        c._left_ref(2.0)                         # start of the ramp
        np.testing.assert_allclose(c.nav.skill.job.targetq[ids], a0)
        self.assertEqual(c.nav.skill.job.targetq[14], 9.0)   # waist untouched
        self.assertEqual(c.nav.skill.job.targetq[29], 9.0)   # right arm untouched
        c._left_ref(3.5)                         # end of the ramp
        np.testing.assert_allclose(c.nav.skill.job.targetq[ids], a1)
        c._left_ref(20.0)                        # held at the hold posture for the insert
        np.testing.assert_allclose(c.nav.skill.job.targetq[ids], a1)


if __name__ == '__main__':
    unittest.main()
