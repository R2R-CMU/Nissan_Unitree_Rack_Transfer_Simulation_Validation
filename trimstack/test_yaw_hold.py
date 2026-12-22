"""DEVELOPMENT (NOTES 39bh, --yaw-hold and --sensed-replan, default off). Tests: (1) the heading hold is off by default and
has the sign of the turn primitive when on (PI on the IMU-integrated yaw, deadband, clip); (2) the sensed base is the plan base
plus the odometry change, with the IMU attitude, and the tolerance box is applied; no simulator truth is read in the sensed
path; (3) the flags are refused with the options they must not combine with, and set the environment only when accepted.
No simulation runs here."""
import os
import unittest
from types import SimpleNamespace
from unittest import mock

import numpy as np
from scipy.spatial.transform import Rotation

from . import insert_bench as ib
from . import locomotion as loc


def quat_yaw(deg):
    """wxyz quaternion for a pure yaw of deg (degrees)."""
    h = np.radians(deg) / 2
    return np.array([np.cos(h), 0., 0., np.sin(h)])


class HeadingHoldTest(unittest.TestCase):
    def _skill(self, yaw_u, yaw_hold=None):
        sk = loc.LocoSkill.__new__(loc.LocoSkill)
        sk.yaw_u = float(yaw_u)
        sk.yaw_hold = yaw_hold
        sk._yaw_hold_I = 0.
        return sk

    def test_off_by_default(self):
        self.assertIsNone(loc.LocoSkill.yaw_hold)
        self.assertIsNone(self._skill(0.3).yaw_hold)

    def test_sign_matches_turn_primitive(self):
        # heading below the target (yaw_u < yaw_hold): positive (counter-clockwise) yaw-rate command
        sk = self._skill(-0.2, yaw_hold=0.0)
        tw = sk._yaw_hold_twist()
        self.assertGreater(tw[2], 0.)
        self.assertEqual(tw[0], 0.)
        self.assertEqual(tw[1], 0.)
        sk2 = self._skill(0.2, yaw_hold=0.0)
        self.assertLess(sk2._yaw_hold_twist()[2], 0.)

    def test_deadband_and_clip(self):
        sk = self._skill(np.radians(0.2), yaw_hold=0.0)     # within 0.5 deg: no command
        self.assertTrue(np.allclose(sk._yaw_hold_twist(), 0.))
        big = self._skill(np.radians(-40.0), yaw_hold=0.0)  # far outside: clipped to the turn yaw-rate cap
        self.assertLessEqual(abs(big._yaw_hold_twist()[2]), loc.TURN_WMAX + 1e-12)

    def test_integral_bounded(self):
        sk = self._skill(np.radians(-5.0), yaw_hold=0.0)
        for _ in range(20000):
            sk._yaw_hold_twist()
        self.assertLessEqual(abs(sk._yaw_hold_I), 0.5 + 1e-12)


class SensedBaseTest(unittest.TestCase):
    def _bench(self, imu_quat):
        return SimpleNamespace(stand=SimpleNamespace(imu=np.asarray(imu_quat, float)), d=None)

    def test_absolute_odometry_and_imu(self):
        plan = np.r_[-0.45, 0.0725, 0.7857, quat_yaw(0.)]
        bench = self._bench(quat_yaw(-8.0))
        with mock.patch.object(ib, '_odo_xy', return_value=np.array([-0.486, 0.057])):
            base, chk = ib.sensed_base(bench, plan)
        self.assertTrue(np.allclose(base[:2], [-0.486, 0.057]))   # absolute odometry in the plan frame
        self.assertAlmostEqual(base[2], 0.7857)                   # plan z (known residual)
        self.assertTrue(np.allclose(base[3:7], quat_yaw(-8.0)))
        self.assertAlmostEqual(chk['dyaw_deg'], -8.0, places=3)
        self.assertAlmostEqual(chk['dx_mm'], -36.0, places=3)
        self.assertAlmostEqual(chk['dy_mm'], -15.5, places=3)

    def test_tolerance_box(self):
        plan = np.r_[-0.45, 0.0725, 0.7857, quat_yaw(0.)]
        with mock.patch.object(ib, '_odo_xy', return_value=np.array([-0.45, 0.0725])):
            self.assertTrue(ib.sensed_base(self._bench(quat_yaw(-9.0)), plan)[1]['inside_tolerance'])
            self.assertFalse(ib.sensed_base(self._bench(quat_yaw(-12.0)), plan)[1]['inside_tolerance'])
        with mock.patch.object(ib, '_odo_xy', return_value=np.array([-0.45 - 0.030, 0.0725])):   # 30 mm in x: outside 24 mm
            self.assertFalse(ib.sensed_base(self._bench(quat_yaw(0.)), plan)[1]['inside_tolerance'])

    def test_no_truth_in_sensed_path(self):
        plan = np.r_[-0.45, 0.0725, 0.7857, quat_yaw(0.)]
        bench = self._bench(quat_yaw(0.))
        with mock.patch.object(ib, '_odo_xy', return_value=np.array([-0.45, 0.0725])):
            base, chk = ib.sensed_base(bench, plan)
        self.assertTrue(chk['inside_tolerance'])
        self.assertIsNone(bench.d)


class FlagRefusalTest(unittest.TestCase):
    def _argv(self, *extra):
        return ['--milestone', '--mode', 'insert', '--stand', 'gate', '--seed', '9312', '--out', '/nonexistent/refused.json'] + list(extra)

    def test_yaw_hold_needs_milestone_and_gate(self):
        with mock.patch.dict(os.environ, {}, clear=False):
            with self.assertRaises(SystemExit):
                ib.main(['--yaw-hold', '--mode', 'insert', '--stand', 'gate', '--seed', '9312', '--out', '/nonexistent/refused.json'])

    def test_sensed_replan_needs_fused_reestimate(self):
        with mock.patch.dict(os.environ, {}, clear=False):
            with self.assertRaises(SystemExit):
                ib.main(self._argv('--sensed-replan', '--milestone-reestimate'))  # refused: needs the fused path
            self.assertNotIn('TRIM_REPLAN_SENSED_BASE', os.environ)

    def test_sensed_replan_refused_with_oracle(self):
        with mock.patch.dict(os.environ, {}, clear=False):
            with self.assertRaises(SystemExit):
                ib.main(self._argv('--sensed-replan', '--milestone-reestimate', '--milestone-reestimate-fuse', '3',
                                   '--oracle-replan'))


if __name__ == '__main__':
    unittest.main()
