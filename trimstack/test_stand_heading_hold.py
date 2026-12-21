"""Unit tests: TRIM_STAND_HEADING_HOLD (placement stand faces the dock-ready heading). Default off."""
import unittest

import numpy as np

from sim_kitting.fullstack.sonic_rack import SonicRackLocomotion
from trimstack import carry


def _bare(heading_hold=None):
    """SonicRackLocomotion without a model: only the attributes motion_request reads."""
    r = SonicRackLocomotion.__new__(SonicRackLocomotion)
    r.mode = 0
    if heading_hold is not None:
        r.heading_hold = heading_hold
    return r


def _quat_about_z(yaw):
    return np.array([np.cos(yaw / 2), 0., 0., np.sin(yaw / 2)])


class StandHeadingHoldTest(unittest.TestCase):
    def test_default_is_off(self):
        self.assertFalse(carry.STAND_HEADING_HOLD)
        self.assertIsNone(_bare().heading_hold)

    def test_flag_off_is_the_sim_yaw_expression(self):
        # bit-identical to the pre-change expression: face = sim yaw + twist * 0.9, mode and speed unchanged
        r = _bare()
        twist = np.array([0.0, 0.0, 0.3])
        for yaw in (-2.9, -0.4, 0.0, 0.7, 3.1):
            mode, req, face = r.motion_request(twist, 0.0, yaw)
            self.assertEqual(face, yaw + float(twist[2]) * 0.9)
            self.assertEqual((mode, req), (0, -1))
        mode, req, face = r.motion_request(np.array([0.3, 0.0, 0.0]), 0.3, 0.5)
        self.assertEqual((mode, req, face), (1, 0.3, 0.5))

    def test_flag_on_faces_stored_heading_after_yaw_change(self):
        stored = 0.12
        r = _bare(heading_hold=stored)
        for simulated_yaw in (0.12 + 0.07, 0.12 - 0.05, 0.12 + 0.6):   # the sim yaw drifts; the facing must not follow it
            _, _, face = r.motion_request(np.zeros(3), 0.0, simulated_yaw)
            self.assertEqual(face, stored)

    def test_flag_on_keeps_twist_term(self):
        r = _bare(heading_hold=0.12)
        _, _, face = r.motion_request(np.array([0., 0., 0.2]), 0.0, 1.0)
        self.assertAlmostEqual(face, 0.12 + 0.2 * 0.9)

    def test_quat_yaw_matches_the_yaw_it_was_built_from(self):
        for yaw in (-2.0, -0.3, 0.0, 0.05, 1.7):
            self.assertAlmostEqual(carry.quat_yaw(_quat_about_z(yaw)), yaw, places=12)



class DestFitAttitudeTest(unittest.TestCase):
    """TRIM_DEST_FIT_IMU_YAW: the placement dest fit attitude. Flag off is the yaw-free level attitude (unchanged)."""

    def test_default_is_off(self):
        self.assertFalse(carry.DEST_FIT_IMU_YAW)

    def test_flag_off_is_the_level_attitude_bit_identical(self):
        from trimstack import transfer_place as tplace
        imu = _quat_about_z(0.4)
        for roll, pitch in ((0.0, 0.0), (0.02, -0.01)):
            got = carry.dest_fit_attitude(imu, roll, pitch, imu_yaw=False)
            self.assertTrue(np.array_equal(got, tplace.level_quat(roll, pitch)))
            self.assertAlmostEqual(carry.quat_yaw(got), 0.0, places=12)   # yaw-free

    def test_flag_on_passes_the_policy_yaw_through(self):
        imu = _quat_about_z(0.4) * 1.0
        imu = imu / np.linalg.norm(imu)
        got = carry.dest_fit_attitude(imu, 0.02, -0.01, imu_yaw=True)
        self.assertAlmostEqual(carry.quat_yaw(got), 0.4, places=12)
        self.assertAlmostEqual(float(np.linalg.norm(got)), 1.0, places=12)
        scaled = carry.dest_fit_attitude(2.0 * imu, 0., 0., imu_yaw=True)
        self.assertTrue(np.allclose(scaled, imu))


if __name__ == '__main__':
    unittest.main()
