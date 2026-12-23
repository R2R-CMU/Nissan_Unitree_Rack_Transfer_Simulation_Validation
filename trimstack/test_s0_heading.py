"""S0-8: the held heading reaches the SONIC rack network reference, and the option off leaves the facing unchanged."""
import unittest

import numpy as np

from sim_kitting.fullstack.sonic_rack import SonicRackLocomotion


def _bare(heading_hold=None):
    r = SonicRackLocomotion.__new__(SonicRackLocomotion)
    r.mode = 0
    if heading_hold is not None:
        r.heading_hold = heading_hold
    return r


class HeadingHoldReachesReference(unittest.TestCase):
    def test_held_value_is_the_facing_with_zero_twist(self):
        held = np.radians(20.0)
        r = _bare(heading_hold=held)
        mode, speed, face = r.motion_request(np.zeros(3), 0.0, yaw=np.radians(35.0))
        self.assertAlmostEqual(face, held, places=12)          # the sim yaw (35 deg) is ignored

    def test_option_off_uses_the_sim_yaw(self):
        r = _bare()
        _, _, face = r.motion_request(np.zeros(3), 0.0, yaw=np.radians(35.0))
        self.assertAlmostEqual(face, np.radians(35.0), places=12)

    def test_twist_still_adds_to_the_held_facing(self):
        r = _bare(heading_hold=np.radians(20.0))
        _, _, face = r.motion_request(np.array([0., 0., 0.5]), 0.0, yaw=np.radians(35.0))
        self.assertAlmostEqual(face, np.radians(20.0) + 0.5 * 0.9, places=12)




class C1cSchedule(unittest.TestCase):
    """S0-8b: the reference offset schedule (deg, relative to the start heading)."""
    def test_steps(self):
        from trimstack import s0_run
        f = s0_run.c1c_offset_deg
        self.assertAlmostEqual(f(0.0), 0.0)
        self.assertAlmostEqual(f(1.0), -5.0)
        self.assertAlmostEqual(f(4.0), -5.0)        # held 6 s after the first ramp
        self.assertAlmostEqual(f(8.0), -10.0)
        self.assertAlmostEqual(f(15.0), -15.0)
        self.assertAlmostEqual(f(22.0), -15.0)


if __name__ == '__main__':
    unittest.main()
