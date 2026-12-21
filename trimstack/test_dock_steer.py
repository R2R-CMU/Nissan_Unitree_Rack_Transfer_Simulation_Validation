"""TRIM_DOCK_STEER walk law (navigation.steer_command): default law unchanged; TRIM_DOCK_STEER_AIM=rem (39au, default off)."""
import unittest

import numpy as np

from . import navigation as nav

LEAD = .06
LOOK = nav.DestApproach.PP_LOOK_M
KP = nav.DestApproach.PP_KP
WMAX = nav.DestApproach.PP_WMAX


def cmd(ey, ex, yaw=0., vx=.2, aim=False):
    return nav.steer_command(vx, ey, yaw, ex, LEAD, LOOK, KP, WMAX, aim_rem=aim)


class DefaultLaw(unittest.TestCase):
    def test_default_matches_39at_formula(self):
        for ey in (-.15, -.05, .05, .12):
            for ex in (.06, .15, .3, .45):
                for yaw in (0., .1, -.2):
                    twist, target = cmd(ey, ex, yaw)
                    blend = np.clip((ex - LEAD) / .3, 0., 1.)
                    want_t = blend * np.arctan2(ey, LOOK)
                    want_wz = np.clip(KP * (want_t - yaw), -WMAX, WMAX)
                    self.assertAlmostEqual(target, want_t, places=12)
                    self.assertAlmostEqual(twist[2], want_wz, places=12)
                    self.assertEqual(twist[0], .2)
                    self.assertEqual(twist[1], 0.)

    def test_sign_follows_lateral_error(self):
        self.assertGreater(cmd(.1, .3)[1], 0.)
        self.assertLess(cmd(-.1, .3)[1], 0.)

    def test_target_zero_at_brake_point(self):
        self.assertAlmostEqual(cmd(.12, LEAD)[1], 0.)
        self.assertAlmostEqual(cmd(.12, LEAD, aim=True)[1], 0.)


class AimRemainingDistance(unittest.TestCase):
    def test_target_clipped_to_wmax(self):
        target = cmd(.10, .33, aim=True)[1]
        self.assertAlmostEqual(target, WMAX)     # atan2(0.10, 0.27) = 0.35 rad, clipped
        self.assertAlmostEqual(cmd(-.10, .33, aim=True)[1], -WMAX)

    def test_sign_and_unclipped_value(self):
        target = cmd(.05, .30, aim=True)[1]
        self.assertAlmostEqual(target, np.arctan2(.05, .24), places=12)   # blend 1 at ex 0.30 (taper 0.10 m)
        self.assertGreater(target, 0.)

    def test_blend_tapers_over_last_10cm(self):
        full = cmd(.05, LEAD + .2, aim=True)[1]
        half = cmd(.05, LEAD + .05, aim=True)[1]
        self.assertAlmostEqual(half, .5 * np.arctan2(.05, .10), places=12)
        self.assertGreater(full, half)

    def test_wz_uses_the_same_gain_and_clip(self):
        twist, target = cmd(.10, .33, yaw=-.05, aim=True)
        self.assertAlmostEqual(twist[2], np.clip(KP * (target + .05), -WMAX, WMAX))


if __name__ == '__main__':
    unittest.main()
