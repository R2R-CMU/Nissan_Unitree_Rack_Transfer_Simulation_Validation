"""Retry lateral speed floor (TRIM_DEST_LAT_FLOOR): default off, and above LAT_CLIP only outside the corridor tolerance."""
import types
import unittest
from unittest import mock

import numpy as np

from . import navigation as nav


def _stub(ey, window=(.075, .16)):
    """Minimal DestApproach state for _retry_twist: goal line at y = 0, pelvis at y = -ey, range on the goal."""
    return types.SimpleNamespace(range=.5, goal=np.array([-.51, 0.]), y=-ey, FWD_MIN=0., LAT_GAIN=1.35, LAT_CLIP=.135,
                                 LAT_MIN=0., window=window, retry_ex_m=.03, retry_yaw_rad=.04)


class LatFloor(unittest.TestCase):
    def _vy(self, ey, floor, window=(.075, .16)):
        with mock.patch.object(nav, 'LAT_FLOOR_V', floor):
            twist, _ = nav.DestApproach._retry_twist(_stub(ey, window), 0.)
        return twist[1]

    def test_default_off_keeps_clipped_gain(self):
        # 0.10 m off: gain 1.35 * 0.10 = 0.135, clipped to LAT_CLIP (unchanged path)
        self.assertAlmostEqual(self._vy(0.10, 0.), 0.135)

    def test_floor_applies_outside_corridor(self):
        self.assertAlmostEqual(self._vy(0.10, 0.25), 0.25)

    def test_floor_sign_follows_error(self):
        self.assertAlmostEqual(self._vy(-0.10, 0.25), -0.25)

    def test_floor_inside_corridor_is_not_applied(self):
        # 0.05 m off is inside the 0.075 m tolerance: the gain path stays (1.35 * -0.05 is not floored)
        self.assertAlmostEqual(self._vy(0.05, 0.25), 1.35 * 0.05)

    def test_floor_applies_at_larger_error(self):
        # 0.20 m off with a 0.25 floor: gain clip 0.135 < 0.25, so the floor applies; floor 0 keeps the clip
        self.assertAlmostEqual(self._vy(0.20, 0.25), 0.25)
        self.assertAlmostEqual(self._vy(0.20, 0.), 0.135)


if __name__ == '__main__':
    unittest.main()
