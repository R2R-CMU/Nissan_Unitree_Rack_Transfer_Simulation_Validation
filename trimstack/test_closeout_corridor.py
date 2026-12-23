"""Transition corridor: flag off is the 0.075 m box; flag on uses the close-out window band (one source of truth)."""
import unittest
from unittest import mock

import numpy as np

from trimstack import navigation as nav

GOAL = np.array([-0.38, 0.02, 0.0, 1.0, 0.0, 0.0, 0.0])   # x, y, z, quaternion (w, x, y, z) for yaw 0


def pose(rng, lat, yaw_ok=True):
    q = np.array([-rng, lat, 0.9, 1.0, 0.0, 0.0, 0.0])
    return q


class Corridor(unittest.TestCase):
    def test_flag_off_box_unchanged(self):
        with mock.patch.object(nav, 'ONE_CLOSEOUT', False):
            self.assertTrue(nav.dock_corridor_ok(pose(0.40, 0.02), GOAL, 0.02))
            self.assertFalse(nav.dock_corridor_ok(pose(0.48, 0.02), GOAL, 0.02))   # 0.10 from the goal: outside the box

    def test_flag_on_uses_the_band_at_the_measured_lateral(self):
        with mock.patch.object(nav, 'ONE_CLOSEOUT', True):
            self.assertTrue(nav.dock_corridor_ok(pose(0.47, 0.02), GOAL, 0.02))    # band at 0.02: 0.38..0.48
            self.assertFalse(nav.dock_corridor_ok(pose(0.49, 0.02), GOAL, 0.02))
            self.assertFalse(nav.dock_corridor_ok(pose(0.43, -0.03), GOAL, -0.03))  # band at -0.03: 0.46..0.50
            self.assertTrue(nav.dock_corridor_ok(pose(0.47, -0.03), GOAL, -0.03))

    def test_flag_on_rejects_lateral_outside_the_box(self):
        with mock.patch.object(nav, 'ONE_CLOSEOUT', True):
            self.assertFalse(nav.dock_corridor_ok(pose(0.40, 0.10), GOAL, 0.10))   # |y| error 0.08 > 0.075

    def test_yaw_still_checked(self):
        with mock.patch.object(nav, 'ONE_CLOSEOUT', True):
            q = pose(0.40, 0.02)
            ang = np.radians(10.0)
            q[3:7] = [np.cos(ang / 2), 0, 0, np.sin(ang / 2)]
            self.assertFalse(nav.dock_corridor_ok(q, GOAL, 0.02))


if __name__ == '__main__':
    unittest.main()


class CorridorEdges(unittest.TestCase):
    def test_flag_off_nan_is_not_rejected_as_before(self):
        with mock.patch.object(nav, 'ONE_CLOSEOUT', False):
            q = pose(float('nan'), 0.02)
            self.assertTrue(nav.dock_corridor_ok(q, GOAL, 0.02))   # the old comparisons were False for NaN

    def test_done_range_is_the_range_the_corridor_uses(self):
        from trimstack import closeout as C
        st = C.CloseoutState(aim=0.43)
        st.stage = 'rest'
        st.rest_t0 = 0.0
        st.rest_frames = [(0.477, 0.02, 0.0)] * 4
        act = C.decide(st, 1.2, 0.481, 0.02, 0.0, 0.0, True, True, frame_id=9)
        self.assertEqual(act[0], 'done')
        self.assertAlmostEqual(st.done_range, 0.478, places=3)   # mean of the five rest fits
