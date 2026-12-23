"""TRIM_ONE_CLOSEOUT navigation hooks: fit compensation to the current time and the command history (stub objects).
Flag-off: the module-level helpers are not called (checked by the dock suites)."""
import math
import types
import unittest

from trimstack import navigation as nav


def stub(t, hist=None, yaw=0.0):
    return types.SimpleNamespace(t=t, _co_hist=list(hist or []), _co_last_t=None, _co_yaw=yaw,
                                 range=None, y=None)


class FitCompensation(unittest.TestCase):
    def test_fit_taken_100_ms_ago_is_brought_to_now(self):
        app = stub(0.2, hist=[(0.1, 0.1, 0.28, 0.0, 0.0), (0.2, 0.1, 0.28, 0.0, 0.0)])
        nav.co_apply_fit(app, 0.50, -0.150, frame_s=0.1)
        self.assertAlmostEqual(app.range, 0.50 - 0.28 * 0.1, places=6)
        self.assertAlmostEqual(app.y, -0.150, places=9)

    def test_known_pose_lateral_is_the_navigation_frame(self):
        # known pose: post at world -0.150, pelvis lateral y_world, fit edge gives y directly (item 3: one conversion)
        app = stub(1.0, hist=[(1.0, 0.1, 0.0, 0.02, 0.0)])
        nav.co_apply_fit(app, 0.40, -0.170, frame_s=0.9)
        self.assertAlmostEqual(app.y, -0.170 + 0.02 * 0.1, places=9)     # 0.1 s of 0.02 m/s sideways


class CommandHistory(unittest.TestCase):
    def test_record_uses_the_interval_between_commands(self):
        app = stub(0.0)
        app.t = 0.1
        nav.co_record_command(app, (0.28, 0.0, 0.0))
        app.t = 0.25
        nav.co_record_command(app, (0.20, 0.0, 0.05))
        # the entry at 0.25 is the command active from 0.10 (sent 0.28): it covers (0.10, 0.25]
        self.assertAlmostEqual(app._co_hist[-1][1], 0.15, places=9)
        self.assertEqual(app._co_hist[-1][0], 0.25)
        self.assertEqual(app._co_hist[-1][2], 0.28)

    def test_history_is_pruned(self):
        app = stub(0.0)
        for k in range(1, 40):
            app.t = 0.1 * k
            nav.co_record_command(app, (0.28, 0.0, 0.0))
        self.assertTrue(all(h[0] >= app.t - 1.0 for h in app._co_hist))


if __name__ == '__main__':
    unittest.main()
