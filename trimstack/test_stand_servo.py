"""Unit tests for trimstack/stand_servo.py (NOTES 39bo). No simulator: run with python -B -m trimstack.test_stand_servo."""
import math
import unittest
import numpy as np

from trimstack import stand_servo as S


def quat_z(yaw):
    return [math.cos(yaw / 2), 0., 0., math.sin(yaw / 2)]


class TestPolicy(unittest.TestCase):
    def test_turn_first_then_lateral_then_forward(self):
        pol = S.ServoPolicy(-0.45, 0.0725, 0.)
        # yaw error and lateral error both present: the turn comes first
        p = S.Pose(x=-0.525, y=0.0725 + 0.05, yaw=math.radians(10.), age=0.1, ok=True)
        kind, amt = pol.decide(p)
        self.assertEqual(kind, 'turn')
        self.assertAlmostEqual(amt, -math.radians(10.), places=6)
        # yaw within tolerance: lateral next
        p = S.Pose(x=-0.525, y=0.0725 + 0.05, yaw=0., age=0.1, ok=True)
        self.assertEqual(pol.decide(p)[0], 'lateral')
        # lateral within tolerance: forward last
        p = S.Pose(x=-0.525, y=0.0725, yaw=0., age=0.1, ok=True)
        kind, amt = pol.decide(p)
        self.assertEqual(kind, 'forward')
        self.assertAlmostEqual(amt, 0.075, places=6)

    def test_done_inside_tolerance_and_back(self):
        pol = S.ServoPolicy(-0.45, 0.0725, 0.)
        p = S.Pose(x=-0.45 + 0.01, y=0.0725 - 0.01, yaw=math.radians(1.), age=0.1, ok=True)
        self.assertEqual(pol.decide(p)[0], 'done')
        p = S.Pose(x=-0.45 + 0.05, y=0.0725, yaw=0., age=0.1, ok=True)     # past the stand: step back
        self.assertEqual(pol.decide(p)[0], 'back')

    def test_refuses_stale_or_missing(self):
        pol = S.ServoPolicy(-0.45, 0.0725, 0.)
        self.assertEqual(pol.decide(S.Pose())[0], 'refuse')
        self.assertEqual(pol.decide(S.Pose(x=-0.5, y=0.07, yaw=0., age=0.5, ok=True))[0], 'refuse')

    def test_turn_and_lateral_clipped(self):
        pol = S.ServoPolicy(-0.45, 0.0725, 0.)
        kind, amt = pol.decide(S.Pose(x=-0.45, y=0.0725, yaw=math.radians(-40.), age=0., ok=True))
        self.assertEqual(kind, 'turn')
        self.assertAlmostEqual(amt, S.TURN_CLIP_RAD, places=6)
        kind, amt = pol.decide(S.Pose(x=-0.45, y=0.0725 - 0.2, yaw=0., age=0., ok=True))
        self.assertEqual(kind, 'lateral')
        self.assertAlmostEqual(amt, S.LAT_CLIP_M, places=6)


class TestClearance(unittest.TestCase):
    def test_stand_off_has_room_for_lateral_move(self):
        p = S.Pose(x=-0.525, y=0.0, yaw=0., age=0., ok=True)
        ok, left = S.clearance_guard(p, 'lateral', 0.06, -0.45)
        self.assertTrue(ok)
        self.assertGreater(left, 15.)

    def test_forward_to_stand_keeps_margin_and_overshoot_is_refused(self):
        p = S.Pose(x=-0.525, y=0.0, yaw=0., age=0., ok=True)
        ok, left = S.clearance_guard(p, 'forward', 0.075, -0.45)
        self.assertTrue(ok)                      # 97 mm predicted, 75 mm worst case, 22 mm left
        self.assertAlmostEqual(left, 22.2, places=1)
        p2 = S.Pose(x=-0.45 + 0.01, y=0.0, yaw=0., age=0., ok=True)     # 11 mm past the stand: predicted 11 mm
        ok2, left2 = S.clearance_guard(p2, 'forward', 0.02, -0.45)
        self.assertFalse(ok2)
        self.assertLess(left2, 15.)

    def test_turn_term_uses_hand_lever(self):
        p = S.Pose(x=-0.525, y=0.0, yaw=0., age=0., ok=True)
        ok, left = S.clearance_guard(p, 'turn', math.radians(10.), -0.45)
        base = 22.2 + 75.
        self.assertAlmostEqual(left, base - 1e3 * S.LEVER_M * math.radians(10.), places=3)


class TestSources(unittest.TestCase):
    def test_oracle_latency_staleness_and_noise_bounds(self):
        src = S.OracleNoisePose((.030, .060, math.radians(8.)), seed=9312)
        self.assertFalse(src.pose(0.5).ok)                      # nothing sampled yet
        t = 0.
        base7 = np.array([-0.5, 0.07, 0.78, *quat_z(0.)])
        while t < 2.0:
            src.tick(t, base7)
            t = round(t + 0.1, 3)
        p = src.pose(2.0)
        self.assertTrue(p.ok)
        self.assertGreaterEqual(p.age, src.latency - 1e-9)
        self.assertLessEqual(p.age, src.latency + 0.1 + 1e-9)
        self.assertLessEqual(abs(p.x - (-0.5)), 0.060 + 1e-12)
        self.assertLessEqual(abs(p.y - 0.07), 0.030 + 1e-12)
        self.assertLessEqual(abs(p.yaw), math.radians(8.) + 1e-12)

    def test_oracle_refuses_stale(self):
        src = S.OracleNoisePose((.03, .06, .1), seed=1)
        src.tick(0.0, np.array([0., 0., 0., 1., 0., 0., 0.]))
        self.assertFalse(src.pose(1.0).ok)          # sample at 0.0 is 1.0 s old: refused

    def test_oracle_is_seeded_and_separate(self):
        a = S.OracleNoisePose((.03, .06, .1), seed=7)
        b = S.OracleNoisePose((.03, .06, .1), seed=7)
        for i in range(5):
            a.tick(0.1 * i, np.array([0., 0., 0., 1., 0., 0., 0.]))
            b.tick(0.1 * i, np.array([0., 0., 0., 1., 0., 0., 0.]))
        self.assertEqual(a.hist, b.hist)

    def test_stub_always_refuses(self):
        self.assertFalse(S.HeadCamStub().pose(1.0).ok)

    def test_leg_odometry_relative_to_reference(self):
        class Sk:
            mode = 'moving'
            p = np.array([10.0, 5.0])
            yaw_u = 0.0
        sk = Sk()
        src = S.LegOdometryPose(sk, (-0.525, 0.0725), lambda: 0.)
        sk.p = np.array([10.10, 5.02])
        p = src.pose(0.)
        self.assertTrue(p.ok)
        self.assertAlmostEqual(p.x, -0.425, places=9)
        self.assertAlmostEqual(p.y, 0.0925, places=9)
        sk.mode = 'failed'
        self.assertFalse(src.pose(0.).ok)


if __name__ == '__main__':
    unittest.main()
