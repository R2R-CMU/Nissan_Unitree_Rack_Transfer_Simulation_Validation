"""Tests of the multi-frame vote for the first head estimate (dev flag observe_frames, default 1 = off; NOTES 55.17,
55.17a). They call the real first_vote functions and the real policy.settings_for."""
import unittest

import numpy as np
from scipy.spatial.transform import Rotation

from . import first_vote as FV
from .policy import drop_vote_leftover, settings_for
from .policy import Sample, Controller


def pose(t=(0., 0., 0.), rot_deg=(0., 0., 0.)):
    A = np.eye(4)
    A[:3, :3] = Rotation.from_rotvec(np.radians(rot_deg)).as_matrix()
    A[:3, 3] = t
    return A


class FirstVoteTest(unittest.TestCase):
    def test_ticks_are_100_ms_apart_and_group_one_is_first(self):
        self.assertEqual(FV.vote_ticks(650, 1), [650])
        t = FV.vote_ticks(650, 5)
        self.assertEqual(len(t), 10)
        self.assertEqual(t[0], 650)
        self.assertTrue(all(b - a == 100 for a, b in zip(t, t[1:])))
        with self.assertRaises(ValueError):
            FV.vote_ticks(650, 10)

    def test_relative_rotation_is_the_angle_between_poses_not_a_difference_of_errors(self):
        # Two rotations 1.4 deg about z from the identity, in opposite directions: their relative angle is 2.8 deg.
        a = pose(rot_deg=(0, 0, 1.4))
        b = pose(rot_deg=(0, 0, -1.4))
        self.assertAlmostEqual(FV.rot_deg(a, b), 2.8, places=6)

    def test_majority_of_good_frames_is_decided_and_wrong_frames_excluded(self):
        good = [pose(t=(0.001 * k, 0, 0)) for k in range(3)]
        wrong = [pose(rot_deg=(0, 0, 4.0)), pose(rot_deg=(0, 0, 4.1))]
        d = FV.decide(good + wrong, 5)
        self.assertTrue(d['decided'])
        self.assertEqual(d['size'], 3)
        self.assertEqual(sorted(d['members']), [0, 1, 2])
        self.assertLess(d['index'], 3)
        self.assertLessEqual(d['spread_rot_deg'], FV.ROT_LIM_DEG)

    def test_two_of_five_is_not_a_strict_majority(self):
        good = [pose(), pose(t=(0.001, 0, 0))]
        d = FV.decide(good + [None, pose(rot_deg=(0, 0, 4.0)), pose(rot_deg=(0, 0, 4.0))], 5)
        self.assertFalse(d['decided'])
        self.assertEqual(d['reason'], 'vote: no majority')

    def test_no_accepted_frame_is_refused(self):
        d = FV.decide([None] * 5, 5)
        self.assertFalse(d['decided'])
        self.assertEqual(d['reason'], 'vote: no accepted frame')

    def test_clique_does_not_chain(self):
        # A and C are 1.5 * ROT limit apart; B is compatible with both. The clique must not contain all three.
        A = pose()
        B = pose(rot_deg=(0, 0, .9 * FV.ROT_LIM_DEG))
        C = pose(rot_deg=(0, 0, 1.8 * FV.ROT_LIM_DEG))
        d = FV.decide([A, B, C, C, C], 5)
        for i in d['members']:
            for j in d['members']:
                self.assertTrue(FV.compatible([A, B, C, C, C][i], [A, B, C, C, C][j]))

    def test_mean_is_primary_and_medoid_is_a_member(self):
        frames = [pose(t=(0.002, 0.004, 0.0)), pose(t=(0.004, 0.002, 0.0)), pose(t=(0.003, 0.003, 0.0)),
                  pose(t=(0.003, 0.003, 0.0)), pose(t=(0.003, 0.003, 0.0))]
        d = FV.decide(frames, 5)
        self.assertTrue(d['decided'])
        np.testing.assert_allclose(d['mean'][:3, 3], [0.003, 0.003, 0.0], atol=1e-9)
        self.assertIn(d['index'], d['members'])

    def test_settings_for_records_the_flag_only_when_set(self):
        off = settings_for({})
        self.assertNotIn('observe_frames', off)
        on = settings_for({'observe_frames': 5})
        self.assertEqual(on['observe_frames'], 5)
        with self.assertRaises(ValueError):
            settings_for({'observe_frames': 12})


    def test_spread_is_the_largest_pairwise_distance_not_per_axis_maxima(self):
        # (0,0), (11,0), (5.5,9.5) mm: all pairs within 12 mm, but per-axis maxima would give a norm of about 14.5 mm.
        P = [pose(t=(0, 0, 0)), pose(t=(.011, 0, 0)), pose(t=(.0055, .0095, 0))]
        d = FV.decide(P, 3)
        self.assertTrue(d['decided'])
        self.assertAlmostEqual(d['spread_trans_mm'], 11.0, places=2)

    def test_leftover_vote_frame_loses_its_images_and_nothing_else(self):
        s = Sample(t=1.05, joints=np.zeros(43), rates=np.zeros(43), gyro=np.zeros(3), accel=np.zeros(3),
                   rgb=np.zeros((4, 4, 3), np.uint8), depth=np.zeros((4, 4), np.float32), frame_s=1.05, tactile=np.zeros(2))
        out = drop_vote_leftover(s)
        self.assertIsNone(out.rgb)
        self.assertIsNone(out.depth)
        self.assertEqual(out.t, 1.05)
        self.assertIsNotNone(s.rgb)            # the original sample is not changed

    def test_only_vote_tick_samples_after_the_decision_are_stripped(self):
        from types import SimpleNamespace as NS
        img = lambda t: Sample(t=t, joints=np.zeros(43), rates=np.zeros(43), gyro=np.zeros(3), accel=np.zeros(3),
                               rgb=np.zeros((4, 4, 3), np.uint8), depth=np.zeros((4, 4), np.float32), frame_s=t, tactile=np.zeros(2))
        c = NS(observe_frames=5, _frames=[(img(22.802), None)], _vote_done=None)
        leftover = Controller._is_vote_leftover
        self.assertFalse(leftover(c, img(23.202)))          # not decided yet
        c._vote_done = ('ref', {})
        self.assertTrue(leftover(c, img(23.202)))           # vote tick 4 of 10, after the decision
        self.assertTrue(leftover(c, img(23.702)))           # vote tick 9
        self.assertTrue(leftover(c, img(23.302)))           # tick 5
        self.assertFalse(leftover(c, img(24.402)))          # the exit check or a later sample: not a vote tick
        self.assertFalse(leftover(c, img(22.850)))          # off the tick grid

    def test_vote_step_runs_the_real_decision_path(self):
        # Regression for a NameError (FV not imported) that the unit tests missed: drive the real _vote_step with a
        # stubbed estimator and check the decision, the group-2 path and the no-majority refusal.
        from types import SimpleNamespace as NS
        from unittest import mock
        import trimstack.policy as P
        def frame(t):
            return NS(t=t, rgb=None, depth=None, frame_s=t)
        def spec(p):
            return {'T_camera_rack': np.eye(4), 'frame_s': p}
        def run(poses_by_call, n=5):
            calls = iter(poses_by_call)
            def fake_estimate(rgb, depth, sp):
                T = next(calls)
                return {'ok': T is not None, 'reason': '' if T is not None else 'refused', 'T_camera_part': T}
            c = NS(observe_frames=n, _frames=[], info={}, _vote_done=None)
            out = None
            with mock.patch.object(P, 'estimate', side_effect=fake_estimate):
                for j in range(2 * n):
                    out = Controller._vote_step(c, frame(j * .1), spec(j))
                    if out is not None:
                        break
            return out, c
        good = np.eye(4)
        good2 = np.eye(4); good2[0, 3] = .001
        # group 1 majority: 5 valid frames, all compatible
        out, c = run([good, good2, good, good2, good])
        self.assertIsNotNone(out)
        self.assertTrue(c.info['vote'][0]['decided'])
        # group 2 majority: group 1 has 3 invalid (2 valid, no majority), group 2 has 5 valid
        out, c = run([None, None, None, good, good, good, good, good, good, good])
        self.assertIsNotNone(out)
        self.assertEqual(len(c.info['vote']), 2)
        self.assertFalse(c.info['vote'][0]['decided'])
        self.assertTrue(c.info['vote'][1]['decided'])
        # no majority in either group: refused after 2N frames
        out, c = run([None] * 10)
        self.assertFalse(out[1]['ok'])
        self.assertEqual(out[1]['reason'], 'vote: no majority')


    def test_refused_combinations_raise(self):
        with self.assertRaises(ValueError):
            settings_for({'observe_frames': 5, 'depth': False})
        with self.assertRaises(ValueError):
            settings_for({'observe_frames': 5, 'walk': True})
        with self.assertRaises(ValueError):
            settings_for({'observe_frames': 5, 'relook': True, 'relook_max': 1})


if __name__ == '__main__':
    unittest.main()
