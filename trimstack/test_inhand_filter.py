"""Amendment 4f filter: rule, boundaries, and causality (no future frame can change an earlier output)."""
import unittest
import numpy as np
from scipy.spatial.transform import Rotation
from .inhand_filter import WindowFilter, filter_sequence, chordal_mean, K, W_S, M, S_MM


def pose(t_mm, rv=(0., 0., 0.)):
    T = np.eye(4)
    T[:3, :3] = Rotation.from_rotvec(rv).as_matrix()
    T[:3, 3] = np.asarray(t_mm, float) / 1000.
    return T


class TestWindowFilter(unittest.TestCase):
    def test_pre_registered_values(self):
        self.assertEqual((K, W_S, M, S_MM), (5, 0.5, 3, 10.5))

    def test_median_rejects_single_outlier(self):
        f = WindowFilter()
        base = [pose([1., 2., 3.]), pose([1.2, 2., 3.]), pose([1., 2.1, 3.])]
        out = None
        for i, T in enumerate(base):
            out = f.update(0.1 * i, T)
        self.assertIsNotNone(out)
        # a single 5 mm outlier in a window of 5 is removed by the component-wise median
        f2 = WindowFilter()
        seq = [pose([0., 0., 0.]), pose([0.2, 0., 0.]), pose([0., 0.2, 0.]), pose([5., 5., 5.]), pose([0., 0., 0.2])]
        res = None
        for i, T in enumerate(seq):
            res = f2.update(0.1 * i, T)
        self.assertIsNotNone(res)
        self.assertLess(np.linalg.norm(res['T'][:3, 3]) * 1000., 1.0)

    def test_refuses_below_min_frames(self):
        f = WindowFilter()
        self.assertIsNone(f.update(0.0, pose([0, 0, 0])))
        self.assertIsNone(f.update(0.1, pose([0, 0, 0])))
        self.assertIsNotNone(f.update(0.2, pose([0, 0, 0])))

    def test_refuses_refused_current_frame(self):
        f = WindowFilter()
        for i in range(3):
            f.update(0.1 * i, pose([0, 0, 0]))
        self.assertIsNone(f.update(0.3, None))

    def test_refuses_on_spread(self):
        f = WindowFilter()
        out = None
        for i, x in enumerate([0., 0., 0., 0.]):
            out = f.update(0.1 * i, pose([x, 0., 0.]))
        self.assertIsNotNone(out)
        f2 = WindowFilter()
        out = None
        for i, x in enumerate([0., 0., 10.]):    # median 0, spread 10 mm <= 10.5 mm -> accepted
            out = f2.update(0.1 * i, pose([x, 0., 0.]))
        self.assertIsNotNone(out)
        f4 = WindowFilter()
        out = None
        for i, x in enumerate([0., 0., 12.]):    # median 0, spread 12 mm > 10.5 mm -> refused
            out = f4.update(0.1 * i, pose([x, 0., 0.]))
        self.assertIsNone(out)
        f3 = WindowFilter()
        out = None
        for i, x in enumerate([0., 0., 0., 30.]):  # median 0, spread 30 mm > 10.5 mm -> refused
            out = f3.update(0.1 * i, pose([x, 0., 0.]))
        self.assertIsNone(out)

    def test_window_time_boundary_is_exclusive(self):
        f = WindowFilter(min_frames=1)
        f.update(0.0, pose([100., 0., 0.]))
        out = f.update(0.5, pose([0., 0., 0.]))   # frame at t=0 is exactly W old, so it is excluded
        self.assertEqual(out['n'], 1)
        self.assertLess(np.linalg.norm(out['T'][:3, 3]), 1e-9)

    def test_count_cap(self):
        f = WindowFilter(window_s=10.0)
        out = None
        for i in range(8):
            out = f.update(0.1 * i, pose([0., 0., 0.]))
        self.assertEqual(out['n'], K)

    def test_chordal_mean_of_identical_rotations(self):
        R = Rotation.from_rotvec([0.1, -0.2, 0.3]).as_matrix()
        self.assertTrue(np.allclose(chordal_mean([R, R, R]), R, atol=1e-9))

    def test_mean_of_different_rotations_and_det_branch(self):
        R1 = Rotation.from_rotvec([0., 0., 0.2]).as_matrix()
        R2 = Rotation.from_rotvec([0., 0., -0.2]).as_matrix()
        self.assertTrue(np.allclose(chordal_mean([R1, R2]), np.eye(3), atol=1e-9))
        Rf = np.diag([1., 1., -1.])   # improper input: output must still be a proper rotation
        out = chordal_mean([np.eye(3), Rf])
        self.assertAlmostEqual(np.linalg.det(out), 1.0, places=9)

    def test_refused_frames_inside_window_are_excluded(self):
        f = WindowFilter(min_frames=3)
        f.update(0.0, pose([0, 0, 0]))
        f.update(0.1, None)
        f.update(0.2, pose([0, 0, 0]))
        out = f.update(0.3, pose([0, 0, 0]))
        self.assertEqual(out['n'], 3)

    def test_time_gap_leaves_too_few_frames(self):
        f = WindowFilter(min_frames=3)
        f.update(0.0, pose([0, 0, 0]))
        f.update(0.1, pose([0, 0, 0]))
        self.assertIsNone(f.update(2.0, pose([0, 0, 0])))   # earlier frames out of the 0.5 s window

    def test_causal_no_future_influence(self):
        rng = np.random.default_rng(0)
        n = 40
        times = [0.1 * i for i in range(n)]
        ests = []
        for i in range(n):
            if rng.uniform() < 0.1:
                ests.append(None)
            else:
                ests.append(pose(rng.normal(0, 1.0, 3) + [0.5 * i, 0., 0.], rng.normal(0, 0.01, 3)))
        full = filter_sequence(times, ests)
        for cut in (5, 17, 30):
            # replace everything after the cut with hostile values; outputs up to the cut must not change
            alt = list(ests[:cut]) + [pose([1e4, 1e4, 1e4]) if i % 2 else None for i in range(n - cut)]
            changed = filter_sequence(times, alt)
            prefix = filter_sequence(times[:cut], ests[:cut])
            for i in range(cut):
                a, b, c = full[i], changed[i], prefix[i]
                if a is None or b is None or c is None:
                    self.assertTrue(a is None and b is None and c is None, i)
                else:
                    self.assertTrue(np.array_equal(a['T'], b['T']), i)
                    self.assertTrue(np.array_equal(a['T'], c['T']), i)
                    self.assertEqual(a['n'], c['n'])

    def test_streaming_matches_batch(self):
        rng = np.random.default_rng(1)
        times = [0.1 * i for i in range(30)]
        ests = [None if rng.uniform() < 0.2 else pose(rng.normal(0, 1, 3)) for _ in range(30)]
        batch = filter_sequence(times, ests)
        f = WindowFilter()
        stream = [f.update(t, T) for t, T in zip(times, ests)]
        for a, b in zip(batch, stream):
            self.assertEqual(a is None, b is None)
            if a is not None:
                self.assertTrue(np.array_equal(a['T'], b['T']))

    def test_rejects_out_of_order_frames(self):
        f = WindowFilter()
        f.update(0.2, pose([0, 0, 0]))
        with self.assertRaises(ValueError):
            f.update(0.1, pose([0, 0, 0]))
        with self.assertRaises(ValueError):
            f.update(0.2, pose([0, 0, 0]))   # duplicate timestamp is rejected

    def test_no_truth_or_evaluator_inputs(self):
        import inspect
        import trimstack.inhand_filter as mod
        src = inspect.getsource(mod)
        for bad in ('in_hand_truth', 'truth_t_m', 'truth_R', 'trajectory', 'hold/', 'depth', 'import mujoco'):
            self.assertNotIn(bad, src)


if __name__ == '__main__':
    unittest.main()
