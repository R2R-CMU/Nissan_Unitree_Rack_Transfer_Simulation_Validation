"""Unit tests for trimstack/raised_inhand.py (development). No simulator, no store: the estimator is replaced by a fake
where geometry is not the point. The leakage tests check the module's imports, its signature, and what the estimator
receives at run time.
"""
import ast
import inspect
import unittest
from pathlib import Path
from unittest import mock

import numpy as np
from scipy.spatial.transform import Rotation

from . import raised_inhand as ri

MODULE = Path(__file__).resolve().parent / 'raised_inhand.py'
FORBIDDEN_NAMES = ('sim', 'truth', 'contact', 'seg', 'part_pose', 'qpos', 'state', 'mujoco', 'engine', 'bench')
FORBIDDEN_IMPORTS = ('engine', 'navigation', 'reestimate', 'insert_bench', 'policy', 'mujoco', 'bench', 'sim',
                     'vision', 'unloaded_dock', 'part_loss')


def _pose(t_mm=(0., 0., 0.), rot_deg=(0., 0., 0.)):
    T = np.eye(4)
    T[:3, :3] = Rotation.from_rotvec(np.radians(rot_deg)).as_matrix()
    T[:3, 3] = np.asarray(t_mm, float) * 1e-3
    return T


def _frame(t, value=0.):
    return (t, np.full(ri.FRAME_HW, value, np.float32), np.zeros(43))


def _calib():
    return dict(X=_pose((40., 0., 0.), (0., 90., 0.)), cov=np.eye(6) * 1e-8)


class FakeEstimator:
    """Stands in for inhand.estimate_in_hand. Returns the scripted result per call and records the arguments."""

    def __init__(self, results):
        self.results = list(results)
        self.calls = []

    def __call__(self, root, cam, depth, joints, prior, path, age_s, extrinsic_error=None, calibration=None,
                 selection=None, fast=False):
        self.calls.append(dict(root=root, cam=cam, depth=depth, joints=joints, prior=prior, path=path, age_s=age_s,
                               calibration=calibration, selection=selection, extrinsic_error=extrinsic_error))
        r = self.results.pop(0)
        if r.get('ok'):
            return dict(ok=True, reason='registered', T_wrist_part=r['T'].tolist(), covariance=np.eye(6).tolist(),
                        sigma_t_mm=[1, 1, 1], sigma_r_deg=[0.1, 0.1, 0.1])
        return dict(ok=False, reason=r['reason'], T_wrist_part=None, covariance=None)


class RaisedInhandTests(unittest.TestCase):
    def setUp(self):
        self.prior = _pose((10., -5., 780.), (0., 0., 10.))
        self.cad = '/nonexistent/part.stl'          # the fake estimator never reads it
        self.root = '/nonexistent/wrist_root'

    def _run(self, results, frames=None, now_s=None):
        fake = FakeEstimator(results)
        frames = frames if frames is not None else [_frame(10.0 + 0.04 * i) for i in range(len(results))]
        with mock.patch('trimstack.inhand.estimate_in_hand', fake):
            out = ri.estimate(self.root, frames, self.prior, _calib(), self.cad, now_s=now_s)
        return out, fake

    def test_no_frames_refused(self):
        out, fake = self._run([], frames=[])
        self.assertFalse(out['ok'])
        self.assertEqual(out['reason'], 'no frames')
        self.assertEqual(fake.calls, [])

    def test_bad_prior_and_calibration_refused(self):
        out = ri.estimate(self.root, [_frame(1.0)], np.eye(3), _calib(), self.cad)
        self.assertEqual(out['reason'], 'bad prior')
        out = ri.estimate(self.root, [_frame(1.0)], self.prior, None, self.cad)
        self.assertEqual(out['reason'], 'no calibration')
        out = ri.estimate(self.root, [_frame(1.0)], self.prior, dict(X=np.eye(3), cov=np.eye(6)), self.cad)
        self.assertEqual(out['reason'], 'bad calibration')

    def test_estimator_refusal_reason_is_returned_and_no_pose(self):
        out, fake = self._run([dict(reason='low explanation')] * 3)
        self.assertFalse(out['ok'])
        self.assertIsNone(out['pose'])
        self.assertEqual(out['reason'], 'low explanation')
        self.assertEqual(out['frame_reasons'], ['low explanation'] * 3)
        self.assertEqual(len(fake.calls), 3)

    def test_accepted_frames_fused_with_covariance_split(self):
        base = _pose((10.4, -5.2, 780.3), (0.05, -0.02, 10.1))
        jitter = [_pose((0.5, 0., 0.)), _pose((-0.5, 0.3, 0.)), _pose((0., -0.3, 0.5))]
        results = [dict(ok=True, T=j @ base) for j in jitter]      # translation-only jitter, applied in the world-side frame
        out, _ = self._run(results)
        self.assertTrue(out['ok'])
        self.assertEqual(out['n_accepted'], 3)
        self.assertEqual(out['n_frames'], 3)
        self.assertAlmostEqual(out['time_s'], 10.0 + 0.04 * 2, places=6)
        np.testing.assert_allclose(np.asarray(out['pose'])[:3, 3], base[:3, 3] + np.mean([j[:3, 3] for j in jitter], axis=0), atol=2e-4)
        np.testing.assert_allclose(np.asarray(out['pose'])[:3, :3], base[:3, :3], atol=1e-6)
        self.assertLessEqual(out['spread']['mm'], ri.AGREE_MM)
        np.testing.assert_allclose(np.asarray(out['covariance_fused']), np.asarray(out['covariance_single']) / 3.)
        self.assertGreater(out['prior_offset_mm'], 0.)

    def test_disagreeing_frames_refused(self):
        a = _pose((0., 0., 0.))
        b = _pose((12., 0., 0.))
        out, _ = self._run([dict(ok=True, T=a), dict(ok=True, T=b)])
        self.assertFalse(out['ok'])
        self.assertEqual(out['reason'], 'frames_disagree')
        self.assertIsNone(out['pose'])
        self.assertGreater(out['spread']['mm'], ri.AGREE_MM)

    def test_one_accepted_of_several_is_used_alone(self):
        T = _pose((3., 1., 0.))
        out, _ = self._run([dict(reason='no_match'), dict(ok=True, T=T), dict(reason='weak covariance')])
        self.assertTrue(out['ok'])
        self.assertEqual(out['n_accepted'], 1)
        np.testing.assert_allclose(np.asarray(out['pose']), T, atol=1e-8)
        self.assertEqual(out['frame_reasons'], ['no_match', 'registered', 'weak covariance'])

    def test_only_newest_frames_used(self):
        results = [dict(ok=True, T=_pose())] * 7
        frames = [_frame(10.0 + 0.04 * i) for i in range(7)]
        out, fake = self._run(results, frames=frames)
        self.assertEqual(len(fake.calls), ri.MAX_FRAMES)
        self.assertEqual(out['n_frames'], ri.MAX_FRAMES)
        self.assertAlmostEqual(fake.calls[0]['age_s'], 0.12, places=6)   # oldest kept frame, measured from the newest
        self.assertLess(fake.calls[0]['age_s'], 0.15)                    # inside the estimator's frame-age limit

    def test_pairwise_outlier_refused_even_when_mean_is_close(self):
        a, b, c = _pose((0., 0., 0.)), _pose((0., 0., 0.)), _pose((8., 0., 0.))
        out, _ = self._run([dict(ok=True, T=a), dict(ok=True, T=b), dict(ok=True, T=c)])
        self.assertEqual(out['reason'], 'frames_disagree')
        self.assertGreater(out['spread']['mm'], ri.AGREE_MM - 1.0)

    def test_rotation_disagreement_refused(self):
        a = _pose((0., 0., 0.))
        b = _pose((0., 0., 0.), (0., 0., 5.))
        out, _ = self._run([dict(ok=True, T=a), dict(ok=True, T=b)])
        self.assertEqual(out['reason'], 'frames_disagree')
        self.assertGreater(out['spread']['deg'], ri.AGREE_DEG)

    def test_calibration_cov_none_refused(self):
        out = ri.estimate(self.root, [_frame(1.0)], self.prior, dict(X=_calib()['X'], cov=None), self.cad)
        self.assertEqual(out['reason'], 'no calibration')

    def test_non_finite_calibration_refused(self):
        X = _calib()['X'].copy()
        X[0, 3] = np.nan
        out = ri.estimate(self.root, [_frame(1.0)], self.prior, dict(X=X, cov=np.eye(6)), self.cad)
        self.assertEqual(out['reason'], 'bad calibration')

    def test_non_increasing_times_refused(self):
        out = ri.estimate(self.root, [_frame(1.0), _frame(1.0)], self.prior, _calib(), self.cad)
        self.assertEqual(out['reason'], 'frame times not increasing')

    def test_bad_joints_skipped(self):
        frames = [(10.0, np.zeros(ri.FRAME_HW, np.float32), np.zeros(42)), _frame(10.04)]
        out, fake = self._run([dict(ok=True, T=_pose())], frames=frames)
        self.assertEqual(len(fake.calls), 1)
        self.assertEqual(out['frame_reasons'], ['bad joints', 'registered'])

    def test_bad_depth_shape_skipped_not_estimated(self):
        frames = [(10.0, np.zeros((10, 10), np.float32), np.zeros(43)), _frame(10.04)]
        out, fake = self._run([dict(ok=True, T=_pose())], frames=frames)
        self.assertEqual(len(fake.calls), 1)
        self.assertEqual(out['frame_reasons'], ['bad depth shape', 'registered'])
        self.assertTrue(out['ok'])

    def test_estimator_arguments_and_age(self):
        out, fake = self._run([dict(ok=True, T=_pose())], frames=[_frame(10.0)], now_s=10.05)
        call = fake.calls[0]
        self.assertEqual(call['selection'], '4l')
        self.assertEqual(call['cam'], 'wrist_cam')
        self.assertAlmostEqual(call['age_s'], 0.05, places=9)
        self.assertEqual(call['path'], self.cad)
        self.assertEqual(call['root'], self.root)
        np.testing.assert_allclose(call['prior'], self.prior)

    def test_leakage_signature_has_no_simulator_or_truth_inputs(self):
        names = list(inspect.signature(ri.estimate).parameters)
        self.assertEqual(names, ['vroot', 'frames', 'prior', 'calibration', 'cad_file', 'now_s', 'max_frames'])
        for n in names:
            for bad in FORBIDDEN_NAMES:
                self.assertNotIn(bad, n, 'parameter %s looks like simulator or truth input' % n)

    def test_leakage_imports_are_sensor_only(self):
        tree = ast.parse(MODULE.read_text())
        tokens, relative = set(), set()
        for node in ast.walk(tree):
            if isinstance(node, ast.Import):
                for a in node.names:
                    tokens.update(a.name.split('.'))
            elif isinstance(node, ast.ImportFrom):
                if node.level:
                    relative.update(a.name for a in node.names)
                    if node.module:
                        relative.add(node.module)
                else:
                    tokens.update((node.module or '').split('.'))
                    tokens.update(a.name for a in node.names)
        self.assertEqual(sorted(relative), ['inhand'], 'the only package import must be inhand')
        self.assertEqual(sorted(tokens & set(FORBIDDEN_IMPORTS)), [], 'simulator or bench import in raised_inhand')
        self.assertTrue(tokens <= {'numpy', 'scipy', 'spatial', 'transform', 'Rotation'}, 'unexpected imports: %s' % sorted(tokens))

    def test_leakage_runtime_estimator_receives_only_sensor_inputs(self):
        results = [dict(ok=True, T=_pose())]
        fake = FakeEstimator(results)
        calib = _calib()
        with mock.patch('trimstack.inhand.estimate_in_hand', fake):
            ri.estimate(self.root, [_frame(10.0)], self.prior, calib, self.cad)
        call = fake.calls[0]
        self.assertEqual(set(call['calibration'].keys()), {'X', 'cov'})
        self.assertIsNone(call['extrinsic_error'])
        self.assertEqual(set(call.keys()), {'root', 'cam', 'depth', 'joints', 'prior', 'path', 'age_s', 'calibration',
                                            'selection', 'extrinsic_error'})
        # values passed through unchanged (no substitution inside the module)
        np.testing.assert_array_equal(call['depth'], np.zeros(ri.FRAME_HW, np.float32))
        np.testing.assert_array_equal(call['joints'], np.zeros(43))
        np.testing.assert_allclose(call['prior'], self.prior)
        np.testing.assert_allclose(call['calibration']['X'], calib['X'])
        self.assertIs(call['calibration']['cov'], calib['cov'])
        self.assertEqual(call['path'], self.cad)
        self.assertIsInstance(call['age_s'], float)


class SettleHookTests(unittest.TestCase):
    def test_default_off_returns_none_without_estimator_call(self):
        fake = FakeEstimator([])
        with mock.patch('trimstack.inhand.estimate_in_hand', fake):
            out = ri.settle_hook(None, '/x', [_frame(1.0)], np.eye(4), _calib(), '/c.stl')
            out2 = ri.settle_hook('off', '/x', [_frame(1.0)], np.eye(4), _calib(), '/c.stl')
        self.assertIsNone(out)
        self.assertIsNone(out2)
        self.assertEqual(fake.calls, [])

    def test_wrist_option_calls_the_estimate_with_all_inputs(self):
        fake = FakeEstimator([dict(ok=True, T=_pose())])
        prior = _pose((10., 0., 0.))
        calib = _calib()
        with mock.patch('trimstack.inhand.estimate_in_hand', fake):
            out = ri.settle_hook('wrist', '/x', [_frame(1.0)], prior, calib, '/c.stl', now_s=1.05)
        self.assertTrue(out['ok'])
        self.assertEqual(len(fake.calls), 1)
        call = fake.calls[0]
        self.assertEqual(call['selection'], '4l')
        self.assertEqual(call['root'], '/x')
        self.assertEqual(call['path'], '/c.stl')
        self.assertAlmostEqual(call['age_s'], 0.05, places=9)     # now_s reaches the frame-age gate
        np.testing.assert_allclose(call['prior'], prior)
        self.assertIs(call['calibration'], calib)

    def test_unknown_option_refused(self):
        fake = FakeEstimator([])
        with mock.patch('trimstack.inhand.estimate_in_hand', fake):
            with self.assertRaisesRegex(ValueError, 'unknown settle'):
                ri.settle_hook('sim', '/x', [_frame(1.0)], np.eye(4), _calib(), '/c.stl')
        self.assertEqual(fake.calls, [])

    def test_leakage_hook_signature_is_sensor_only(self):
        names = list(inspect.signature(ri.settle_hook).parameters)
        self.assertEqual(names, ['option', 'vroot', 'frames', 'prior', 'calibration', 'cad_file', 'now_s'])
        for n in names:
            for bad in FORBIDDEN_NAMES:
                self.assertNotIn(bad, n)


if __name__ == '__main__':
    unittest.main()
