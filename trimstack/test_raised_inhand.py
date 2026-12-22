"""Unit tests for trimstack/raised_inhand.py (development). No simulator, no store: the estimator is replaced by a fake
where geometry is not the point. The leakage tests check the module's imports, its signature, and what the estimator
receives at run time.
"""
import ast
import inspect
import json
import os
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
        self.assertEqual(names, ['option', 'vroot', 'frames', 'prior', 'calibration', 'cad_file', 'now_s', 'pivot_part_m'])
        for n in names:
            for bad in FORBIDDEN_NAMES:
                self.assertNotIn(bad, n)


def _rframe(t, rate=0.0, value=0.):
    return (t, np.full(ri.FRAME_HW, value, np.float32), np.zeros(43), rate)


class ScriptedFrameR1:
    """Stands in for raised_inhand.frame_r1: returns the scripted outcome per call and records the arguments."""

    def __init__(self, outcomes):
        self.outcomes = list(outcomes)
        self.calls = []

    def __call__(self, vroot, depth, joints, last, calibration, cad_file, pivot_part_m, age_s=0.0):
        self.calls.append(dict(vroot=vroot, last=last, cad_file=cad_file, pivot_part_m=pivot_part_m, age_s=age_s))
        o = self.outcomes.pop(0)
        return dict(T=None if o.get('T') is None else np.asarray(o['T'], float), reason=o.get('reason', 'ok'),
                    n_points=o.get('n_points', 400), n_accepted_starts=o.get('n_acc', 7),
                    covariance=np.eye(6) * 1e-6 if o.get('T') is not None else None)


PIVOT = np.array([-0.175, -0.030, -0.003])


class RetryTests(unittest.TestCase):
    def _call(self, frames, fake, last=None, pivot=PIVOT):
        last = _pose((300., 90., -95.)) if last is None else last
        with mock.patch.object(ri, 'frame_r1', fake):
            return ri.settle_hook('retry', '/x', frames, last, _calib(), '/c.stl', pivot_part_m=pivot)

    def test_first_accepted_frame_counts_and_later_frames_not_tried(self):
        last = _pose((300., 90., -95.))
        fake = ScriptedFrameR1([dict(T=last)])
        out = self._call([_rframe(1.00, 0.0), _rframe(1.04, 0.0), _rframe(1.08, 0.0)], fake, last=last)
        self.assertTrue(out['ok'])
        self.assertEqual(out['reason'], 'registered')
        self.assertEqual(out['time_s'], 1.0)
        self.assertEqual(out['tries_used'], 1)
        self.assertEqual(np.asarray(out['covariance']).shape, (6, 6))
        self.assertEqual(len(fake.calls), 1)

    def test_second_frame_after_first_refusal(self):
        last = _pose((300., 90., -95.))
        fake = ScriptedFrameR1([dict(T=None, reason='ambiguous'), dict(T=last)])
        out = self._call([_rframe(1.00), _rframe(1.04), _rframe(1.08)], fake, last=last)
        self.assertTrue(out['ok'])
        self.assertEqual(out['time_s'], 1.04)
        self.assertEqual(out['tries_used'], 2)
        self.assertEqual([a['reason'] for a in out['attempts']], ['ambiguous', 'registered'])

    def test_three_refusals_give_unknown_pose_and_no_fourth_try(self):
        fake = ScriptedFrameR1([dict(T=None, reason='lone_start')] * 3)
        out = self._call([_rframe(1.00), _rframe(1.04), _rframe(1.08), _rframe(1.12)], fake)
        self.assertFalse(out['ok'])
        self.assertEqual(out['reason'], 'in-hand pose unknown')
        self.assertIsNone(out['pose'])
        self.assertIsNone(out['time_s'])
        self.assertEqual(out['tries_used'], 3)
        self.assertEqual(len(fake.calls), 3)
        self.assertEqual([a['t'] for a in out['attempts']], [1.00, 1.04, 1.08])

    def test_rest_gate_refuses_moving_frame_without_estimator_call(self):
        last = _pose((300., 90., -95.))
        fake = ScriptedFrameR1([dict(T=last)])
        out = self._call([_rframe(1.00, rate=0.05), _rframe(1.04, rate=0.0)], fake, last=last)
        self.assertTrue(out['ok'])
        self.assertEqual(out['time_s'], 1.04)
        self.assertEqual(out['attempts'][0]['reason'], 'not at rest')
        self.assertEqual(len(fake.calls), 1)

    def test_missing_encoder_rate_is_not_at_rest(self):
        fake = ScriptedFrameR1([])
        out = self._call([_frame(1.00), _frame(1.04), _frame(1.08)], fake)
        self.assertFalse(out['ok'])
        self.assertEqual([a['reason'] for a in out['attempts']], ['not at rest'] * 3)
        self.assertEqual(fake.calls, [])

    def test_sanity_refuses_far_pose_and_continues(self):
        last = _pose((300., 90., -95.))
        far = _pose((300., 90. + 70., -95.))            # 70 mm from the last accepted estimate
        turned = _pose((300., 90., -95.), (0., 0., 30.))  # 30 deg from the last accepted estimate
        fake = ScriptedFrameR1([dict(T=far), dict(T=turned), dict(T=last)])
        out = self._call([_rframe(1.00), _rframe(1.04), _rframe(1.08)], fake, last=last)
        self.assertTrue(out['ok'])
        self.assertEqual(out['time_s'], 1.08)
        self.assertTrue(out['attempts'][0]['reason'].startswith('sanity'))
        self.assertTrue(out['attempts'][1]['reason'].startswith('sanity'))
        self.assertLess(out['sanity_offset_mm'], ri.SANITY_MM)

    def test_non_increasing_times_refused_per_frame(self):
        last = _pose((300., 90., -95.))
        fake = ScriptedFrameR1([dict(T=None, reason='ambiguous'), dict(T=last)])
        out = self._call([_rframe(1.04), _rframe(1.00), _rframe(1.08)], fake, last=last)
        self.assertTrue(out['ok'])
        self.assertEqual(out['time_s'], 1.08)
        self.assertEqual([a['reason'] for a in out['attempts']],
                         ['ambiguous', 'frame time not increasing', 'registered'])
        self.assertEqual(len(fake.calls), 2)

    def test_bad_prior_and_calibration_refused_without_calls(self):
        fake = ScriptedFrameR1([])
        with mock.patch.object(ri, 'frame_r1', fake):
            out = ri.settle_hook('retry', '/x', [_rframe(1.0)], np.eye(3), _calib(), '/c.stl', pivot_part_m=PIVOT)
            out2 = ri.settle_hook('retry', '/x', [_rframe(1.0)], np.eye(4), dict(X=np.eye(4), cov=None), '/c.stl',
                                  pivot_part_m=PIVOT)
        self.assertEqual(out['reason'], 'bad prior')
        self.assertEqual(out2['reason'], 'no calibration')
        self.assertEqual(fake.calls, [])

    def test_retry_needs_the_grip_pivot(self):
        fake = ScriptedFrameR1([])
        with mock.patch.object(ri, 'frame_r1', fake):
            with self.assertRaisesRegex(ValueError, 'pivot'):
                ri.settle_hook('retry', '/x', [_rframe(1.0)], _pose(), _calib(), '/c.stl')
        self.assertEqual(fake.calls, [])

    def test_frame_r1_receives_last_accepted_as_start_and_pivot(self):
        last = _pose((300., 90., -95.))
        fake = ScriptedFrameR1([dict(T=last)])
        self._call([_rframe(1.00)], fake, last=last)
        np.testing.assert_allclose(fake.calls[0]['last'], last)
        np.testing.assert_allclose(fake.calls[0]['pivot_part_m'], PIVOT)

    def test_default_off_path_is_unchanged_for_retry_option(self):
        self.assertIsNone(ri.settle_hook(None, '/x', [_rframe(1.0)], _pose(), _calib(), '/c.stl'))
        self.assertIsNone(ri.settle_hook('off', '/x', [_rframe(1.0)], _pose(), _calib(), '/c.stl', pivot_part_m=PIVOT))


class R1FrameTests(unittest.TestCase):
    def _patch(self, est_fake, refine=None, support=None):
        V = np.zeros((4, 3))
        N = np.tile([0., 0., 1.], (4, 1))
        P = np.zeros((200, 3))
        c = np.zeros(3)
        obs = mock.patch.object(ri.inhand, 'observed_points', return_value=(V, N, P, c))
        est = mock.patch.object(ri.inhand, 'estimate_in_hand', est_fake)
        rd = mock.patch.object(ri.inhand, 'refine_dense', refine or (lambda V, N, P, c, R, t: (R, t, 1)))
        ts = mock.patch.object(ri.inhand, 'tight_support', support or (lambda V, N, P, c, R, t: 100))
        return obs, est, rd, ts

    def test_frame_r1_makes_seven_fast_estimator_calls_and_accepts_merged_starts(self):
        calls = []

        def est(root, cam, depth, joints, prior, path, age_s, extrinsic_error=None, calibration=None, selection=None,
                fast=False):
            calls.append(dict(prior=np.asarray(prior, float), selection=selection, fast=fast, age_s=age_s))
            return dict(ok=True, reason='registered', T_wrist_part=np.asarray(prior, float).tolist(), inliers=500)
        last = _pose((300., 90., -95.))
        converge = mock.patch.object(ri.inhand, 'refine_dense', lambda V, N, P, c, R, t: (last[:3, :3], last[:3, 3], 1))
        obs, e, rd, ts = self._patch(est)
        with obs, e, converge, ts:
            r = ri.frame_r1('/x', np.zeros(ri.FRAME_HW), np.zeros(43), last, _calib(), '/c.stl', PIVOT)
        self.assertEqual(len(calls), 7)
        self.assertTrue(all(c['selection'] == '4l' and c['fast'] and c['age_s'] == 0.0 for c in calls))
        np.testing.assert_allclose(calls[0]['prior'], last)
        self.assertFalse(np.allclose(calls[1]['prior'], last))        # the 15 deg starts about G differ
        self.assertEqual(r['reason'], 'ok')
        self.assertEqual(r['n_accepted_starts'], 7)
        np.testing.assert_allclose(r['T'][:3, 3], last[:3, 3], atol=1e-6)

    def test_frame_r1_refuses_when_surface_not_visible(self):
        calls = []
        obs = mock.patch.object(ri.inhand, 'observed_points',
                                return_value=(np.zeros((4, 3)), np.zeros((4, 3)), np.zeros((10, 3)), np.zeros(3)))
        est = mock.patch.object(ri.inhand, 'estimate_in_hand', lambda *a, **k: calls.append(1) or {})
        with obs, est:
            r = ri.frame_r1('/x', np.zeros(ri.FRAME_HW), np.zeros(43), _pose(), _calib(), '/c.stl', PIVOT)
        self.assertEqual(r['reason'], 'no visible surface')
        self.assertIsNone(r['T'])
        self.assertEqual(calls, [])

    def test_r1_rule_start_failed_refuses(self):
        def refine(V, N, P, c, R, t):
            return None
        with mock.patch.object(ri.inhand, 'refine_dense', refine):
            T, why, _w = ri.r1_rule(np.zeros((4, 3)), np.zeros((4, 3)), np.zeros((200, 3)), np.zeros(3), [_pose(), _pose((1, 0, 0))])
        self.assertIsNone(T)
        self.assertEqual(why, 'start_failed')

    def test_r1_rule_lone_start_and_ambiguous(self):
        supp = {}

        def refine(V, N, P, c, R, t):
            return R, t, 1

        def support(V, N, P, c, R, t):
            return supp[round(float(t[0]), 3)]
        starts = [_pose((0., 0., 0.)), _pose((50., 0., 0.))]
        with mock.patch.object(ri.inhand, 'refine_dense', refine), mock.patch.object(ri.inhand, 'tight_support', support):
            supp.update({0.0: 500, 0.05: 480})
            T, why, _w = ri.r1_rule(np.zeros((4, 3)), np.zeros((4, 3)), np.zeros((200, 3)), np.zeros(3), starts)
            self.assertIsNone(T)
            self.assertEqual(why, 'ambiguous')                   # two singleton clusters, runner-up within the margin
            # winner exceeds the runner-up by the margin, but no two starts agree
            supp.update({0.0: 900, 0.05: 100})
            T, why, _w = ri.r1_rule(np.zeros((4, 3)), np.zeros((4, 3)), np.zeros((200, 3)), np.zeros(3), starts)
            self.assertIsNone(T)
            self.assertEqual(why, 'lone_start')

    def test_r1_rule_accepts_two_agreeing_starts_with_margin(self):
        def refine(V, N, P, c, R, t):
            return R, t, 1

        def support(V, N, P, c, R, t):
            return 900 if t[0] < 0.01 else 100
        starts = [_pose((0., 0., 0.)), _pose((0.2, 0., 0.)), _pose((50., 0., 0.))]
        with mock.patch.object(ri.inhand, 'refine_dense', refine), mock.patch.object(ri.inhand, 'tight_support', support):
            T, why, _w = ri.r1_rule(np.zeros((4, 3)), np.zeros((4, 3)), np.zeros((200, 3)), np.zeros(3), starts)
        self.assertEqual(why, 'ok')
        self.assertAlmostEqual(T[0, 3], 0.0, places=6)


class RetryLeakageTests(unittest.TestCase):
    def test_retry_functions_take_only_sensor_and_pivot_inputs(self):
        for fn in (ri.retry, ri.frame_r1, ri.r1_rule):
            for n in inspect.signature(fn).parameters:
                for bad in FORBIDDEN_NAMES:
                    self.assertNotIn(bad, n, '%s parameter %s' % (fn.__name__, n))

    def test_retry_estimator_arguments_are_sensor_derived_only(self):
        seen = []

        def est(root, cam, depth, joints, prior, path, age_s, extrinsic_error=None, calibration=None, selection=None,
                fast=False):
            seen.append(dict(depth=depth, joints=joints, prior=prior, age_s=age_s, fast=fast))
            return dict(ok=True, reason='registered', T_wrist_part=np.asarray(prior, float).tolist(), inliers=500)
        last = _pose((300., 90., -95.))
        V, N, P, c = np.zeros((4, 3)), np.zeros((4, 3)), np.zeros((200, 3)), np.zeros(3)
        with mock.patch.object(ri.inhand, 'observed_points', return_value=(V, N, P, c)), \
                mock.patch.object(ri.inhand, 'estimate_in_hand', est), \
                mock.patch.object(ri.inhand, 'refine_dense', lambda V, N, P, c, R, t: (last[:3, :3], last[:3, 3], 1)), \
                mock.patch.object(ri.inhand, 'tight_support', lambda *a: 100):
            out = ri.settle_hook('retry', '/x', [_rframe(1.0, 0.0)], last, _calib(), '/c.stl', pivot_part_m=PIVOT)
        self.assertTrue(out['ok'])
        self.assertEqual(len(seen), 7)
        for call in seen:
            self.assertEqual(call['age_s'], 0.0)
            self.assertTrue(call['fast'])
            self.assertEqual(call['depth'].shape, ri.FRAME_HW)
            self.assertEqual(np.asarray(call['joints']).shape, (43,))


class RetryGuardTests(unittest.TestCase):
    def _call(self, frames, fake, last=None, calib=None, now_s=None):
        last = _pose((300., 90., -95.)) if last is None else last
        with mock.patch.object(ri, 'frame_r1', fake):
            return ri.retry('/x', frames, last, _calib() if calib is None else calib, '/c.stl', PIVOT, now_s=now_s)

    def test_negative_rate_is_not_at_rest(self):
        fake = ScriptedFrameR1([])
        out = self._call([_rframe(1.00, rate=-2.0)], fake)
        self.assertFalse(out['ok'])
        self.assertEqual(out['attempts'][0]['reason'], 'not at rest')
        self.assertEqual(fake.calls, [])

    def test_frame_older_than_estimator_age_limit_refused(self):
        fake = ScriptedFrameR1([dict(T=_pose((300., 90., -95.)))])
        out = self._call([_rframe(1.00), _rframe(2.00)], fake, now_s=2.00)
        self.assertEqual(out['attempts'][0]['reason'], 'frame age out of limit')
        self.assertTrue(out['ok'])
        self.assertEqual(out['time_s'], 2.00)
        self.assertEqual(len(fake.calls), 1)

    def test_future_frame_refused(self):
        fake = ScriptedFrameR1([])
        out = self._call([_rframe(5.00)], fake, now_s=1.00)
        self.assertEqual(out['attempts'][0]['reason'], 'frame age out of limit')
        self.assertEqual(fake.calls, [])

    def test_age_is_passed_to_the_estimator_path(self):
        fake = ScriptedFrameR1([dict(T=_pose((300., 90., -95.)))])
        self._call([_rframe(1.00)], fake, now_s=1.05)
        self.assertEqual(len(fake.calls), 1)
        self.assertAlmostEqual(fake.calls[0]['age_s'], 0.05, places=9)

    def test_bad_calibration_matrix_refused_not_raised(self):
        fake = ScriptedFrameR1([])
        bad = dict(X=np.full((4, 4), np.nan), cov=np.eye(6))
        out = self._call([_rframe(1.00)], fake, calib=bad)
        self.assertEqual(out['reason'], 'bad calibration')
        bad3 = dict(X=np.eye(3), cov=np.eye(6))
        self.assertEqual(self._call([_rframe(1.00)], fake, calib=bad3)['reason'], 'bad calibration')
        self.assertEqual(fake.calls, [])

    def test_nan_frame_time_refused(self):
        fake = ScriptedFrameR1([])
        out = self._call([_rframe(float('nan'))], fake)
        self.assertEqual(out['attempts'][0]['reason'], 'bad frame time')
        self.assertEqual(fake.calls, [])

    def test_covariance_is_the_winning_start_not_the_nearest_raw_estimate(self):
        # r1_rule returns the index of the winning cluster's lead start; frame_r1 must use that start's covariance
        covs = [np.eye(6) * 1.0, np.eye(6) * 2.0, np.eye(6) * 3.0]
        starts = [_pose((0., 0., 0.)), _pose((0.2, 0., 0.)), _pose((50., 0., 0.))]
        calls = iter(range(3))

        def est(root, cam, depth, joints, prior, path, age_s, extrinsic_error=None, calibration=None, selection=None,
                fast=False):
            k = next(calls)
            return dict(ok=True, reason='registered', T_wrist_part=np.asarray(prior, float).tolist(), covariance=covs[k].tolist(),
                        inliers=500)
        supp = {0.0: 900, 0.2: 880, 50.0: 100}
        V, N, P, c = np.zeros((4, 3)), np.zeros((4, 3)), np.zeros((200, 3)), np.zeros(3)
        with mock.patch.object(ri.inhand, 'observed_points', return_value=(V, N, P, c)), \
                mock.patch.object(ri.inhand, 'estimate_in_hand', est), \
                mock.patch.object(ri.inhand, 'refine_dense', lambda V, N, P, c, R, t: (R, t, 1)), \
                mock.patch.object(ri.inhand, 'tight_support', lambda V, N, P, c, R, t: supp[round(float(t[0]) * 1e3, 1)]):
            T, why, win = ri.r1_rule(V, N, P, c, starts)
            self.assertEqual(why, 'ok')
            self.assertEqual(win, 0)
        # frame_r1 takes the covariance of the start index that r1_rule reports as the winner
        seven = [dict(ok=True, reason='registered', T_wrist_part=_pose((k, 0, 0)).tolist(), covariance=(np.eye(6) * (k + 1)).tolist(),
                      inliers=500) for k in range(7)]
        seq = iter(seven)
        with mock.patch.object(ri.inhand, 'observed_points', return_value=(V, N, P, c)), \
                mock.patch.object(ri.inhand, 'estimate_in_hand', lambda *a, **k: next(seq)), \
                mock.patch.object(ri, 'r1_rule', lambda V, N, P, c, acc: (acc[2], 'ok', 2)):
            r = ri.frame_r1('/x', np.zeros(ri.FRAME_HW), np.zeros(43), starts[0], _calib(), '/c.stl', PIVOT)
        np.testing.assert_allclose(np.asarray(r['covariance']), np.eye(6) * 3.0)




class WinnerIndexTests(unittest.TestCase):
    def test_unmocked_rule_reports_a_non_zero_winner_and_frame_r1_uses_it(self):
        starts = [_pose((0., 0., 0.)), _pose((80., 0., 0.)), _pose((0.2, 0., 0.))]
        supp = {0.0: 100, 80.0: 100, 0.2: 900}

        def refine(V, N, P, c, R, t):
            return R, t, 1

        def support(V, N, P, c, R, t):
            return supp[round(float(t[0]) * 1e3, 1)]
        with mock.patch.object(ri.inhand, 'refine_dense', refine), mock.patch.object(ri.inhand, 'tight_support', support):
            T, why, win = ri.r1_rule(np.zeros((4, 3)), np.zeros((4, 3)), np.zeros((200, 3)), np.zeros(3), starts)
        self.assertEqual(why, 'ok')            # starts 0 and 2 merge (0.2 mm apart); the lead of that cluster is start 2
        self.assertEqual(win, 2)
        supp.update({0.0: 900, 80.0: 900, 0.2: 100})   # two separate clusters of equal support (start 2 joins start 0)
        with mock.patch.object(ri.inhand, 'refine_dense', refine), mock.patch.object(ri.inhand, 'tight_support', support):
            T, why, win = ri.r1_rule(np.zeros((4, 3)), np.zeros((4, 3)), np.zeros((200, 3)), np.zeros(3), starts)
        self.assertEqual(why, 'ambiguous')
        self.assertIsNone(win)
        supp.update({0.0: 100, 0.2: 900, 80.0: 880})
        starts2 = [_pose((80., 0., 0.)), _pose((80.2, 0., 0.)), _pose((0., 0., 0.))]
        supp2 = {80.0: 900, 80.2: 880, 0.0: 100}

        def support2(V, N, P, c, R, t):
            return supp2[round(float(t[0]) * 1e3, 1)]
        with mock.patch.object(ri.inhand, 'refine_dense', refine), mock.patch.object(ri.inhand, 'tight_support', support2):
            T, why, win = ri.r1_rule(np.zeros((4, 3)), np.zeros((4, 3)), np.zeros((200, 3)), np.zeros(3), starts2)
        self.assertEqual(why, 'ok')
        self.assertEqual(win, 0)               # the winning cluster is led by start 0, not by the nearest start


class NaNAgeTests(unittest.TestCase):
    def test_nan_now_refused_as_age(self):
        fake = ScriptedFrameR1([])
        with mock.patch.object(ri, 'frame_r1', fake):
            out = ri.retry('/x', [_rframe(1.0)], _pose((300., 90., -95.)), _calib(), '/c.stl', PIVOT, now_s=float('nan'))
        self.assertEqual(out['attempts'][0]['reason'], 'frame age out of limit')
        self.assertEqual(fake.calls, [])


class ReplayTests(unittest.TestCase):
    """Deterministic replay from recorded frames. Needs TRIM_REPLAY_DIR (a local run directory with dock_wrist.npz,
    inhand_dock.json, trajectory.npz and inhand_calibration.json); skipped otherwise. No run path is written here."""

    @unittest.skipUnless(os.environ.get('TRIM_REPLAY_DIR'), 'TRIM_REPLAY_DIR not set')
    def test_replay_is_deterministic_and_registers_near_the_dock_estimate(self):
        from . import reestimate
        run = Path(os.environ['TRIM_REPLAY_DIR'])
        vroot = run / 'wrist_root'
        dock = json.loads((run / 'inhand_dock.json').read_text())
        last = np.asarray(dock['in_hand']['T_wrist_part'], float)
        t_frame = float(dock['t'])
        traj = np.load(run / 'trajectory.npz', allow_pickle=True)
        times = np.asarray(traj['time'], float)
        qall = np.asarray(traj['qpos'], float)
        i = int(np.argmin(np.abs(times - t_frame)))
        arm = qall[:, 7:50]
        dt = np.diff(times)
        rate = np.abs(np.diff(arm, axis=0)) / dt[:, None]
        rate_i = float(rate[max(i - 1, 0)].max())
        depth = np.load(run / 'dock_wrist.npz')['depth']
        cal = reestimate.calibration_for(vroot, run / 'inhand_calibration.json')
        from .policy import cad_path
        slot = json.loads((run / 'config.json').read_text())['slot']
        cad = cad_path(str(vroot), slot)
        frames = [(times[i], depth, arm[i], rate_i)]
        a = ri.retry(str(vroot), frames, last, cal, cad, PIVOT)
        b = ri.retry(str(vroot), frames, last, cal, cad, PIVOT)
        self.assertEqual(a, b)                                   # deterministic on the same recorded frame
        if rate_i <= ri.REST_RAD_S:
            self.assertTrue(a['ok'])
            self.assertLess(np.linalg.norm(np.asarray(a['pose'])[:3, 3] - last[:3, 3]) * 1e3, ri.SANITY_MM)
        else:
            self.assertFalse(a['ok'])                            # moving at the recorded instant: refused by the rest gate
            self.assertEqual(a['attempts'][0]['reason'], 'not at rest')


if __name__ == '__main__':
    unittest.main()
