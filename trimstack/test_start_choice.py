"""Unit tests for the coarse-start choice (trimstack/start_choice.py) and its use in GateFeeder._coarse. The pixel set and the
scoring are stubbed; the recorded checks are in the planted grid scripts."""
import math
import unittest
from unittest import mock

import numpy as np

from trimstack import rest_feet as F
from trimstack import start_choice as SC

Q = np.array([1.0, 0.0, 0.0, 0.0])


def _pix(n=5000):
    return dict(v=np.zeros(n), u=np.zeros(n), meas=np.ones(n), shape=(4, 4))


def _choice(fit, table, default=0.05, pixel_calls=None):
    def score(m, pix, r, lat, yaw, *a, **k):
        for (rr, ll), v in table.items():
            if abs(r - rr) <= 1e-3 and abs(lat - ll) <= 1e-9:
                return v
        return default

    def pixel_set(m, depth, r, lat, yaw, joints, roll, pitch):
        if pixel_calls is not None:
            pixel_calls.append(r)
        return _pix()
    with mock.patch.object(SC, 'pixel_set', pixel_set), mock.patch.object(SC, 'score', score):
        return SC.coarse_start(None, None, None, np.zeros(43), Q, 0.4, 0.0, fit=fit,
                               imu_roll_pitch=lambda q: (0.0, 0.0), quat_yaw_deg=lambda q: 0.0)


class CoarseStart(unittest.TestCase):
    def test_single_solution_accepted(self):
        out = _choice(lambda depth, joints, q, b, root, model=None: (0.40, 0.0, 0.03), {(0.40, 0.03): 0.003})
        self.assertEqual(out['status'], 'accepted')
        self.assertAlmostEqual(out['lat'], 0.03, places=12)

    def test_two_distinct_solutions_within_20_percent_is_ambiguous(self):
        def fit(depth, joints, q, b, root, model=None):
            return (0.40, 0.0, 0.03) if b < 0.4 else (0.40, 0.0, -0.03)
        out = _choice(fit, {(0.40, 0.03): 0.0030, (0.40, -0.03): 0.0032})
        self.assertEqual((out['status'], out['reason']), ('refused', 'ambiguous'))

    def test_second_solution_far_worse_is_accepted(self):
        def fit(depth, joints, q, b, root, model=None):
            return (0.40, 0.0, 0.03) if b < 0.4 else (0.40, 0.0, -0.03)
        out = _choice(fit, {(0.40, 0.03): 0.0030, (0.40, -0.03): 0.0150})
        self.assertEqual(out['status'], 'accepted')
        self.assertEqual(out['lat'], 0.03)

    def test_no_fit_refused(self):
        out = _choice(lambda depth, joints, q, b, root, model=None: None, {})
        self.assertEqual(out['status'], 'refused')
        self.assertIn('no fit', out['reason'])

    def test_same_solution_within_tolerance_counts_once(self):
        def fit(depth, joints, q, b, root, model=None):
            return (0.40 + 0.001 * (b - 0.4), 0.0, 0.03)     # 1 mm apart across seeds
        self.assertEqual(_choice(fit, {(0.40, 0.03): 0.003})['status'], 'accepted')

    def test_post_mismatch_refused(self):
        out = _choice(lambda depth, joints, q, b, root, model=None: (0.40, 0.0, 0.06),
                      {(0.40, 0.06): 0.010, (0.40, -0.06): 0.001})
        self.assertEqual((out['status'], out['reason']), ('refused', 'post mismatch'))

    def test_nan_score_refused_by_name(self):
        out = _choice(lambda depth, joints, q, b, root, model=None: (0.40, 0.0, 0.03),
                      {(0.40, 0.03): float('nan')})
        self.assertEqual((out['status'], out['reason']), ('refused', 'score not finite'))

    def test_pixel_set_gets_the_positive_range(self):
        calls = []
        _choice(lambda depth, joints, q, b, root, model=None: (0.40, 0.0, 0.03), {(0.40, 0.03): 0.003}, pixel_calls=calls)
        self.assertEqual(len(calls), 1)
        self.assertAlmostEqual(calls[0], 0.4, places=12)

    def test_too_few_pixels_refused_by_name(self):
        with mock.patch.object(SC, 'pixel_set', lambda *a, **k: dict(v=np.zeros(3), u=np.zeros(3), meas=np.ones(3), shape=(4, 4))):
            out = SC.coarse_start(None, None, None, np.zeros(43), Q, 0.4, 0.0, fit=lambda *a, **k: (0.4, 0.0, 0.0),
                                  imu_roll_pitch=lambda q: (0.0, 0.0), quat_yaw_deg=lambda q: 0.0)
        self.assertEqual(out['status'], 'refused')
        self.assertIn('too few pixels', out['reason'])


class FeederCoarse(unittest.TestCase):
    """GateFeeder._coarse on a bare object: the choice, the guard on the choice, bad odometry, and the held lateral."""

    def setUp(self):
        p = mock.patch.object(F, 'DEST_FIT_IMU_YAW', True); p.start(); self.addCleanup(p.stop)

    class _Rp:
        def __init__(self):
            self.fusion = type('F', (), {'q': np.array([1.0, 0, 0, 0])})()
            self.b = 0.4
            self.fit = lambda depth, joints, q, b: (0.40, 0.0, 0.0)

    class _Gate:
        def __init__(self):
            self.rp = FeederCoarse._Rp()
            self.refusals = {}
            self.last_refusal = None

    def _feeder(self):
        f = F.GateFeeder.__new__(F.GateFeeder)
        f.gate = self._Gate()
        f._model = None
        f._root = None
        f._odo_xy = (-0.40, 0.0)
        f._b_range = 0.40
        f.coarse = None
        f.coarse_reason = None
        f.coarse_result = None
        return f

    def _run(self, feeder, out):
        row = np.zeros(94)
        with mock.patch.object(SC, 'coarse_start', lambda *a, **k: out):
            feeder._coarse(1.6, row, np.zeros((540, 960)))

    def test_bad_odometry_refused_by_name(self):
        for bad in [None, (None, None), (-0.45,), (float('nan'), 0.0), {'x': 1}]:
            f = self._feeder()
            f._odo_xy = bad
            self._run(f, dict(status='accepted', range=0.4, lat=0.0))
            self.assertEqual((f.coarse, f.coarse_reason), ('refused', 'no odometry'), bad)

    def test_guard_applied_to_the_choice(self):
        f = self._feeder()
        self._run(f, dict(status='accepted', range=0.49, lat=0.0))     # range 49 mm from odometry 0.45: beyond 30.9 mm
        self.assertEqual(f.coarse, 'refused')
        self.assertEqual(f.coarse_reason, 'odometry guard: range')

    def test_accepted_sets_seed_and_hold(self):
        f = self._feeder()
        self._run(f, dict(status='accepted', range=0.41, lat=0.0))
        self.assertEqual(f.coarse, 'accepted')
        self.assertEqual(f.gate.rp.b, 0.41)          # not the odometry seed 0.40: the update must be visible
        self.assertEqual(f.gate.hold_lat, 0.0)

    def test_later_fit_at_another_lateral_is_dropped_by_the_gate_before_the_face_check(self):
        q = np.array([1.0, 0, 0, 0])
        g = F.RestFromFeetGate(q, 30.6, lambda depth, joints, q_, b: (0.40, 0.0, 0.02), 0.4,
                               odo_xy=(-0.4, 0.0), face_required=False)
        g.hold_lat = 0.0                              # the choice: lateral 0; the fit finds 20 mm: dropped and counted
        self.assertIsNone(g.rp.fit(None, np.zeros(43), q, 0.4))
        self.assertEqual(g.refusals.get('coarse_mismatch'), 1)
        self.assertEqual(g.last_refusal, 'coarse_mismatch')



class Saturation(unittest.TestCase):
    def test_saturated_best_score_refused_by_name(self):
        out = _choice(lambda depth, joints, q, b, root, model=None: (0.40, 0.0, 0.03), {}, default=SC.TRUNC_M)
        self.assertEqual(out['status'], 'refused')
        self.assertIn('no pixel agreement', out['reason'])

    def test_non_finite_fit_is_no_solution(self):
        out = _choice(lambda depth, joints, q, b, root, model=None: (float('nan'), 0.0, 0.03), {})
        self.assertEqual(out['status'], 'refused')
        self.assertIn('no fit', out['reason'])


if __name__ == '__main__':
    unittest.main()
