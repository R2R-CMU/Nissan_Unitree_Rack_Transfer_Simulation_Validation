"""Amendment 4l: selection rule, adapted ambiguity test, and default-path regression on a saved frame.

Saved-frame tests read the dev store and skip when it is absent. No depth frame is committed.
"""
import json
import os
import subprocess
import tempfile
import unittest
from pathlib import Path
import importlib.util
import numpy as np
from scipy.spatial.transform import Rotation
from .inhand import estimate_in_hand, select_4l, ambiguous_4l, SELECTIONS

REPO = Path(__file__).resolve().parent.parent
DEV = Path('/home/r2r/nissan-dev-Y2M37VsH')
ROOT_DEV = DEV / 'wrist_root'
LIB_ID = 'part1-83-66784-c80'


def _pose(R, t):
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = t
    return T


def _head_module():
    """trimstack/inhand.py as committed at 49df525f (the pre-4l code), loaded as a module of the package."""
    src = subprocess.run(['git', '-C', str(REPO), 'show', '49df525f:trimstack/inhand.py'],
                         check=True, capture_output=True).stdout
    d = tempfile.mkdtemp(prefix='inhand_head_')
    path = Path(d) / 'inhand_head.py'
    path.write_bytes(src)
    spec = importlib.util.spec_from_file_location('trimstack._inhand_head_4l_test', path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


class TestSelectionHelpers(unittest.TestCase):
    def test_argmin_residual(self):
        self.assertEqual(select_4l([0.5, 0.2, 0.9], [10, 1, 5]), 1)
        self.assertEqual(select_4l([np.inf, 0.7, 0.4, np.inf], [1, 2, 3, 4]), 2)

    def test_tie_goes_to_higher_sparse_score(self):
        self.assertEqual(select_4l([0.3, 0.3, 0.5], [7, 9, 1]), 1)
        self.assertEqual(select_4l([0.3, 0.3], [9, 7]), 0)

    def test_unknown_selection_rejected(self):
        self.assertEqual(SELECTIONS, (None, '4j', '4l'))
        with self.assertRaises(ValueError):
            estimate_in_hand(ROOT_DEV, 'wrist_cam', np.ones((4, 4)), np.zeros(43), np.eye(4), '', 0., selection='4x')

    def test_ambiguity_ratio_and_selected_index(self):
        R = np.eye(3)
        far = (Rotation.from_rotvec([0, 0, np.radians(10)]).as_matrix(), np.array([0.02, 0., 0.]))
        fits = [(R, np.zeros(3)), (R, np.zeros(3)), far]
        # Index 1 duplicates the selected pose: it is not distinct, so it does not count.
        self.assertFalse(ambiguous_4l(fits, [1.0, 0.1, 2.0], 0, R, np.zeros(3)))
        # A distinct fit at 1.05 x the selected residual is ambiguous (<=), just above is not.
        self.assertTrue(ambiguous_4l(fits, [1.0, 0.5, 1.05], 0, R, np.zeros(3)))
        self.assertFalse(ambiguous_4l(fits, [1.0, 0.5, 1.0501], 0, R, np.zeros(3)))


@unittest.skipUnless((DEV / 'g4h-stick-S13-1' / 'hold' / '11200.npz').exists() and ROOT_DEV.exists(),
                     'saved dev frame not present')
class TestSavedFrame(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        from .policy import cad_path
        run = DEV / 'g4h-stick-S13-1'
        lib = json.loads((run / 'library.json').read_text())
        c = next(x for x in lib['candidates'] if x['id'] == LIB_ID)
        cls.prior = np.linalg.inv(np.asarray(c['T_part_hand'], float))
        cls.q = np.load(run / 'trajectory.npz')['qpos'][round(11200 / 40)][7:50]
        cls.depth = np.load(run / 'hold' / '11200.npz')['depth']
        cls.path = cad_path(ROOT_DEV, 'S13')

    def _run(self, **kw):
        return estimate_in_hand(ROOT_DEV, 'wrist_cam', self.depth, self.q, self.prior, self.path, 0.0, **kw)

    def test_default_path_unchanged(self):
        head = _head_module().estimate_in_hand(ROOT_DEV, 'wrist_cam', self.depth, self.q, self.prior, self.path, 0.0)
        self.assertEqual(self._run(), head)
        self.assertEqual(self._run(selection=None), head)

    def test_4l_selects_argmin_dense_residual(self):
        r = self._run(selection='4l')
        self.assertEqual(r['selection'], '4l')
        finite = [x for x in r['fit_dense_residuals_mm'] if x is not None]
        self.assertTrue(finite)
        self.assertAlmostEqual(r['selected_dense_residual_mm'], min(finite), places=3)

class TestDockConsistency(unittest.TestCase):
    """Amendment 13: policy-side dock consistency check. Synthetic poses only; no truth is used by the check."""

    @staticmethod
    def _pose(dt_mm=(0, 0, 0), rot_deg=0.0):
        from scipy.spatial.transform import Rotation
        T = np.eye(4)
        T[:3, :3] = Rotation.from_rotvec(np.radians(rot_deg) * np.array([0, 0, 1.])).as_matrix()
        T[:3, 3] = np.asarray(dt_mm, float) / 1000.
        return T

    def test_rejects_single_outlier(self):
        from trimstack.inhand import consistent_pose
        nominal = self._pose()
        res = consistent_pose([self._pose((0, 0, 0)), self._pose((14.6, 0, 0))], nominal)
        self.assertFalse(res['ok'])
        self.assertEqual(res['reason'], 'no consistent registration')

    def test_accepts_agreeing_pair_inside_envelope(self):
        from trimstack.inhand import consistent_pose
        nominal = self._pose()
        res = consistent_pose([self._pose((10, 0, 0)), self._pose((11, 0, 0)), self._pose((200, 0, 0))], nominal)
        self.assertTrue(res['ok'])
        self.assertAlmostEqual(res['T_wrist_part'][0][3] * 1000, 10.5, places=3)
        self.assertEqual(res['cluster'], 2)

    def test_rejects_agreeing_pair_outside_envelope(self):
        from trimstack.inhand import consistent_pose
        nominal = self._pose()
        res = consistent_pose([self._pose((80, 0, 0)), self._pose((80, 0, 0))], nominal)
        self.assertFalse(res['ok'])
        self.assertEqual(res['reason'], 'outside creep envelope')

    def test_rotation_agreement_threshold(self):
        from trimstack.inhand import consistent_pose
        nominal = self._pose()
        ok = consistent_pose([self._pose(rot_deg=0.0), self._pose(rot_deg=1.0)], nominal)
        bad = consistent_pose([self._pose(rot_deg=0.0), self._pose(rot_deg=3.0)], nominal)
        self.assertTrue(ok['ok'])
        self.assertFalse(bad['ok'])

    def test_seed_set_is_deterministic_and_nominal_first(self):
        from trimstack.inhand import dock_seed_priors
        a = dock_seed_priors(self._pose())
        b = dock_seed_priors(self._pose())
        self.assertTrue(all(np.allclose(x, y) for x, y in zip(a, b)))
        self.assertTrue(np.allclose(a[0], self._pose()))

    def test_star_cluster_keeps_only_pairwise_members(self):
        from trimstack.inhand import consistent_pose
        nominal = self._pose()
        # -2.9 and +2.9 mm each agree with 0 mm but are 5.8 mm apart from each other.
        res = consistent_pose([self._pose((-2.9, 0, 0)), self._pose((0, 0, 0)), self._pose((2.9, 0, 0))], nominal)
        self.assertTrue(res['ok'])
        self.assertEqual(res['cluster'], 2)

    def test_two_disjoint_clusters_are_ambiguous(self):
        from trimstack.inhand import consistent_pose
        nominal = self._pose()
        res = consistent_pose([self._pose((10, 0, 0)), self._pose((11, 0, 0)), self._pose((40, 0, 0)), self._pose((41, 0, 0))], nominal)
        self.assertFalse(res['ok'])
        self.assertEqual(res['reason'], 'ambiguous consistent clusters')

    def test_hidden_disjoint_pair_is_ambiguous_in_both_orders(self):
        from trimstack.inhand import consistent_pose
        nominal = self._pose()
        pts = [(0, 0), (2, 0), (-0.5, 2.5), (2.5, 2.5)]
        for order in (pts, list(reversed(pts))):
            res = consistent_pose([self._pose((x, y, 0)) for x, y in order], nominal)
            self.assertFalse(res['ok'])
            self.assertEqual(res['reason'], 'ambiguous consistent clusters')

    def test_seed_offsets_avoid_grid_step(self):
        from trimstack.inhand import DOCK_SEED_OFFSETS
        grid = set(round(v, 4) for v in np.linspace(-.075, .075, 7))
        for dt in DOCK_SEED_OFFSETS[1:]:  # the first entry is the nominal prior
            for v in dt:
                if v != 0:
                    self.assertNotIn(round(float(v), 4), grid)

    def test_consistent_estimate_wiring(self):
        from trimstack import inhand
        calls = []
        real = inhand.estimate_in_hand
        def fake(root, cam, depth, joints, prior, path, age_s, extrinsic_error=None, calibration=None, selection=None, fast=False):
            calls.append(dict(prior_t=np.asarray(prior)[:3, 3].copy(), selection=selection, fast=fast, extrinsic_error=extrinsic_error))
            return dict(ok=True, T_wrist_part=self._pose((5, 0, 0)).tolist(), reason='registered')
        inhand.estimate_in_hand = fake
        try:
            nominal = self._pose()
            res = inhand.consistent_estimate('r', 'wrist_cam', None, None, nominal, 'p', 0.0, calibration={}, selection='4l')
        finally:
            inhand.estimate_in_hand = real
        self.assertEqual(len(calls), len(inhand.DOCK_SEED_OFFSETS))
        self.assertTrue(all(c['selection'] == '4l' and c['fast'] and c['extrinsic_error'] is None for c in calls))
        # Seeds are offsets around the nominal, not the nominal alone.
        self.assertGreater(len({tuple(np.round(c['prior_t'], 6)) for c in calls}), 1)
        self.assertTrue(res['ok'])

    def test_check_source_uses_no_truth(self):
        import inspect
        from trimstack import inhand
        for fn in (inhand.consistent_pose, inhand.consistent_estimate, inhand.dock_seed_priors):
            src = inspect.getsource(fn).lower()
            self.assertNotIn('truth', src, fn.__name__)
            self.assertNotIn('extrinsic_error', src, fn.__name__)



if __name__ == '__main__':
    unittest.main()
