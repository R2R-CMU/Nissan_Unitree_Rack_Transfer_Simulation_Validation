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





class RefinementRule(unittest.TestCase):
    """NOTES 39ae amendments 12 and 12b: the pre-registered constants, the truth-free choice of refine_clusters, the start
    set (best clique plus disjoint rest cliques), the refusals, the containment of the dock path, and strict JSON."""

    # Reviewer counterexample: planar seed positions in mm (identity rotations). consistent_pose: ambiguous.
    CEX = [(6.57, 3.19), (2.35, 2.22), (2.89, 4.62), (4.22, 2.84), (5.10, 5.41), (4.47, 3.10), (4.99, 4.74)]

    def _cex_regs(self, dx=0.):
        return [_pose(np.eye(3), [x / 1000. + dx, y / 1000., 0.]) for x, y in self.CEX]

    def test_pre_registered_constants(self):
        from . import inhand as ih
        self.assertEqual(ih.REFINE['iters'], 30)
        self.assertEqual((ih.REFINE['stop_mm'], ih.REFINE['stop_deg']), (.02, .005))
        self.assertEqual((ih.REFINE['merge_mm'], ih.REFINE['merge_deg']), (1.0, .5))
        self.assertEqual(ih.REFINE['support_mm'], 1.0)
        self.assertEqual(ih.REFINE['margin_points'], 80)
        self.assertEqual(ih.REFINE['thresholds'], (.010, .010, .006, .006, .004, .003))

    def _stub_refine(self, outcomes, supports):
        from . import inhand as ih
        it = iter(outcomes)
        sup = iter(supports)
        old = (ih.refine_dense, ih.tight_support)

        def fake_refine(V, N, P, c, R, t):
            out = next(it)
            return None if out is None else (out[:3, :3], out[:3, 3], 3)

        ih.refine_dense = fake_refine
        ih.tight_support = lambda V, N, P, c, R, t: next(sup)
        return old

    def _restore(self, old):
        from . import inhand as ih
        ih.refine_dense, ih.tight_support = old

    def test_single_solution_is_accepted_without_a_choice(self):
        from . import inhand as ih
        A = _pose(np.eye(3), [0.001, 0., 0.])
        old = self._stub_refine([A, A.copy()], [2000, 1990])
        try:
            r = ih.refine_clusters(None, None, None, None, [A, A])
        finally:
            self._restore(old)
        self.assertEqual(r['status'], 'single')
        np.testing.assert_allclose(r['T'], A)

    def test_margin_picks_the_winner_and_refuses_a_small_margin(self):
        from . import inhand as ih
        A = _pose(np.eye(3), [0., 0., 0.])
        B = _pose(np.eye(3), [0.010, 0., 0.])
        old = self._stub_refine([A, B], [2000, 1900])
        try:
            picked = ih.refine_clusters(None, None, None, None, [A, B])
        finally:
            self._restore(old)
        self.assertEqual((picked['status'], picked['margin']), ('picked', 100))
        np.testing.assert_allclose(picked['T'], A)
        old = self._stub_refine([A, B], [2000, 1950])
        try:
            refused = ih.refine_clusters(None, None, None, None, [A, B])
        finally:
            self._restore(old)
        self.assertEqual((refused['status'], refused['T']), ('refused', None))

    def test_no_candidate_refuses_as_start_failed(self):
        from . import inhand as ih
        A = _pose(np.eye(3), [0., 0., 0.])
        old = self._stub_refine([None], [])
        try:
            r = ih.refine_clusters(None, None, None, None, [A])
        finally:
            self._restore(old)
        self.assertEqual((r['status'], r['T']), ('start_failed', None))

    def test_failed_start_is_not_skipped(self):
        """Amendment 12b Q3e: a start with fewer than 20 correspondences refuses; the other start cannot make 'single'."""
        from . import inhand as ih
        A = _pose(np.eye(3), [0., 0., 0.])
        old = self._stub_refine([A, None], [2000])
        try:
            r = ih.refine_clusters(None, None, None, None, [A, A])
        finally:
            self._restore(old)
        self.assertEqual((r['status'], r['T']), ('start_failed', None))
        old = self._stub_refine([None, A], [2000])
        try:
            r = ih.refine_clusters(None, None, None, None, [A, A])
        finally:
            self._restore(old)
        self.assertEqual(r['status'], 'start_failed')

    def test_counterexample_has_a_start_disjoint_from_the_best_clique(self):
        """Amendment 12b Q3a': the rest pair {2.35,2.22},{2.89,4.62} is a start; the old per-anchor cliques lose it."""
        from . import inhand as ih
        regs = self._cex_regs()
        cp = ih.consistent_pose(regs, np.eye(4))
        self.assertEqual((cp['ok'], cp['reason'], cp['cluster']), (False, 'ambiguous consistent clusters', 5))
        best, rest = ih._ambiguity_starts(regs)
        self.assertEqual(best, [0, 3, 4, 5, 6])
        self.assertIn([1, 2], rest)
        for c in rest:
            self.assertTrue(set(c).isdisjoint(best))
        self.assertNotIn([1, 2], ih._cliques(regs))     # the amendment-12 start set missed it (regression note)

    def test_counterexample_starts_reach_refine_clusters(self):
        from . import inhand as ih
        res, spy = self._wired(self._cex_regs())
        starts = spy['starts']
        self.assertEqual(len(starts), 2)
        # the mean of seeds 1 and 2 (mm): (2.62, 3.42)
        self.assertTrue(any(np.allclose(S[:3, 3] * 1e3, [2.62, 3.42, 0.], atol=1e-6) for S in starts))
        self.assertTrue(res['ok'])
        self.assertEqual(res['reason'], 'consistent (dense refinement)')

    def _wired(self, regs, refine=None, final=None, observed=None, dense_refine=True):
        """consistent_estimate with stubbed registrations (regs: 4x4 poses, or dict records for refused seeds), the dense
        observation, the refinement and the re-registration. final(prior) gives the re-registration record."""
        from unittest import mock
        from . import inhand as ih
        seq = list(regs)
        spy = {}

        def rec(T):
            return dict(ok=True, T_wrist_part=np.asarray(T, float).tolist(), reason='registered', inliers=900,
                        inlier_fraction=.99, residual_mm=.5, sigma_t_mm=[1., 1., 1.], sigma_r_deg=[.1, .1, .1])

        def fake_est(root, cam, depth, joints, prior, path, age_s, calibration=None, **kw):
            if seq:
                item = seq.pop(0)
                return dict(item) if isinstance(item, dict) else rec(item)
            T = np.asarray(prior, float)
            return final(T) if final is not None else rec(T)

        def default_refine(V, N, P, c, starts):
            return dict(status='single', T=starts[0], margin=None, n_starts=len(starts), n_candidates=len(starts),
                        merged_n1=[1000])

        def spy_refine(V, N, P, c, starts):
            spy['starts'] = [np.asarray(S, float) for S in starts]
            return (refine or default_refine)(V, N, P, c, starts)

        obs = observed or (lambda *a, **k: (None, None, None, np.zeros(3)))
        with mock.patch.object(ih, 'estimate_in_hand', fake_est), mock.patch.object(ih, 'observed_points', obs), \
                mock.patch.object(ih, 'refine_clusters', spy_refine):
            res = ih.consistent_estimate(None, 'wrist_cam', None, None, np.eye(4), None, 0.05,
                                         calibration=dict(X=np.eye(4)), seeds=[np.eye(4)] * len(regs),
                                         dense_refine=dense_refine)
        return res, spy

    def test_refinement_off_never_observes_or_refines(self):
        """Flag off with a calibration present (so the only guard is dense_refine): observed_points and refine_clusters are
        never called, and the result is the plain consistent_pose refusal."""
        from unittest import mock
        from . import inhand as ih
        calls = []
        res, spy = self._wired(self._cex_regs(), observed=lambda *a, **k: calls.append(1), dense_refine=False)
        self.assertEqual(calls, [])
        self.assertNotIn('starts', spy)
        self.assertEqual((res['ok'], res['reason']), (False, 'ambiguous consistent clusters'))
        self.assertNotIn('refinement', res)
        self.assertEqual(len(res['registrations']), 7)

    def test_registration_refused_on_refinement_refuses(self):
        refused = dict(ok=False, reason='low explanation', inliers=500, inlier_fraction=.13, residual_mm=.9)
        final = lambda T: dict(refused)
        res, _ = self._wired(self._cex_regs(), final=final)
        self.assertEqual((res['ok'], res['reason']), (False, 'ambiguous consistent clusters'))
        self.assertEqual(res['refinement']['status'], 'single')
        self.assertEqual(res['refinement']['registration'], 'low explanation')

    def test_registration_more_than_1mm_away_refuses(self):
        def final(T):
            S = T.copy(); S[0, 3] += .0015          # 1.5 mm away, ok
            return dict(ok=True, T_wrist_part=S.tolist(), reason='registered', inliers=900, inlier_fraction=.99)
        res, _ = self._wired(self._cex_regs(), final=final)
        self.assertEqual((res['ok'], res['reason']), (False, 'ambiguous consistent clusters'))
        self.assertEqual(res['refinement']['registration'], 'registration disagrees with the rule pose')

    def test_registration_more_than_half_a_degree_away_refuses(self):
        def final(T):
            S = T.copy(); S[:3, :3] = Rotation.from_rotvec([0., 0., np.radians(1.0)]).as_matrix() @ T[:3, :3]
            return dict(ok=True, T_wrist_part=S.tolist(), reason='registered', inliers=900, inlier_fraction=.99)
        res, _ = self._wired(self._cex_regs(), final=final)
        self.assertEqual((res['ok'], res['reason']), (False, 'ambiguous consistent clusters'))
        self.assertEqual(res['refinement']['registration'], 'registration disagrees with the rule pose')

    def test_refinement_error_is_contained(self):
        def boom(*a, **k):
            raise RuntimeError('observation failed')
        res, _ = self._wired(self._cex_regs(), observed=boom)
        self.assertEqual((res['ok'], res['reason']), (False, 'ambiguous consistent clusters'))
        self.assertEqual(res['refinement']['status'], 'error')
        self.assertIn('observation failed', res['refinement']['error'])

    def test_outside_creep_envelope_after_refinement_refuses(self):
        res, _ = self._wired(self._cex_regs(dx=.07))      # cluster means about 74 mm from the nominal prior (envelope 60)
        self.assertEqual((res['ok'], res['reason']), (False, 'outside creep envelope'))
        self.assertGreater(res['envelope_off_mm'], 60.)

    def test_registrations_are_strict_json(self):
        import json as _json
        refused = dict(ok=False, reason='low explanation', inliers=500, inlier_fraction=float('nan'),
                       residual_mm=float('inf'), sigma_t_mm=[float('inf'), 1., 1.], sigma_r_deg=[.1, .1, .1])
        regs = [refused] + self._cex_regs()
        res, _ = self._wired(regs, final=lambda T: dict(ok=False, reason='low explanation'))
        _json.dumps(res, allow_nan=False)
        self.assertIsNone(res['registrations'][0]['residual_mm'])
        self.assertIsNone(res['registrations'][0]['inlier_fraction'])
        self.assertEqual(res['registrations'][0]['sigma_t_mm'], [None, 1., 1.])

    def test_registration_log_error_is_recorded_and_the_decision_is_unchanged(self):
        from unittest import mock
        from . import inhand as ih
        base, _ = self._wired(self._cex_regs(), dense_refine=False)
        with mock.patch.object(ih, '_cliques', side_effect=RuntimeError('log broke')):
            res, _ = self._wired(self._cex_regs(), dense_refine=False)
        self.assertEqual(res['registrations'], [])
        self.assertIn('log broke', res['registration_log_error'])
        self.assertEqual((res['ok'], res['reason'], res['cluster']), (base['ok'], base['reason'], base['cluster']))

    def test_carry_rejects_refine_flag_without_4l(self):
        """carry.py module-level check (as for TRIM_INHAND_DOCK_SELECTION): the flag needs selection 4l."""
        import subprocess as sp
        import sys as _sys
        script = 'import trimstack.carry'
        for env_extra, ok in (({'TRIM_INHAND_DENSE_REFINE': '1'}, False),
                              ({'TRIM_INHAND_DENSE_REFINE': '1', 'TRIM_INHAND_DOCK_SELECTION': '4l'}, True),
                              ({'TRIM_INHAND_DENSE_REFINE': 'yes'}, False)):
            env = {k: v for k, v in os.environ.items() if not k.startswith('TRIM_INHAND_')}
            env.update(env_extra)
            r = sp.run([_sys.executable, '-B', '-c', script], cwd=str(REPO), env=env, capture_output=True, text=True,
                       timeout=50)
            self.assertEqual(r.returncode == 0, ok, (env_extra, r.stderr[-300:]))
            if not ok:
                self.assertIn('TRIM_INHAND_DENSE_REFINE', r.stderr)

    def test_consistent_estimate_refines_only_the_ambiguous_case_with_a_calibration(self):
        """With a calibration and the flag on, a unique consistent cluster never reaches the refinement."""
        A = _pose(np.eye(3), [0.0005, 0., 0.])
        res, spy = self._wired([A] * 7)
        self.assertTrue(res['ok'])
        self.assertNotIn('starts', spy)

    def test_consistent_estimate_logs_registrations_and_refines_only_when_asked(self):
        from . import inhand as ih
        A = _pose(np.eye(3), [0.0005, 0., 0.])
        B = _pose(np.eye(3), [0.0205, 0., 0.])
        seeds = [A, A, A, B, B, B, B]
        seq = list(seeds)

        def fake(root, cam, depth, joints, prior, path, age_s, calibration=None, **kw):
            if seq:
                T = seq.pop(0)
                return dict(ok=True, T_wrist_part=T.tolist(), reason='registered', inliers=900, inlier_fraction=.99,
                            residual_mm=.5, sigma_t_mm=[1., 1., 1.], sigma_r_deg=[.1, .1, .1])
            return dict(ok=True, T_wrist_part=A.tolist(), reason='registered', inliers=900, inlier_fraction=.99,
                        residual_mm=.5, sigma_t_mm=[1., 1., 1.], sigma_r_deg=[.1, .1, .1])

        old = ih.estimate_in_hand
        try:
            ih.estimate_in_hand = fake
            off = ih.consistent_estimate(None, 'wrist_cam', None, None, np.eye(4), None, 0.05, calibration=None,
                                         seeds=[np.eye(4)] * 7)
        finally:
            ih.estimate_in_hand = old
        self.assertEqual(off['reason'], 'ambiguous consistent clusters')
        self.assertFalse(off['ok'])
        self.assertNotIn('refinement', off)
        self.assertEqual(len(off['registrations']), 7)
        labels = [r['cluster'] for r in off['registrations']]
        # the four-member clique is the largest (label 0); the three-member clique is label 1
        self.assertEqual(labels[:3], [1, 1, 1])
        self.assertEqual(labels[3:], [0, 0, 0, 0])
        self.assertEqual(off['registrations'][0]['frame_age_s'], 0.05)
        self.assertEqual(np.asarray(off['registrations'][0]['pose']).shape, (4, 4))
        # the same seeds with the refinement on: the refinement is run and its single solution is registered again
        seq[:] = list(seeds)
        old_est, old_obs, old_ref = ih.estimate_in_hand, ih.observed_points, ih.refine_clusters
        try:
            ih.estimate_in_hand = fake
            ih.observed_points = lambda *a, **k: (None, None, None, np.zeros(3))
            ih.refine_clusters = lambda V, N, P, c, starts: dict(status='single', T=A, margin=None, n_starts=2,
                                                                 n_candidates=2, merged_n1=[1000])
            on = ih.consistent_estimate(None, 'wrist_cam', None, None, np.eye(4), None, 0.05, calibration=dict(X=np.eye(4)),
                                        seeds=[np.eye(4)] * 7, dense_refine=True)
        finally:
            ih.estimate_in_hand, ih.observed_points, ih.refine_clusters = old_est, old_obs, old_ref
        self.assertTrue(on['ok'])
        self.assertEqual(on['reason'], 'consistent (dense refinement)')
        np.testing.assert_allclose(on['T_wrist_part'], A)
        self.assertEqual(on['refinement']['status'], 'single')


if __name__ == '__main__':
    unittest.main()
