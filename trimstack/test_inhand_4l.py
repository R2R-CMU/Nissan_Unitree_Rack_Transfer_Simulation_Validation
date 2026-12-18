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


if __name__ == '__main__':
    unittest.main()
