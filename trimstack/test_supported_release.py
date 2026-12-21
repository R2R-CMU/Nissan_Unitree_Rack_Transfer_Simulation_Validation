"""Supported-release planner path (TRIM_PLACE_SUPPORTED_RELEASE): with the real PLACE_SETTINGS (retract_reverse=True) the flag-on
prefix must contain the set-down and the release opening, and the retract override must be recorded. Development; gate pending.
Data-gated like test_staged_search (TRIM_TEST_REC, TRIM_TEST_LIB); skipped when the records are absent."""
import unittest

import numpy as np

from . import insert_plan as ip
from .insert_plan import Unreachable
from . import transfer_place as tp
from .test_staged_search import HAVE_DATA, _inputs, _planner


@unittest.skipUnless(HAVE_DATA, 'seed 9312 records not set (TRIM_TEST_REC, TRIM_TEST_LIB)')
class SupportedReleaseStages(unittest.TestCase):
    def setUp(self):
        self._saved = ip.SUPPORTED_RELEASE
        ip.SUPPORTED_RELEASE = True          # the module reads the env at import; the test forces the flag

    def tearDown(self):
        ip.SUPPORTED_RELEASE = self._saved

    def test_flag_on_prefix_has_set_down_and_release_opening(self):
        cand, q, T = _inputs()
        q = np.r_[np.zeros(7), q]
        pl = _planner()
        kw = dict(tp.PLACE_SETTINGS)
        self.assertTrue(kw['retract_reverse'], 'the real settings are retract_reverse=True')
        st = pl._plan_prefix(q_hold=q, T_wrist_part=T, candidate=cand, **kw)
        names = [s[0] for s in st['stages']]
        self.assertIn('set-down', names)
        self.assertIsNotNone(st.get('opened_rel'), 'the release opening search ran')
        self.assertFalse(st['retract_reverse'], 'the supported release overrides retract_reverse')
        self.assertTrue(pl.report.get('retract_reverse_overridden'), 'the override is logged')

    def test_flag_off_prefix_has_no_set_down(self):
        ip.SUPPORTED_RELEASE = False
        cand, q, T = _inputs()
        q = np.r_[np.zeros(7), q]
        pl = _planner()
        st = pl._plan_prefix(q_hold=q, T_wrist_part=T, candidate=cand, **dict(tp.PLACE_SETTINGS))
        self.assertNotIn('set-down', [s[0] for s in st['stages']])
        self.assertNotIn('retract_reverse_overridden', pl.report)


    @unittest.skipUnless(HAVE_DATA, 'seed 9312 records not set (TRIM_TEST_REC, TRIM_TEST_LIB)')
    def test_tail_retract_names_its_rule_or_retracts(self):
        cand, q, T = _inputs()
        q = np.r_[np.zeros(7), q]
        pl = _planner()
        kw = dict(tp.PLACE_SETTINGS)
        st = pl._plan_prefix(q_hold=q, T_wrist_part=T, candidate=cand, **kw)
        try:
            segs = pl._plan_tail(st)
        except Unreachable as exc:
            msg = str(exc)
            self.assertTrue(msg.startswith('set-down release') or msg.startswith('retract lift-to-clear'), msg)
            self.assertEqual(pl.report.get('failure'), msg, 'a supported-release refusal names its rule in the report')
        else:
            self.assertIn('retract', [s[0] for s in segs])


class FibonacciDirections(unittest.TestCase):
    def test_unit_vectors_and_hemisphere_filter(self):
        dirs = ip._fib_dirs(64)
        self.assertEqual(len(dirs), 64)
        for u in dirs:
            self.assertAlmostEqual(float(np.linalg.norm(u)), 1.0, places=9)
        kept = [u for u in dirs if u[2] >= ip.RETRACT_DIR_MIN_Z]
        self.assertTrue(0 < len(kept) < 64)
        self.assertTrue(all(u[2] >= ip.RETRACT_DIR_MIN_Z for u in kept))


if __name__ == '__main__':
    unittest.main()
