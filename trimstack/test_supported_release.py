"""Supported-release planner path (TRIM_PLACE_SUPPORTED_RELEASE). Development; gate pending.
With the real PLACE_SETTINGS (retract_reverse=True) the flag-on prefix must contain the set-down and the release opening, the
retract override must be recorded, and the tail must refuse under a named rule or retract. The inputs are built as
insert_bench.plan_variant builds them for the staged run (hold run, dock base, torso end), so the values match that run.
The staged-input tests are data-gated (TRIM_HOLD_RUN, TRIM_CANDIDATE_LIB, TRIM_ROOT) and skip otherwise; the constant and Fibonacci tests always run."""
import os
import re
import unittest

import numpy as np

from . import insert_plan as ip
from . import transfer_place as tp
from .motion import Unreachable

CANDIDATE = 'part1-83-66784-c80'
NEEDED = ('TRIM_HOLD_RUN', 'TRIM_CANDIDATE_LIB', 'TRIM_ROOT')
HAVE = all(os.environ.get(k) for k in NEEDED)


def _staged_inputs():
    """(candidate, q_hold, T_truth, planner) exactly as insert_bench.plan_variant builds them for the staged run."""
    from . import insert_bench as ib
    import json
    cand = next(c for c in json.loads(ib.CANDIDATE_LIB.read_text())['candidates'] if c['id'] == CANDIDATE)
    m = ib.model(ib.scene_for('S15', 'standard', True, ib.ROOT))
    q_hold, T_truth, _Tw = ib.hold_frames(m, ib.HOLD_RUN)
    pl = ip.InsertPlanner(ib.ROOT, 'D01', ib.DOCK_BASE, torso_align=np.array([-0.2, 0., 0.]),
                          torso_end=np.array([0.85, 0.30, 0.40]), z_c=tp.PLACE_ZC_PART1_D01)
    pl.arm.ik_restart = tp.IK_RESTART
    return cand, np.asarray(q_hold, float), np.asarray(T_truth, float), pl



@unittest.skipUnless(HAVE, 'staged-run records not set (TRIM_HOLD_RUN, TRIM_CANDIDATE_LIB, TRIM_ROOT)')
class SupportedReleaseStages(unittest.TestCase):
    """Stage and reconciliation tests run with the 3/2 mm rule (monkeypatched, labelled), so the prefix can reach the tail."""
    def setUp(self):
        self._saved = (ip.SUPPORTED_RELEASE, ip.BODY_BUDGET_RACK_MM, ip.BODY_BUDGET_PART_MM, ip.SLOT_CAL_T_MM,
                       ip.IN_HAND_T_MM, ip.IN_HAND_R_DEG)
        ip.SUPPORTED_RELEASE = True          # the module reads the env at import; the test forces the flag
        ip.BODY_BUDGET_RACK_MM, ip.BODY_BUDGET_PART_MM = {}, {}   # the 3/2 mm rule with no budgets (NOTES 39c)
        ip.SLOT_CAL_T_MM, ip.IN_HAND_T_MM, ip.IN_HAND_R_DEG = 0.0, 0.0, 0.0   # and no slot-cal or in-hand term (pre-39i/39j regime)

    def tearDown(self):
        (ip.SUPPORTED_RELEASE, ip.BODY_BUDGET_RACK_MM, ip.BODY_BUDGET_PART_MM, ip.SLOT_CAL_T_MM,
         ip.IN_HAND_T_MM, ip.IN_HAND_R_DEG) = self._saved

    def test_flag_on_prefix_has_set_down_and_release_opening(self):
        cand, q, T, pl = _staged_inputs()
        st = pl._plan_prefix(q_hold=q, T_wrist_part=T, candidate=cand, **dict(tp.PLACE_SETTINGS))
        names = [s[0] for s in st['stages']]
        self.assertIn('set-down', names)
        self.assertIsNotNone(st.get('opened_rel'), 'the release opening search ran')
        self.assertFalse(st['retract_reverse'], 'the supported release overrides retract_reverse')
        self.assertTrue(pl.report.get('retract_reverse_overridden'), 'the override is logged')

    def test_tail_refusal_matches_staged_value(self):
        """Reconciliation: the release-posture hand-to-rack value on these inputs is the staged run's 1.95 mm (NOTES 39c)."""
        cand, q, T, pl = _staged_inputs()
        st = pl._plan_prefix(q_hold=q, T_wrist_part=T, candidate=cand, **dict(tp.PLACE_SETTINGS))
        with self.assertRaises(Unreachable) as cm:
            pl._plan_tail(st)          # under the 3/2 mm rule the release posture (1.95 mm) must refuse
        msg = str(cm.exception)
        self.assertTrue(msg.startswith('set-down release'), msg)
        self.assertEqual(pl.report.get('failure'), msg, 'a supported-release refusal names its rule in the report')
        m = re.search(r'hand-rack ([-0-9.]+) mm', msg)
        self.assertIsNotNone(m, msg)
        self.assertAlmostEqual(float(m.group(1)), 1.95, delta=0.05)

    def test_flag_off_prefix_has_no_set_down(self):
        ip.SUPPORTED_RELEASE = False
        cand, q, T, pl = _staged_inputs()
        st = pl._plan_prefix(q_hold=q, T_wrist_part=T, candidate=cand, **dict(tp.PLACE_SETTINGS))
        self.assertNotIn('set-down', [s[0] for s in st['stages']])
        self.assertNotIn('retract_reverse_overridden', pl.report)


class PreRegisteredMargins(unittest.TestCase):
    def test_margins_split_by_pair_kind(self):
        # NOTES 39l: hand-rack has NO in-hand term; hand-part and part-rack do
        self.assertEqual(ip.SLOT_CAL_T_MM, 4.76)
        self.assertEqual(ip.IN_HAND_T_MM, 3.3988)
        self.assertAlmostEqual(ip._margin_mm('right_wrist_yaw_link', 'rack'), 7.068, places=2)
        self.assertAlmostEqual(ip._margin_mm('right_hand_index_1_link', 'rack'), 8.482, places=2)
        self.assertAlmostEqual(ip._margin_mm('right_wrist_yaw_link', 'rack', lever_m=0.36),
                               ip._margin_mm('right_wrist_yaw_link', 'rack'), places=9)   # the lever does not enter hand-rack
        self.assertAlmostEqual(ip._margin_mm('right_hand_thumb_2_link', 'part'), 7.80, places=2)
        self.assertGreater(ip._margin_mm('right_hand_thumb_2_link', 'part', lever_m=0.3),
                           ip._margin_mm('right_hand_thumb_2_link', 'part'))
        self.assertGreater(ip._margin_mm('x', 'partrack', lever_m=0.6), ip._margin_mm('x', 'partrack', lever_m=0.3))
        with self.assertRaises(ValueError):
            ip._margin_mm('x', 'shelf')

    @unittest.skipUnless(HAVE, 'staged-run records not set (TRIM_HOLD_RUN, TRIM_CANDIDATE_LIB, TRIM_ROOT)')
    def test_release_refuses_by_name_under_the_registered_margins(self):
        saved = ip.SUPPORTED_RELEASE
        ip.SUPPORTED_RELEASE = True
        try:
            cand, q, T, pl = _staged_inputs()
            with self.assertRaises(Unreachable) as cm:
                pl._plan_prefix(q_hold=q, T_wrist_part=T, candidate=cand, **dict(tp.PLACE_SETTINGS))
            self.assertIn('cannot break part contact', str(cm.exception))
        finally:
            ip.SUPPORTED_RELEASE = saved


class InHandConvention(unittest.TestCase):
    def test_prior_is_the_inverse_of_T_part_hand(self):   # a definition check; the convention itself is the data test below
        H = np.array([[0., -1., 0., 0.3], [1., 0., 0., 0.02], [0., 0., 1., -0.05], [0., 0., 0., 1.]])
        prior = ip.candidate_in_hand_prior({'T_part_hand': H.tolist()})
        self.assertTrue(np.allclose(prior @ H, np.eye(4), atol=1e-9))

    @unittest.skipUnless(HAVE, 'staged-run records not set (TRIM_HOLD_RUN, TRIM_CANDIDATE_LIB, TRIM_ROOT)')
    def test_inverse_is_closer_to_the_hold_than_the_direct_form(self):
        from . import insert_bench as ib
        import json
        from scipy.spatial.transform import Rotation as Rr
        cand = next((c for c in json.loads(ib.CANDIDATE_LIB.read_text())['candidates'] if c['id'] == CANDIDATE), None)
        self.assertIsNotNone(cand, 'candidate %s missing from the library' % CANDIDATE)
        m = ib.model(ib.scene_for('S15', 'standard', True, ib.ROOT))
        _q, T_truth, _Tw = ib.hold_frames(m, ib.HOLD_RUN)
        T_truth = np.asarray(T_truth, float)
        H = np.asarray(cand['T_part_hand'], float)
        prior = ip.candidate_in_hand_prior(cand)
        d_inv = np.linalg.norm(prior[:3, 3] - T_truth[:3, 3])
        d_dir = np.linalg.norm(H[:3, 3] - T_truth[:3, 3])
        ang = np.degrees(np.linalg.norm(Rr.from_matrix(prior[:3, :3].T @ T_truth[:3, :3]).as_rotvec()))
        self.assertLess(d_inv, d_dir)
        # NOTES 39f: 45.6 mm and 15.2 deg for this recorded hold; the bounds are loose and tied to that hold run (a different
        # TRIM_HOLD_RUN can move them without a regression)
        self.assertLess(d_inv, 0.06, 'the hold residual is 45.6 mm for hh-r2 (NOTES 39f)')
        self.assertLess(ang, 20.0, 'the hold residual is 15.2 deg for hh-r2 (NOTES 39f)')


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
