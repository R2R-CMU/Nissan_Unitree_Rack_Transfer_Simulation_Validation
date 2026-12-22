"""Unit tests for trimstack.fast_replan (FASTPLAN_NOTES.md). They need no data. The identity test (replay of the prepared
plan against the planner's own rows) runs in the validation harness, which has the planner instance.

Run: python -B -m unittest trimstack.test_fast_replan
"""
import os
import unittest

import numpy as np

from trimstack import fast_replan as FR
from trimstack import insert_plan as IP


def _row(stage, clear=10., hand=10., hp=None):
    return dict(stage=stage, clear_rack_min_mm=clear, hand_rack_min_mm=hand, hand_part_min_mm=hp, margin_min_rad=0.1)


class GateTests(unittest.TestCase):
    def test_clean_plan_passes(self):
        rows = [_row('raise trim'), _row('insert', clear=7.96), _row('set-down', clear=-0.27, hp=None),
                _row('release', clear=-0.27, hp=3.0), _row('retract', clear=0.02, hp=-0.17)]
        names = [r['stage'] for r in rows]
        self.assertIsNone(FR.gates(rows, names, retract_reversed=True, press_mm=0.4, hand_part_exempt=('push',)))

    def test_hand_part_penetration_refused_except_reversed_retract(self):
        rows = [_row('release', hp=-0.5)]
        self.assertEqual(FR.gates(rows, ['release'], retract_reversed=False, press_mm=0.)[1], 'release')
        rows = [_row('retract', hp=-0.5)]
        self.assertIsNone(FR.gates(rows, ['retract'], retract_reversed=True, press_mm=0.))

    def test_push_exempt_from_hand_part(self):
        rows = [_row('push', hp=-1.0)]
        self.assertIsNone(FR.gates(rows, ['push'], retract_reversed=False, press_mm=0., hand_part_exempt=('push',)))

    def test_part_rack_press_allowance_only_at_set_down_and_release(self):
        rows = [_row('set-down', clear=-0.3), _row('release', clear=-0.3)]
        names = ['set-down', 'release']
        self.assertIsNone(FR.gates(rows, names, retract_reversed=True, press_mm=0.4))
        self.assertEqual(FR.gates(rows, names, retract_reversed=False, press_mm=0.4)[1], 'set-down')
        rows = [_row('insert', clear=-0.3)]
        self.assertEqual(FR.gates(rows, ['insert'], retract_reversed=True, press_mm=0.4)[1], 'insert')

    def test_hand_rack_negative_refused(self):
        rows = [_row('insert', hand=-0.1)]
        self.assertEqual(FR.gates(rows, ['insert'], retract_reversed=False, press_mm=0.)[1], 'insert')

    def test_track_discontinuity(self):
        qs = np.zeros((3, 50))
        qs[2, 40] = 0.5
        with self.assertRaises(FR.FastReject) as cm:
            FR.track_check(qs, 'insert')
        self.assertEqual(cm.exception.stage, 'insert')
        FR.track_check(np.zeros((3, 50)), 'insert')

    def test_constants_match_planner(self):
        self.assertEqual(FR.TRACK_STEP_MAX, .28)
        self.assertEqual(FR.BRANCH_STEP_MAX, .12)
        self.assertEqual(FR.ARM, slice(36, 43))
        self.assertEqual(FR.WAIST_MARGIN_RAD, IP.WAIST_MARGIN_RAD)

    def test_reject_names_stage(self):
        e = FR.FastReject('IK: x', 'insert')
        self.assertIn('[insert]', str(e))
        self.assertEqual(e.reason, 'IK: x')


class JointOrderTests(unittest.TestCase):
    """Actuator to qpos order of the workcell model (addendum 3, item 5): shift by 7, except actuators 39 to 42 which map
    to qpos 48, 49, 46, 47. Needs the model (TRIM_ROOT and TRIM_MODELS); skipped otherwise."""

    def test_actuator_to_qpos(self):
        if not (os.environ.get('TRIM_ROOT') and os.environ.get('TRIM_MODELS') and os.environ.get('TRIM_CANDIDATE_LIB')):
            raise unittest.SkipTest('TRIM_ROOT and TRIM_MODELS not set')
        from trimstack import insert_bench as IB
        m = IB.model(IB.scene_for('S15', 'standard', True, os.environ['TRIM_ROOT']))
        adr = [int(m.jnt_qposadr[t]) for t in m.actuator_trnid[:, 0]]
        expect = [i + 7 for i in range(39)] + [48, 49, 46, 47]
        self.assertEqual(adr, expect)


class PlannerCaseTests(unittest.TestCase):
    """Integration tests on one prepared planner case. They need the model (TRIM_ROOT, TRIM_MODELS) and a case builder
    module directory in FASTPLAN_HARNESS (module fp_case with make_case(prep_t) returning the dict used below). Skipped
    otherwise. The case builder runs one full planner call (about 25 s)."""

    @classmethod
    def setUpClass(cls):
        if not (os.environ.get('TRIM_ROOT') and os.environ.get('TRIM_MODELS') and os.environ.get('TRIM_CANDIDATE_LIB') and os.environ.get('FASTPLAN_HARNESS')):
            raise unittest.SkipTest('TRIM_ROOT, TRIM_MODELS and FASTPLAN_HARNESS not set')
        import sys
        sys.path.insert(0, os.environ['FASTPLAN_HARNESS'])
        import fp_case
        cls.case = fp_case.make_case(0.0)

    def test_identity_reproduces_planner_rows(self):
        c = self.case
        out, rec = FR.replan(c['prep'], c['planner'], c['base0'], c['inh0'], c['qn0'])
        for a, b in zip(c['rep']['stages'], rec['stages'][1:]):
            for k in ('clear_rack_min_mm', 'hand_rack_min_mm'):
                self.assertLess(abs(a[k] - b[k]), 0.05, (a['stage'], k))

    def test_bridge_is_checked_and_timed(self):
        c = self.case
        out, rec = FR.replan(c['prep'], c['planner'], c['base0'], c['inh0'], c['qn0'])   # pre-raise inputs: accepted
        self.assertEqual(out[0][0], 'bridge')
        self.assertLessEqual(rec['bridge_max_step_rad'], FR.TRACK_STEP_MAX)
        self.assertGreater(rec['bridge_s'], 0.)

    def test_release_no_jump_for_inhand_error(self):
        c = self.case
        pl, prep = c['planner'], c['prep']
        for dx in (.003, -.003):
            T = np.array(c['inh0'], float); T[0, 3] += dx
            try:
                out, rec = FR.replan(prep, pl, c['base0'], T, c['qn0'])
            except FR.FastReject as e:
                self.skipTest('refused for another reason: %s' % e)
            flat, flags = [], []
            for (n, s_, qn), F in zip(rec['qpos'][1:], prep['in_hand']):
                flat += list(qn); flags += list(F)
            t = flags.index(False)              # first sample after the part has left the hand
            p_last = pl._fk(flat[t - 1])[0]
            p_next = pl._fk(flat[t])[0]
            self.assertLess(1e3 * float(np.linalg.norm(p_next - p_last)), 1.5, 'hand step at release (dx=%s)' % dx)

    def test_restoration(self):
        c = self.case
        pl = c['planner']
        pb = pl.part_body
        Twp, pos, quat, rep = np.array(pl.T_wp, float), pl.m.body_pos[pb].copy(), pl.m.body_quat[pb].copy(), pl.report
        try:
            FR.replan(c['prep'], pl, c['base'], c['inh'], c['qn'])
        except FR.FastReject:
            pass
        np.testing.assert_allclose(pl.T_wp, Twp)
        np.testing.assert_allclose(pl.m.body_pos[pb], pos)
        np.testing.assert_allclose(pl.m.body_quat[pb], quat)
        self.assertIs(pl.report, rep)

    def _inh_error(self, dt_mm=(0., 0., 0.), rot_deg=(0., 0., 0.)):
        from scipy.spatial.transform import Rotation as Rot
        T = np.array(self.case['inh0'], float)
        T[:3, :3] = T[:3, :3] @ Rot.from_rotvec(np.radians(rot_deg)).as_matrix()     # rotation in the part frame
        T[:3, 3] += np.asarray(dt_mm, float) * 1e-3
        return T

    def test_reviewer_cases_are_refused(self):
        """Reversed-retract start depth: in-hand errors the earlier review showed accepted by mistake (4.07 mm, 3.95 mm)."""
        c = self.case
        for rot in ((0., -2., 0.), (0., 0., 2.)):
            with self.assertRaises(FR.FastReject, msg='rot %s' % (rot,)) as cm:
                FR.replan(c['prep'], c['planner'], c['base0'], self._inh_error(rot_deg=rot), c['qn0'])
            self.assertIn('reversed retract', cm.exception.reason, rot)

    def test_translation_and_rotation_errors(self):
        """Each error either passes every planner check (then the hand must not jump at release) or is refused."""
        c = self.case
        pl, prep = c['planner'], c['prep']
        cases = [dict(dt_mm=(0., 3., 0.)), dict(dt_mm=(0., -3., 0.)), dict(dt_mm=(0., 0., 3.)), dict(dt_mm=(0., 0., -3.)),
                 dict(rot_deg=(0., 2., 0.)), dict(rot_deg=(2., 0., 0.)), dict(rot_deg=(0., 0., -2.))]
        outcomes = {}
        for kw in cases:
            try:
                out, rec = FR.replan(prep, pl, c['base0'], self._inh_error(**kw), c['qn0'])
            except FR.FastReject as e:
                outcomes[str(kw)] = 'refused: ' + e.reason
                continue
            outcomes[str(kw)] = 'accepted'
            flat, flags = [], []
            for (n, s_, qn), F in zip(rec['qpos'][1:], prep['in_hand']):
                flat += list(qn); flags += list(F)
            t = flags.index(False)
            jump = 1e3 * float(np.linalg.norm(pl._fk(flat[t])[0] - pl._fk(flat[t - 1])[0]))
            self.assertLess(jump, 1.5, kw)
        print('\nin-hand error outcomes (base0):', outcomes)
        self.assertEqual(len(outcomes), len(cases))



if __name__ == '__main__':
    unittest.main()
