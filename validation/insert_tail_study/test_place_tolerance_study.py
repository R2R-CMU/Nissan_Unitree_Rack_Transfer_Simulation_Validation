"""Unit tests for place_tolerance_study.py (planner only). Needs TRIM_ROOT (frozen release); skipped otherwise."""
import os
import unittest
from pathlib import Path

import sys

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import place_tolerance_study as pts


def tp_failure_of(inp, base, T):
    # the planner's own failure text, from a direct planner call (same inputs as plan_cell)
    from trimstack import insert_bench as ib, transfer_place as tp
    from trimstack.insert_plan import InsertPlanner
    pl = InsertPlanner(ib.ROOT, 'D01', base, torso_align=np.array([-0.2, 0., 0.]), torso_end=np.array([0.85, 0.30, 0.40]),
                       z_c=tp.PLACE_ZC_PART1_D01, part_id='part1')
    pl.arm.ik_restart = tp.IK_RESTART
    pl.clear_fingers = inp['plan_joints'][-7:].copy() if tp.MEASURED_FINGERS else None
    q = np.zeros(50); q[7:50] = inp['plan_joints']
    try:
        pl.plan(q, np.asarray(T, float), inp['candidate'], **tp.PLACE_SETTINGS)
    except Exception:
        pass
    return pl.report.get('failure')


@unittest.skipUnless(os.environ.get('TRIM_ROOT'), 'TRIM_ROOT not set')
class ZeroOffsetReproducesCarryPlan(unittest.TestCase):
    def test_zero_offset_base_is_dock_base(self):
        from trimstack import insert_bench as ib
        np.testing.assert_allclose(pts.base_offset(0., 0., 0.), ib.DOCK_BASE, rtol=0, atol=1e-12)

    def test_zero_cell_matches_transfer_place_plan_insert(self):
        from trimstack import insert_bench as ib, transfer_place as tp
        inp = pts.load_inputs()
        T = inp['T_E']
        mine = pts.plan_cell(inp, ib.DOCK_BASE, T)
        try:
            segs, _ = tp.plan_insert(ib.ROOT, ib.DOCK_BASE, T, inp['plan_joints'], inp['candidate'], inp['order'],
                                     dest_slot='D01', part_id='part1')
            self.assertTrue(mine['feasible'])
            self.assertEqual(len(segs), len(mine['segments']))
            for a, b in zip(segs, mine['segments']):
                self.assertEqual(a[0], b[0])
                np.testing.assert_array_equal(np.asarray(a[2]), np.asarray(b[2]))
                np.testing.assert_array_equal(np.asarray(a[3]), np.asarray(b[3]))
        except Exception as exc:
            self.assertFalse(mine['feasible'])
            self.assertEqual(mine['reason'], '%s: %s' % (type(exc).__name__, str(exc)))
        self.assertEqual(mine['report_failure'], tp_failure_of(inp, ib.DOCK_BASE, T))


class PerturbationSet(unittest.TestCase):
    def test_seven_cases_and_rotation_is_proper(self):
        T = np.eye(4)
        cases = pts.perturbations(T)
        self.assertEqual(len(cases), 7)
        for name, M in cases:
            R = M[:3, :3]
            np.testing.assert_allclose(R @ R.T, np.eye(3), atol=1e-12)
            self.assertAlmostEqual(np.linalg.det(R), 1.0, places=12, msg=name)


class RobustCaseSet(unittest.TestCase):
    """NOTES 39aw: the planner's in-hand case set equals the study's (same seven cases, same construction)."""

    def test_planner_cases_match_study_perturbations(self):
        from trimstack.insert_plan import robust_in_hand_cases
        rng = np.random.default_rng(0)
        T = np.eye(4)
        T[:3, :3] = pts.Rot.from_rotvec(rng.normal(size=3)).as_matrix()
        T[:3, 3] = rng.normal(size=3) * 0.1
        mine = robust_in_hand_cases(T)
        theirs = pts.perturbations(T)
        self.assertEqual([n for n, _ in mine], [n for n, _ in theirs])
        for (n, A), (_, B) in zip(mine, theirs):
            np.testing.assert_allclose(A, B, atol=1e-15, err_msg=n)


@unittest.skipUnless(os.environ.get('TRIM_ROOT'), 'TRIM_ROOT not set')
class ReleaseRobustOption(unittest.TestCase):
    """NOTES 39aw: default-off option. Flag-off identity, the guard, and the refusal text of the failed development option."""

    def test_guard_refuses_push_with_release_robust(self):
        from trimstack import insert_bench as ib, transfer_place as tp
        from trimstack.insert_plan import InsertPlanner
        inp = pts.load_inputs()
        pl = InsertPlanner(ib.ROOT, 'D01', ib.DOCK_BASE, torso_align=np.array([-0.2, 0., 0.]),
                           torso_end=np.array([0.85, 0.30, 0.40]), z_c=tp.PLACE_ZC_PART1_D01, part_id='part1')
        q = np.zeros(50); q[7:50] = inp['plan_joints']
        settings = dict(tp.PLACE_SETTINGS, push=dict(frac=.5, dy=0., dz=0.), release_robust=True)
        with self.assertRaisesRegex(ValueError, 'release_robust'):
            pl.plan(q, np.asarray(inp['T_E'], float), inp['candidate'], **settings)

    @unittest.skipIf(os.environ.get('TRIM_RELEASE_ROBUST') == '1', 'the environment turns the option on')
    def test_flag_off_identity_on_E_origin_and_truth_free_N_origin(self):
        # the option off (key absent, or explicitly False) must give the same plan result as the current construction
        from trimstack import insert_bench as ib, transfer_place as tp
        inp = pts.load_inputs()
        for name, T in (('E', inp['T_E']), ('N', inp['T_N'])):
            base_r = pts.plan_cell(inp, ib.DOCK_BASE, T, settings=dict(tp.PLACE_SETTINGS))
            off_r = pts.plan_cell(inp, ib.DOCK_BASE, T, settings=dict(tp.PLACE_SETTINGS, release_robust=False))
            self.assertEqual(base_r['feasible'], off_r['feasible'], name)
            self.assertEqual(base_r['reason'], off_r['reason'], name)
            self.assertEqual(base_r['report_failure'], off_r['report_failure'], name)
            if base_r['feasible']:
                self.assertEqual(len(base_r['segments']), len(off_r['segments']))
                for a, b in zip(base_r['segments'], off_r['segments']):
                    self.assertEqual(a[0], b[0])
                    np.testing.assert_array_equal(np.asarray(a[2]), np.asarray(b[2]))
                    np.testing.assert_array_equal(np.asarray(a[3]), np.asarray(b[3]))

    @unittest.skipIf(os.environ.get('TRIM_RELEASE_ROBUST') == '1', 'the environment turns the option on')
    def test_flag_off_E_origin_reproduces_39av_refusal(self):
        # 39av (committed record): the current construction refuses the E nominal at the origin on the retract
        from trimstack import insert_bench as ib, transfer_place as tp
        inp = pts.load_inputs()
        mine = pts.plan_cell(inp, ib.DOCK_BASE, inp['T_E'], settings=dict(tp.PLACE_SETTINGS))
        self.assertFalse(mine['feasible'])
        self.assertEqual(mine['reason'], 'Unreachable: retract: hand penetrates the released part by 0.99 mm')




class ProfileAndMargin(unittest.TestCase):
    """NOTES 39az: profile selection, profile environments, and the margin parsed from the planner's own refusal text."""

    def test_profile_from_argv(self):
        self.assertEqual(pts._profile_from_argv(['out.jsonl']), 'study')
        self.assertEqual(pts._profile_from_argv(['out.jsonl', '--profile', 'engine']), 'engine')
        self.assertEqual(pts._profile_from_argv(['--profile=bench-ms', 'out.jsonl']), 'bench-ms')

    def test_profile_environments(self):
        flags = [k for k in pts._OFF]
        for name, env in pts.PROFILES.items():
            self.assertEqual(sorted(env), sorted(set(pts._OFF) | set(env)), name)      # every planner flag set explicitly
            for k in flags:
                self.assertIn(env[k], ('0', '1'), (name, k))
        self.assertEqual(pts.PROFILES['engine']['TRIM_PLACE_MEASURED_FINGERS'], '0')
        self.assertEqual(pts.PROFILES['engine']['TRIM_PLACE_STAGED_SEARCH'], '0')
        self.assertEqual(pts.PROFILES['engine-staged']['TRIM_PLACE_STAGED_SEARCH'], '1')
        self.assertEqual(pts.PROFILES['study']['TRIM_PLACE_MEASURED_FINGERS'], '1')
        for k in ('TRIM_PLACE_SUPPORTED_RELEASE', 'TRIM_RELEASE_SWEPT', 'TRIM_RELEASE_START_DEPTH',
                  'TRIM_SETDOWN_PRELOAD', 'TRIM_RETRACT_REVERSED'):
            self.assertEqual(pts.PROFILES['bench-ms'][k], '1', k)
            self.assertEqual(pts.PROFILES['study'][k], '0', k)                          # the study record has no release rule

    def test_parse_margin(self):
        t1 = ('retract reversed: no common opening keeps the reversed path clear; best u 1.00: part start-depth at '
              'right_hand_index_1_link, distance -2.51 mm against its limit -1.22 mm, path fraction 0.20')
        self.assertAlmostEqual(pts.parse_margin(t1), -1.29, places=9)
        self.assertAlmostEqual(pts.parse_margin('retract: hand penetrates the released part by 0.99 mm'), -0.99, places=9)
        self.assertIsNone(pts.parse_margin('rack or self collision: target_cheek0_1, right_hand_middle_0_link'))
        self.assertIsNone(pts.parse_margin(None))
        self.assertIsNone(pts.parse_margin('release posture: part penetration -0.50 mm at x', start_depth=True))
        self.assertAlmostEqual(pts.parse_margin('release posture: part penetration -0.50 mm at x'), -0.5, places=9)
        self.assertIsNone(pts.parse_margin('walk posture: rack or self collision: target_row1_shelf'))
        self.assertEqual({k for k, v in pts.PROFILES['bench-ms'].items() if v == '1'}, set(pts._BENCH_RELEASE))
        self.assertFalse({k for k, v in pts.PROFILES['engine'].items() if v == '1'})


if __name__ == '__main__':
    unittest.main()
