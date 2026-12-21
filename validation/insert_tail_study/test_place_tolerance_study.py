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
            self.assertEqual(mine['reason'], '%s: %s' % (type(exc).__name__, str(exc)[:200]))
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


if __name__ == '__main__':
    unittest.main()
