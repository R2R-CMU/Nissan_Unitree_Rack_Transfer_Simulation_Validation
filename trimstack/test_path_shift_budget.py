"""Planner budget in simulated ticks (path_shift.homotopy). No wall clock is read by the decision: a stub cell and a stub
clock that raises prove it. Run: python -B -m trimstack.test_path_shift_budget"""
import unittest
from unittest import mock

import numpy as np

from . import path_shift as P


class StubCell:
    B0 = np.full(8, -10.0)
    B1 = np.full(8, 10.0)

    def _ik_ok(self, Tw, q, base_a):
        return np.asarray(q, float).copy(), 0.0, 0.0


class _Joint:
    def __init__(self, i):
        self.id = i


class _Model:
    def joint(self, name):
        return _Joint(0)

    jnt_range = np.tile(np.array([[-10.0, 10.0]]), (60, 1))


StubCell.m = _Model()


class Budget(unittest.TestCase):
    def setUp(self):
        self.q = np.zeros((4, 8))
        self.base = np.zeros((4, 6))
        self.Tw = np.eye(4)
        self.patch = mock.patch.object(P.B, 'cell', lambda: StubCell())
        self.patch.start()
        self.wrist = mock.patch.object(P, '_wrist_T', lambda b, q, F: np.eye(4))
        self.wrist.start()
        self.noclock = mock.patch.object(P.time, 'time', side_effect=AssertionError('wall clock read in a decision'))
        self.noclock.start()

    def tearDown(self):
        mock.patch.stopall()

    def test_enough_budget_gives_a_path_and_counts_ticks(self):
        Q, info = P.homotopy(self.q, self.base, np.zeros(6), None, budget_ticks=P.STEPS * 4 * P.TICKS_PER_SOLVE)
        self.assertEqual(Q.shape, (4, 8))
        self.assertEqual(info['planning_ticks'], P.STEPS * 4 * P.TICKS_PER_SOLVE)

    def test_one_tick_short_is_not_ready(self):
        with self.assertRaises(P.PathError) as cm:
            P.homotopy(self.q, self.base, np.zeros(6), None, budget_ticks=P.STEPS * 4 * P.TICKS_PER_SOLVE - 1)
        self.assertIn('not ready', str(cm.exception))

    def test_fallback_solves_are_charged(self):
        # a stub whose knot solves always fail forces the branch fallback: its seeds must count against the budget
        class Fail(StubCell):
            def _ik_ok(self, Tw, q, base_a):
                return np.asarray(q, float).copy(), 1e9, 0.0
        with mock.patch.object(P.B, 'cell', lambda: Fail()):
            with self.assertRaises(P.PathError) as cm:
                P.homotopy(self.q, self.base, np.zeros(6), None, budget_ticks=200)
            self.assertIn('not ready', str(cm.exception))

    def test_default_budget_is_eight_seconds(self):
        self.assertEqual(P.PLAN_BUDGET_TICKS, 8000)

    def test_same_result_for_any_budget_that_suffices(self):
        a, _ = P.homotopy(self.q, self.base, np.zeros(6), None, budget_ticks=10000)
        b, _ = P.homotopy(self.q, self.base, np.zeros(6), None, budget_ticks=P.STEPS * 4 * P.TICKS_PER_SOLVE)
        np.testing.assert_array_equal(a, b)


if __name__ == '__main__':
    unittest.main()
