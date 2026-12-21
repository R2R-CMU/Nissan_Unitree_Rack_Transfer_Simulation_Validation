"""Unit tests: the measured-finger hand-rack check (TRIM_PLACE_MEASURED_FINGERS, InsertPlanner.clear_fingers).
Only _stage_row is exercised, with a stub planner, so no model is loaded. Development."""
import unittest
from types import SimpleNamespace

import numpy as np

from trimstack import insert_plan as ip


class _Stub:
    """Just enough of InsertPlanner for _stage_row: records the posture each hand-rack query receives."""
    def __init__(self, clear_fingers=None):
        self.in_hand_pose_clear = False
        self.arm = SimpleNamespace(limit=np.ones(43))
        self.clear_fingers = clear_fingers
        self.seen = []

    def _clearance(self, q, rel):
        return 0.02, 0.02

    def _hand_rack(self, q):
        self.seen.append(np.array(q, float))
        return 0.005

    def _margin(self, q):
        return 0.3


def _row(stub, name, qs):
    return ip.InsertPlanner._stage_row(stub, name, qs, np.zeros((len(qs), 43)), 'full')


class MeasuredFingerTest(unittest.TestCase):
    def setUp(self):
        rng = np.random.default_rng(7)
        self.qs = [rng.normal(size=50) for _ in range(3)]
        self.meas = rng.normal(size=7)

    def test_flag_off_leaves_queries_unchanged(self):
        stub = _Stub(clear_fingers=None)
        _row(stub, 'insert', self.qs)
        for got, q in zip(stub.seen, self.qs):
            self.assertTrue(np.array_equal(got, q))

    def test_closed_stage_uses_measured_fingers_and_keeps_arm(self):
        stub = _Stub(clear_fingers=self.meas)
        _row(stub, 'insert', self.qs)
        for got, q in zip(stub.seen, self.qs):
            self.assertTrue(np.array_equal(got[:-7], q[:-7]))
            self.assertTrue(np.array_equal(got[-7:], self.meas))

    def test_open_stage_keeps_planned_fingers(self):
        stub = _Stub(clear_fingers=self.meas)
        _row(stub, 'release', self.qs)
        for got, q in zip(stub.seen, self.qs):
            self.assertTrue(np.array_equal(got, q))

    def test_commanded_posture_is_not_modified(self):
        stub = _Stub(clear_fingers=self.meas)
        before = [q.copy() for q in self.qs]
        _row(stub, 'insert', self.qs)
        for q, b in zip(self.qs, before):
            self.assertTrue(np.array_equal(q, b))


if __name__ == '__main__':
    unittest.main()
