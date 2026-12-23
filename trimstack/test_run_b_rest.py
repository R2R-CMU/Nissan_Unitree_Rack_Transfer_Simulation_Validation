"""Rest-only hook (TRIM_RUN_B=rest): gate start, feeding, record and refusal, with the feeder replaced by a fake. No clock."""
import os
import unittest

import numpy as np

from . import rest_feet as RF
from . import run_b_rest as RBR


class FakeCont:
    def __init__(self):
        self.wrist_req_done = False
        self.lines = []

    def log(self, msg):
        self.lines.append(msg)


class FakeFeeder:
    seq = []
    made = []

    def __init__(self, q, t_gate, b, odo, root):
        FakeFeeder.made.append((q, t_gate, b, list(odo), root))
        self.reason = 'fake'
        self.calls = []

    def tick(self, t, row, depth=None, t_depth=None):
        self.calls.append((t, np.asarray(row).shape, depth is not None))
        return FakeFeeder.seq.pop(0) if FakeFeeder.seq else None


def sens(**kw):
    d = dict(imu=[1.0, 0.0, 0.0, 0.0], odometry_xy=[-0.44, -0.07], rates=np.zeros(43), gyro=np.zeros(3), accel=np.zeros(3),
             depth=None, depth_t=None)
    d.update(kw)
    return d


class RestHookCases(unittest.TestCase):
    def setUp(self):
        self._orig = RF.GateFeeder
        RF.GateFeeder = FakeFeeder
        FakeFeeder.seq = []; FakeFeeder.made = []
        self._arm = os.environ.get('TRIM_INSERT_ARM_T')
        os.environ['TRIM_INSERT_ARM_T'] = '100'       # the arm holds during the measurement (the dry run setting)

    def tearDown(self):
        RF.GateFeeder = self._orig
        if self._arm is None:
            os.environ.pop('TRIM_INSERT_ARM_T', None)
        else:
            os.environ['TRIM_INSERT_ARM_T'] = self._arm

    def test_arm_starting_inside_the_window_refuses_the_start(self):
        os.environ['TRIM_INSERT_ARM_T'] = '2.0'
        c = FakeCont(); c.wrist_req_done = True; h = RBR.make_rest_hook(c, '/r')
        h(30.6, np.zeros(43), True, 'x', sens())
        self.assertEqual(h.state(), 'start_failed'); self.assertEqual(FakeFeeder.made, [])

    def test_feeder_error_ends_the_step_by_name(self):
        class Boom(FakeFeeder):
            def tick(self, t, row, depth=None, t_depth=None):
                raise ValueError('bad row')
        RF.GateFeeder = Boom
        c = FakeCont(); c.wrist_req_done = True; h = RBR.make_rest_hook(c, '/r')
        h(30.6, np.zeros(43), True, 'x', sens()); h(30.7, np.zeros(43), True, 'x', sens())
        self.assertEqual(h.state(), 'feeder_error')
        self.assertTrue(any('ValueError: bad row' in s for s in c.lines))

    def test_waits_for_the_gate_then_starts_once(self):
        c = FakeCont(); h = RBR.make_rest_hook(c, '/root')
        h(30.0, np.zeros(43), False, 'x', sens())
        self.assertEqual(FakeFeeder.made, []); self.assertEqual(h.state(), 'waiting_gate')
        c.wrist_req_done = True
        h(30.6, np.zeros(43), True, 'x', sens())
        self.assertEqual(len(FakeFeeder.made), 1); self.assertEqual(FakeFeeder.made[0][1], 30.6)
        self.assertAlmostEqual(FakeFeeder.made[0][2], 0.44)        # b_range = -odometry x
        self.assertEqual(FakeFeeder.made[0][4], '/root')

    def test_feeds_a_94_row_with_depth_only_on_its_tick(self):
        c = FakeCont(); c.wrist_req_done = True; h = RBR.make_rest_hook(c, '/r')
        h(30.6, np.zeros(43), True, 'x', sens())
        h(30.601, np.zeros(43), True, 'x', sens(depth=np.zeros((270, 480)), depth_t=30.601))
        h(30.602, np.zeros(43), True, 'x', sens())
        self.assertEqual(h.state(), 'feeding')

    def test_record_ends_the_hook_and_no_plan_is_entered(self):
        c = FakeCont(); c.wrist_req_done = True; h = RBR.make_rest_hook(c, '/r')
        h(30.6, np.zeros(43), True, 'x', sens())
        FakeFeeder.seq = [None, dict(x=-0.445, y=-0.067, z=0.0, yaw=13.5, t=31.7)]
        h(30.7, np.zeros(43), True, 'x', sens()); h(31.7, np.zeros(43), True, 'x', sens())
        self.assertEqual(h.state(), 'accepted')
        n = len(FakeFeeder.made); h(31.8, np.zeros(43), True, 'x', sens())
        self.assertEqual(h.state(), 'accepted'); self.assertEqual(len(FakeFeeder.made), n)
        self.assertTrue(any('plan is not entered' in s for s in c.lines))

    def test_not_measured_refuses_by_name(self):
        c = FakeCont(); c.wrist_req_done = True; h = RBR.make_rest_hook(c, '/r')
        h(30.6, np.zeros(43), True, 'x', sens())
        FakeFeeder.seq = ['not measured']
        h(34.6, np.zeros(43), True, 'x', sens())
        self.assertEqual(h.state(), 'not_measured')
        self.assertTrue(any('not measured' in s for s in c.lines))

    def test_missing_odometry_refuses_the_start(self):
        c = FakeCont(); c.wrist_req_done = True; h = RBR.make_rest_hook(c, '/r')
        h(30.6, np.zeros(43), True, 'x', sens(odometry_xy=None))
        self.assertEqual(h.state(), 'start_failed')
        self.assertEqual(FakeFeeder.made, [])


if __name__ == '__main__':
    unittest.main()
