"""Rest-only hook (TRIM_RUN_B=rest): gate start, feeding, result, standing to the end, and the one summary line in each case.
The feeder is replaced by a fake (no model, no clock)."""
import os
import unittest
from unittest import mock

import numpy as np

from . import rest_feet as RF
from . import run_b_rest as RBR

T0 = 30.64
HOLD = 8.0


class FakeCont:
    def __init__(self, gate=True):
        self.wrist_req_done = gate
        self.t0 = T0
        self.hold_s = HOLD
        self.lines = []

    def log(self, msg):
        self.lines.append(msg)

    def summaries(self):
        return [s for s in self.lines if s.startswith('run B rest: result:')]


class FakeFeeder:
    seq = []
    made = []

    def __init__(self, q, t_gate, b, odo, root, full_res=False):
        FakeFeeder.made.append((q, t_gate, b, list(odo), root, full_res))
        self.reason = 'fake'

    def tick(self, t, row, depth=None, t_depth=None):
        if not FakeFeeder.seq:
            return None
        v = FakeFeeder.seq.pop(0)
        if isinstance(v, BaseException):
            raise v
        return v


class Boom(FakeFeeder):
    def tick(self, t, row, depth=None, t_depth=None):
        raise ValueError('bad row')


def sens(odo=(-0.44, -0.07), imu=(1.0, 0.0, 0.0, 0.0)):
    return dict(imu=list(imu), odometry_xy=None if odo is None else list(odo), rates=np.zeros(43), gyro=np.zeros(3),
                accel=np.zeros(3), depth=None, depth_t=None)


def run(cont, hook, t_from=T0, t_to=T0 + HOLD + 0.5, step=0.1, odo=(-0.44, -0.07)):
    n = int(round((t_to - t_from) / step))
    calls = 0
    for i in range(n + 1):
        t = round(t_from + i * step, 3)
        hook(t, np.zeros(43), False, 'x', sens(odo=odo))
        calls += 1
    return calls


class RestHook(unittest.TestCase):
    def setUp(self):
        self._orig = RF.GateFeeder
        RF.GateFeeder = FakeFeeder
        FakeFeeder.seq = []; FakeFeeder.made = []
        self._stand = os.environ.pop('TRIM_RUN_B_STAND_LOG', None)
        self._depth = os.environ.pop('TRIM_RUN_B_DEPTH', None)

    def tearDown(self):
        RF.GateFeeder = self._orig
        if self._depth is not None:
            os.environ['TRIM_RUN_B_DEPTH'] = self._depth
        if self._stand is not None:
            os.environ['TRIM_RUN_B_STAND_LOG'] = self._stand

    def gated(self, cont):
        """Gate opens at T0 + 0.5 s (the flag is set and the sensors are there)."""
        hook = RBR.make_rest_hook(cont, '/r')
        cont.wrist_req_done = True
        return hook

    def test_accepted_summary_once_and_standing_to_the_end(self):
        c = FakeCont(gate=False); hook = RBR.make_rest_hook(c, '/r')
        for t in (T0, T0 + 0.1):
            hook(t, np.zeros(43), False, 'x', sens())
        c.wrist_req_done = True
        FakeFeeder.seq = [None, None, dict(x=-0.445, y=-0.067, z=0.0, yaw=13.5, t=T0 + 1.1)]
        run(c, hook, t_from=T0 + 0.2)
        self.assertEqual(hook.state(), 'accepted')
        s = c.summaries()
        self.assertEqual(len(s), 1); self.assertIn('result: accepted', s[0]); self.assertIn('result at 31.740 s', s[0]); self.assertIn('0.900 s after the gate', s[0])
        self.assertIn('run end %.3f' % (T0 + HOLD), s[0])
        self.assertTrue(any('plan is not entered' in x for x in c.lines))
        self.assertTrue(hook.summary_done())

    def test_the_gate_line_names_the_window_and_its_bound(self):
        """The line of the output from which a replay takes the start position also says which window of the edge points the program has, and the declared bound of the own place that belongs to it."""
        for word, bound in (('floor', 'x 10.3, y 10.8 mm'), ('pelvis', 'x 13.9, y 12.4 mm')):
            with self.subTest(word), mock.patch.object(RF.RP, 'EDGE_WINDOW', word):
                c = FakeCont(); FakeFeeder.seq = []; hook = RBR.make_rest_hook(c, '/r'); hook(T0, np.zeros(43), False, 'x', sens()); line = [x for x in c.lines if 'gate open at' in x]; self.assertEqual(len(line), 1); self.assertTrue(line[0].endswith('; window of the edge points %s, declared bound %s' % (word, bound)), line)

    def test_not_measured_summary(self):
        c = FakeCont(); hook = RBR.make_rest_hook(c, '/r')
        hook(T0 + 0.1, np.zeros(43), False, 'x', sens())   # gate open
        FakeFeeder.seq = ['not measured']
        run(c, hook, t_from=T0 + 0.2)
        s = c.summaries()
        self.assertEqual(len(s), 1); self.assertIn('result: not measured', s[0])

    def test_start_failed_summary(self):
        c = FakeCont(); hook = RBR.make_rest_hook(c, '/r')
        for t in (T0 + 0.1, T0 + 0.2):
            hook(t, np.zeros(43), False, 'x', sens(odo=None))
        run(c, hook, t_from=T0 + 0.3, odo=None)
        s = c.summaries()
        self.assertEqual(len(s), 1); self.assertIn('result: start failed', s[0])
        self.assertEqual(FakeFeeder.made, [])

    def test_feeder_error_summary_and_run_stands_on(self):
        c = FakeCont(); FakeFeeder.seq = []
        RF.GateFeeder = Boom
        hook = RBR.make_rest_hook(c, '/r')
        hook(T0 + 0.1, np.zeros(43), False, 'x', sens())
        run(c, hook, t_from=T0 + 0.2)
        s = c.summaries()
        self.assertEqual(len(s), 1); self.assertIn('result: feeder error', s[0])
        self.assertTrue(any('ValueError: bad row' in x for x in c.lines))

    def test_no_gate_summary(self):
        c = FakeCont(gate=False); hook = RBR.make_rest_hook(c, '/r')
        run(c, hook, t_from=T0 + 0.1)
        s = c.summaries()
        self.assertEqual(len(s), 1); self.assertIn('result: no result (gate not reached)', s[0])
        self.assertIn('gate at none', s[0])

    def test_summary_not_before_the_end(self):
        c = FakeCont(); hook = RBR.make_rest_hook(c, '/r')
        run(c, hook, t_from=T0 + 0.1, t_to=T0 + HOLD - 0.5)
        self.assertEqual(c.summaries(), [])

    def test_feeder_gets_full_resolution_by_default_and_half_on_request(self):
        c = FakeCont(); hook = RBR.make_rest_hook(c, '/r')
        hook(T0 + 0.1, np.zeros(43), False, 'x', sens())
        self.assertTrue(FakeFeeder.made[0][5])
        os.environ['TRIM_RUN_B_DEPTH'] = 'half'
        try:
            c2 = FakeCont(); hook2 = RBR.make_rest_hook(c2, '/r')
            hook2(T0 + 0.1, np.zeros(43), False, 'x', sens())
            self.assertFalse(FakeFeeder.made[1][5])
        finally:
            os.environ.pop('TRIM_RUN_B_DEPTH', None)

    def test_standing_log_is_written_with_yaw_per_tick(self):
        import tempfile
        d = tempfile.mkdtemp(prefix='rbrest_test_')
        path = os.path.join(d, 'stand.npz')
        os.environ['TRIM_RUN_B_STAND_LOG'] = path
        try:
            c = FakeCont(); hook = RBR.make_rest_hook(c, '/r')
            run(c, hook, t_from=T0, t_to=T0 + HOLD + 0.2)
            z = np.load(path)
            self.assertEqual(len(z['t']), len(z['yaw_deg']))
            self.assertGreater(len(z['t']), 50)
            self.assertAlmostEqual(float(z['yaw_deg'][0]), 0.0, places=9)
        finally:
            os.environ.pop('TRIM_RUN_B_STAND_LOG', None)     # the temporary folder stays (no rm in this project)

    def test_summary_records_the_depth_frames_the_feeder_got(self):
        c = FakeCont(); hook = RBR.make_rest_hook(c, '/r')
        hook(T0 + 0.1, np.zeros(43), False, 'x', sens())
        for k in range(3):
            s = sens(); s['depth'] = np.zeros((540, 960)); s['depth_t'] = T0 + 0.1 * (k + 2)
            hook(T0 + 0.1 * (k + 2), np.zeros(43), False, 'x', s)
        run(c, hook, t_from=T0 + 0.5)
        s = c.summaries()
        self.assertEqual(len(s), 1)
        self.assertIn('depth frames to the feeder: 3, shapes [(540, 960)]', s[0])

    def test_yaw_of_quaternion(self):
        q = [np.cos(np.radians(15) / 2), 0, 0, np.sin(np.radians(15) / 2)]
        self.assertAlmostEqual(RBR.yaw_deg(q), 15.0, places=9)


if __name__ == '__main__':
    unittest.main()
