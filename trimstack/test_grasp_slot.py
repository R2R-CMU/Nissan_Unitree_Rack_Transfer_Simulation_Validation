"""grasp_slot admission criteria (development; simulation only). Run: python -m unittest trimstack.test_grasp_slot"""
import inspect
import unittest
from types import SimpleNamespace
from unittest import mock

import numpy as np

from . import grasp_slot as G, motion


class TestGripFloor(unittest.TestCase):
    def test_thresholds_are_the_controller_monitor(self):
        src = inspect.getsource(motion)
        self.assertIn("kp, kd = 10., .12", src)
        self.assertIn("slack = self.grip_effort < .045", src)
        self.assertIn("if self.lost>.065:", src)
        self.assertIn("name=='check grip' and self.grip_effort < .06", src)
        self.assertEqual((G.HAND_KP, G.GRIP_LOST_NM, G.GRIP_LOST_S, G.GRIP_CHECK_NM), (10., .045, .065, .06))

    def _bench(self, errors):
        """A fake bench whose thumb and finger tracking errors follow errors[k] (rad) at step k."""
        b = SimpleNamespace(qi=np.arange(7), fmax=np.full(7, 1.4), d=SimpleNamespace(qpos=np.zeros(7)))
        it = iter(list(errors[1:]) + [0.])
        b.d.qpos[:] = -errors[0]       # the effort is read before each command, as in Pick.step
        b.step = lambda p, q: b.d.qpos.__setitem__(slice(None), np.asarray(q) - next(it))
        return b

    def _floor(self, errors):
        b = self._bench(errors)

        def fake_run(bench, c, partial):
            for _ in range(len(errors)):
                bench.step(None, np.zeros(7))
            return dict(failure=[])
        with mock.patch.object(G, 'run', fake_run):
            return G.grip_floor(b, {})

    def test_pass_check_and_slack_rules(self):
        n = sum(k for _, k in G.SHORT_PHASES)
        confirm_end = sum(k for _, k in G.SHORT_PHASES[:3]) - 1
        strong = np.full(n, .02)            # 0.2 Nm on every digit
        self.assertTrue(self._floor(strong)['ok'])
        weak_check = strong.copy()
        weak_check[confirm_end] = .005      # 0.05 Nm at the end of confirm
        self.assertEqual(self._floor(weak_check)['reason'], 'check grip below floor')
        slack = strong.copy()
        slack[confirm_end + 100:confirm_end + 100 + 64] = .004   # 64 ms below 0.045: the monitor does not fire
        self.assertTrue(self._floor(slack)['ok'])
        slack[confirm_end + 164] = .004                         # 65 ms: 65 x 0.001 > 0.065 in floating point
        r = self._floor(slack)
        self.assertEqual((r['ok'], r['reason'], r['longest_slack_ms']), (False, 'load lost on the draw', 65))
        lost = 0.
        for _ in range(65):
            lost += .001
        self.assertGreater(lost, .065)        # the controller's own accumulator fires at the 65th step
        self.assertEqual(self._floor(strong[:n - 1])['reason'], 'draw incomplete')


class TestReleaseFloor(unittest.TestCase):
    def _floor(self, rows):
        it = iter(rows)
        with mock.patch.object(G, 'release_plans', lambda root, slot, c, T: next(it)):
            return G.release_floor(None, 'S07', {}, np.eye(4))

    def test_rules(self):
        ok = (True, '')
        self.assertTrue(self._floor([ok] + [None] * 8)['ok'])
        self.assertTrue(self._floor([ok] * 9)['ok'])
        self.assertFalse(self._floor([None] + [ok] * 8)['ok'])
        r = self._floor([ok] * 3 + [(False, 'release blocked: wrist IK')] + [ok] * 5)
        self.assertEqual((r['ok'], r['reason'], r['release_ok']), (False, 'release blocked: wrist IK', 8))
        r = self._floor([ok] * 8 + [(False, 'release blocked: wrist IK')])     # the yaw poses count too
        self.assertFalse(r['ok'])

    def test_pose_set_shifts_and_turns(self):
        seen = []
        with mock.patch.object(G, 'release_plans', lambda root, slot, c, T: seen.append(np.array(T)) or (True, '')):
            G.release_floor(None, 'S07', {}, np.eye(4))
        self.assertEqual(len(seen), 9)
        shifts = sorted(round(float(np.abs(T[:3, 3]).max()), 4) for T in seen)
        self.assertEqual(shifts, [0.] * 3 + [.004] * 6)
        yaws = sorted(round(float(np.arctan2(T[1, 0], T[0, 0])), 4) for T in seen)
        self.assertEqual(yaws, [-.01] + [0.] * 7 + [.01])

    def test_nominal_pose_is_the_settled_bench_pose_in_world(self):
        b = SimpleNamespace(T=np.eye(4), slot={'pos': [0., .9, 1.1]})
        self.assertTrue(np.allclose(G.nominal_pose(b)[:3, 3], [0., .9, 1.1]))
        self.assertTrue(np.allclose(b.T, np.eye(4)))   # the bench pose is not modified


if __name__ == '__main__':
    unittest.main()
