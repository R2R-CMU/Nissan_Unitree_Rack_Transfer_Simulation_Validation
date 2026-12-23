import inspect
import math
import pathlib
import unittest

import numpy as np

from . import rest_pose as RP


def level_frames(q_true, n, dt=0.001):
    """Still pelvis at attitude q_true: zero gyro, accelerometer reads +g along body z (specific force at rest)."""
    R = RP.quat_rot(q_true)
    a = R.T @ np.array([0., 0., 9.81])
    return [(np.zeros(3), a) for _ in range(n)]


class RestPoseTests(unittest.TestCase):
    def test_module_reads_no_truth_or_model_state(self):
        src = pathlib.Path(RP.__file__).read_text()
        for token in ('qpos', 'xpos', 'truth', 'trajectory', 'MjData', 'mj_forward'):
            self.assertNotIn(token, src, 'rest_pose must not read ' + token)

    def test_step_rejects_truth_argument(self):
        rp = RP.RestPose(np.array([1., 0, 0, 0]), 10.0, lambda *a: None, 0.46)
        with self.assertRaises(TypeError):
            rp.step(11.0, np.zeros(3), np.array([0, 0, 9.81]), np.zeros(43), depth=None, truth=np.zeros(7))
        with self.assertRaises(TypeError):
            rp.step(11.0, np.zeros(3), np.array([0, 0, 9.81]), np.zeros(43), qpos=np.zeros(7))

    def test_fusion_removes_start_tilt_at_rest(self):
        q_true = np.array([1., 0, 0, 0])
        q_err = np.array([math.cos(math.radians(1.5)), math.sin(math.radians(1.5)), 0, 0])   # 3 deg roll error
        fu = RP.AttitudeFusion(q_err, tau=5.0)
        for g, a in level_frames(q_true, 20000):
            fu.update(g, a)
        roll_err = math.degrees(abs(math.atan2(2 * (fu.q[0] * fu.q[1] + fu.q[2] * fu.q[3]),
                                               1 - 2 * (fu.q[1] ** 2 + fu.q[2] ** 2))))
        self.assertLess(roll_err, 0.1)

    def _run(self, fit, t_stop=10.0, times=None):
        rp = RP.RestPose(np.array([1., 0, 0, 0]), t_stop, fit, 0.46)
        out = None
        depth = np.zeros((270, 480), np.float32)
        for i, t in enumerate(times):
            out = rp.step(t, np.zeros(3), np.array([0, 0, 9.81]), np.zeros(43), depth=depth) or out
            if rp.done:
                break
        return rp, out

    def test_accepts_after_five_agreeing_fits(self):
        fit = lambda depth, joints, q, b: (0.4650, 0.001, -0.07)
        times = [10.0 + 0.1 * i for i in range(60)]
        rp, out = self._run(fit, times=times)
        self.assertTrue(out['accepted'])
        self.assertEqual(out['status'], RP.STATUS_MEASURED)
        self.assertAlmostEqual(out['range'], 0.465)
        self.assertEqual(out['gate_reason'], 'accepted')
        self.assertGreaterEqual(out['first_accept_t'], 10.0 + RP.REST_FIT_FROM_S)

    def test_no_fit_within_four_seconds_is_not_measured(self):
        fit = lambda depth, joints, q, b: None
        times = [10.0 + 0.1 * i for i in range(80)]
        rp, out = self._run(fit, times=times)
        self.assertIsNone(out)
        self.assertTrue(rp.done)
        self.assertEqual(rp.record['status'], RP.STATUS_NOT_MEASURED)
        self.assertFalse(rp.record['accepted'])

    def test_heading_limit_refuses_fit(self):
        fit = lambda depth, joints, q, b: (0.465, math.radians(6.0), -0.07)
        times = [10.0 + 0.1 * i for i in range(60)]
        rp, out = self._run(fit, times=times)
        self.assertIsNone(out)
        reasons = [r['gate_reason'] for r in rp.rows if r['gate_reason']]
        self.assertTrue(reasons and set(reasons) == {'heading_limit'})

    def test_fit_not_called_before_settling(self):
        calls = []
        fit = lambda depth, joints, q, b: calls.append(1) or None
        rp = RP.RestPose(np.array([1., 0, 0, 0]), 10.0, fit, 0.46)
        for t in (10.2, 10.5, 10.9):
            rp.step(t, np.zeros(3), np.array([0, 0, 9.81]), np.zeros(43), depth=np.zeros((270, 480), np.float32))
        self.assertEqual(calls, [])

    def test_deadline_fires_without_depth_frames(self):
        rp = RP.RestPose(np.array([1., 0, 0, 0]), 10.0, lambda *a: None, 0.46)
        for i in range(60):
            rp.step(10.0 + 0.1 * i, np.zeros(3), np.array([0, 0, 9.81]), np.zeros(43), depth=None)
        self.assertTrue(rp.done)
        self.assertEqual(rp.record['status'], RP.STATUS_NOT_MEASURED)

    def test_set_stop_after_fusion_started(self):
        fit = lambda depth, joints, q, b: (0.465, 0.0, -0.07)
        rp = RP.RestPose(np.array([1., 0, 0, 0]), None, fit, 0.46)
        for i in range(2000):
            rp.step(0.001 * i, np.zeros(3), np.array([0, 0, 9.81]), np.zeros(43), depth=np.zeros((270, 480), np.float32))
        rp.set_stop(10.0)
        self.assertEqual(rp.record['t_stop'], 10.0)
        out = None
        for i in range(60):
            t = 10.0 + 0.1 * i
            out = rp.step(t, np.zeros(3), np.array([0, 0, 9.81]), np.zeros(43), depth=np.zeros((270, 480), np.float32)) or out
        self.assertTrue(out and out['accepted'])

    def test_first_accept_is_fifth_fit_exactly(self):
        fit = lambda depth, joints, q, b: (0.465, 0.0, -0.07)
        times = [10.0 + 0.1 * i for i in range(60)]
        rp, out = self._run(fit, times=times)
        self.assertAlmostEqual(out['first_accept_t'], 10.0 + RP.REST_FIT_FROM_S + 0.4, places=6)

    def test_range_spread_over_limit_not_accepted(self):
        vals = iter([0.465 + 0.03 * (i % 2) for i in range(200)])
        fit = lambda depth, joints, q, b: (next(vals), 0.0, -0.07)
        times = [10.0 + 0.1 * i for i in range(60)]
        rp, out = self._run(fit, times=times)
        self.assertIsNone(out)

    def test_lateral_spread_over_edge_limit_not_accepted(self):
        vals = iter([-0.07 + 0.012 * (i % 2) for i in range(200)])
        fit = lambda depth, joints, q, b: (0.465, 0.0, next(vals))
        times = [10.0 + 0.1 * i for i in range(60)]
        rp, out = self._run(fit, times=times)
        self.assertIsNone(out)

    def test_refusal_resets_the_consistency_buffer(self):
        seq = [(0.465, 0.0, -0.07)] * 4 + [(0.465, math.radians(6.0), -0.07)] + [(0.465, 0.0, -0.07)] * 4
        it = iter(seq + [(0.465, 0.0, -0.07)] * 50)
        fit = lambda depth, joints, q, b: next(it)
        times = [10.0 + 0.1 * i for i in range(60)]
        rp, out = self._run(fit, times=times)
        self.assertIsNotNone(out)
        self.assertGreaterEqual(out['first_accept_t'], 10.0 + RP.REST_FIT_FROM_S + 0.9 - 1e-9)

    def test_fit_receives_fused_quaternion(self):
        seen = []
        fit = lambda depth, joints, q, b: seen.append(np.array(q)) or None
        rp = RP.RestPose(np.array([0.9, 0, 0, 0.4359]), 10.0, fit, 0.46)
        rp.step(11.5, np.zeros(3), np.array([0, 0, 9.81]), np.zeros(43), depth=np.zeros((270, 480), np.float32))
        self.assertTrue(seen)
        self.assertLess(abs(np.linalg.norm(seen[0]) - 1.0), 1e-9)
        self.assertGreater(seen[0][0] * 0.9 + seen[0][3] * 0.4359, 0.9)


if __name__ == '__main__':
    unittest.main()
