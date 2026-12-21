"""Pick-law velocity reference (dev, TRIM_ARM_VEL_REF, NOTES 41) and the tracking log: default off, exact planned rate."""
import json, tempfile, unittest
from pathlib import Path
from unittest import mock
import numpy as np
from . import motion
from .motion import Pick, planned_rate
from .job import ROOT


class TestPlannedRate(unittest.TestCase):
    def test_matches_numerical_derivative(self):
        rng = np.random.default_rng(3)
        A = rng.normal(size=(9, 43)); T = 2.
        def target(t):
            u = min(1., t / T); frac = (3. - 2. * u) * u * u * (len(A) - 1); k = int(frac); a2 = min(k + 1, len(A) - 1)
            return A[k] + (frac - k) * (A[a2] - A[k])
        for t in (.13, .7, 1.01, 1.77):
            h = 1e-6
            num = (target(t + h) - target(t - h)) / (2 * h)
            self.assertTrue(np.allclose(planned_rate(A, t / T, T), num, atol=1e-5), t)

    def test_degenerate(self):
        self.assertTrue(np.all(planned_rate(np.zeros((1, 43)), .5, 1.) == 0))
        self.assertTrue(np.all(planned_rate(np.ones((3, 43)), .5, 0.) == 0))
        A = np.arange(3 * 43, dtype=float).reshape(3, 43)
        self.assertTrue(np.all(planned_rate(A, 0., 1.) == 0) and np.all(planned_rate(A, 1., 1.) == 0))


class TestPickLaw(unittest.TestCase):
    def _pick(self):
        p = Pick(ROOT, 'S07', None, [])
        q0 = p.initial_qpos[7:][p.arm.order]
        A = np.stack([q0, q0 + .05]); ff = np.zeros((2, 43))
        p.path = [('align', 1., A, ff), ('settle at source', 1., A[-1:], ff[-1:])]
        p.index, p.t = 0, 0.
        return p

    def _run(self, n=300):
        p = self._pick()
        q = p.initial_qpos[7:].copy(); qd = np.full(43, .01); imu = np.array([1., 0., 0., 0.])
        return p, [p.step(q, qd, imu) for _ in range(n)]

    def test_default_off_unchanged(self):
        self.assertFalse(motion.ARM_VEL_REF)
        a = self._pick().arm
        # Flag off: the old law, D = -kd*qd, exactly.
        p2 = self._pick(); q = p2.initial_qpos[7:].copy(); qd = np.full(43, .01)
        for k in range(300):
            cmd = p2.step(q, qd, np.array([1., 0., 0., 0.]))
            sensed = q[a.order]; rates = qd[a.order]
            ref = np.clip(p2.ff + a.kp * (p2.target - sensed) - a.kd * rates, -a.limit, a.limit)
            self.assertTrue(np.array_equal(cmd, ref))

    def test_flag_adds_kd_qd_ref(self):
        p_off, off = self._run()
        with mock.patch.object(motion, 'ARM_VEL_REF', True):
            p_on, on = self._run()
        a = p_on.arm
        for k in (50, 150, 250):
            u = min(1., (k + 1) * .001 / 1.)
            self.assertTrue(np.all(np.abs(off[k]) < a.limit))           # unsaturated, so the sum is exact
            want = np.clip(off[k] + a.kd * motion.VEL_REF_MASK * planned_rate(p_on.path[0][2], u, 1.), -a.limit, a.limit)
            self.assertTrue(np.allclose(on[k], want), k)
            self.assertTrue(np.array_equal(on[k][:29], off[k][:29]) and np.array_equal(on[k][36:], off[k][36:]))
        self.assertFalse(np.allclose(on[150], off[150]))

    def test_track_log_observation_only(self):
        p_off, off = self._run(1200)
        with tempfile.TemporaryDirectory() as w:
            path = str(Path(w) / 'track.jsonl')
            with mock.patch.object(motion, 'TRACK_LOG', path):
                p, logged = self._run(2200)
            for a, b in zip(off, logged):
                self.assertTrue(np.array_equal(a, b))
            with open(path) as f:
                rows = [json.loads(l) for l in f]
        self.assertEqual(len(rows), 1)
        self.assertEqual(rows[0]['phases']['align']['n'], 1000)
        self.assertEqual(len(rows[0]['phases']['align']['max']), 7)


if __name__ == '__main__':
    unittest.main()
