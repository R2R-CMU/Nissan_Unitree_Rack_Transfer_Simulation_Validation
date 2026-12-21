"""Support detector (TRIM_PLACE_SUPPORTED_RELEASE): behaviour on synthetic torque traces, and a leakage scan.

The detector may read only arm motor torques and the planned part-weight torque. The scan below keeps simulator
state, truth and part pose names out of the module; the bench sees the detector only through update(t, tau)."""
import pathlib
import unittest
import numpy as np
from trimstack.support_detect import SupportDetector, SUPPORT_DROP_FRAC, SUPPORT_HOLD_S

FORBIDDEN = ('qpos', 'xpos', 'xmat', 'mujoco', 'mj_', 'part_adr', 'truth', 'trajectory', 'evaluation', 'place_eval',
             'carry_eval', 'insert_bench', 'part_s15', 'tactile', 'contact', 'body(', 'geom(')


class LeakGuard(unittest.TestCase):
    def test_module_reads_no_simulator_state_or_truth(self):
        src = pathlib.Path(__file__).with_name('support_detect.py').read_text().lower()
        hits = [w for w in FORBIDDEN if w in src]
        self.assertEqual(hits, [], 'support_detect.py must not reference simulator state or truth: %s' % hits)

    def test_module_imports_only_numpy(self):
        src = pathlib.Path(__file__).with_name('support_detect.py').read_text()
        imports = [ln.strip() for ln in src.splitlines() if ln.strip().startswith(('import ', 'from '))]
        self.assertEqual(imports, ['import numpy as np'])


class SupportBehaviour(unittest.TestCase):
    W = np.array([0., 2., 0., 0., 0., 0., 0.])     # planned part-weight torque on the arm (arbitrary units)
    REF = np.array([0.1, 3.0, -0.2, 0.4, 0.0, 0.1, 0.0])

    def _run(self, drop_frac_of_w, dur_s, dt=0.001, t_start=0.0, pre_s=0.05):
        det = SupportDetector(self.W)
        t = 0.
        tripped = None
        for _ in range(int(round(pre_s / dt))):
            t += dt
            if det.update(t, self.REF):
                tripped = t
                break
        if tripped is None:
            tau = self.REF - drop_frac_of_w * self.W
            for _ in range(int(round(dur_s / dt))):
                t += dt
                if det.update(t, tau):
                    tripped = t
                    break
        return det, tripped

    def test_sustained_drop_trips_after_hold(self):
        det, tripped = self._run(0.6, 0.3)
        self.assertIsNotNone(tripped)
        self.assertAlmostEqual(tripped - 0.05, SUPPORT_HOLD_S, delta=0.003)

    def test_drop_below_threshold_never_trips(self):
        det, tripped = self._run(SUPPORT_DROP_FRAC - 0.1, 0.5)
        self.assertIsNone(tripped)
        self.assertIsNone(det.tripped)

    def test_short_drop_is_not_support(self):
        det, tripped = self._run(0.9, SUPPORT_HOLD_S / 2.)
        self.assertIsNone(tripped)

    def test_zero_planned_weight_is_refused(self):
        with self.assertRaises(ValueError):
            SupportDetector(np.zeros(7))

    def test_reference_is_first_tick(self):
        det = SupportDetector(self.W)
        det.update(0.001, self.REF)
        np.testing.assert_allclose(det.ref, self.REF)


class ResidualMode(unittest.TestCase):
    """Residual mode: a planned feedforward that changes along the descent must not look like support."""

    W = np.array([0., 2., 0., 0., 0., 0., 0.])

    def test_planned_ramp_trips_raw_but_not_residual(self):
        dt = 0.001
        ff = lambda k: np.array([0., -2.0 * k * dt, 0., 0., 0., 0., 0.])   # planned ramp along the weight direction
        raw = SupportDetector(self.W)
        res = SupportDetector(self.W, residual=True)
        tripped_raw = tripped_res = False
        for k in range(1, 900):
            tau = ff(k)             # the measured torque follows the plan exactly: no part support at all
            tripped_raw = tripped_raw or raw.update(k * dt, tau)
            tripped_res = tripped_res or res.update(k * dt, tau, ff(k))
        self.assertTrue(tripped_raw, 'the raw signal must trip on this planned ramp (it is the case the residual fixes)')
        self.assertFalse(tripped_res)

    def test_residual_needs_planned_feedforward(self):
        det = SupportDetector(self.W, residual=True)
        with self.assertRaises(ValueError):
            det.update(0.001, np.zeros(7))

    def test_residual_sustained_drop_trips(self):
        dt = 0.001
        ff = np.zeros(7)
        det = SupportDetector(self.W, residual=True)
        tripped = None
        for k in range(1, 600):
            t = k * dt
            tau = np.zeros(7) if t < 0.05 else -0.6 * self.W
            if det.update(t, tau, ff):
                tripped = t
                break
        self.assertIsNotNone(tripped)
        self.assertAlmostEqual(tripped - 0.05, SUPPORT_HOLD_S, delta=0.003)


if __name__ == '__main__':
    unittest.main()
