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


if __name__ == '__main__':
    unittest.main()
