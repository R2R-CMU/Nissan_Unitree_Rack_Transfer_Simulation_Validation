# unit tests for the lowering and raise rows of release_phases: interpolation, plan velocity, raise reversed, load change, failed state
import unittest
import numpy as np
from trimstack import release_phases as RPH

def make(n=21, dt=0.01):
    t = np.arange(n) * dt; q = np.stack([np.linspace(0, 0.2, n), np.linspace(0.1, -0.1, n) ** 2], axis=1)
    plan = dict(q_lower=q, dt_plan=dt, q_open=q[:5], q_out=q[:5])
    return RPH.ReleasePhases(t_lowering_end=100.0, baseline_samples=np.zeros(40), dt=0.005, withdraw_s=1.0, noise_N=0.02, plan=plan), q, dt

class T(unittest.TestCase):
    def test_lowering_interpolates(self):
        ph, q, dt = make(); ph.t0 = 0.0; ph.phase = 'lowering'; ph._now = 0.015
        out = ph._arm_for_phase(0.015)
        self.assertTrue(np.allclose(out, 0.5 * (q[1] + q[2])))                 # midway between rows
        self.assertTrue(np.allclose(ph.arm_qd, (q[2] - q[1]) / dt))            # plan velocity, forward
    def test_lowering_row_exact(self):
        ph, q, dt = make(); ph.t0 = 0.0; ph.phase = 'lowering'
        self.assertTrue(np.allclose(ph._arm_for_phase(0.05), q[5]))
    def test_raise_reversed_and_velocity(self):
        ph, q, dt = make(); ph.t_raise0 = 0.0; ph.phase = 'raise'
        out = ph._arm_for_phase(0.025)   # 2.5 rows back from the end: between rows 17 and 18
        self.assertTrue(np.allclose(out, 0.5 * (q[17] + q[18])))
        self.assertTrue(np.allclose(ph.arm_qd, -(q[18] - q[17]) / dt))
    def test_raise_holds_at_plan_start(self):
        ph, q, dt = make(); ph.t_raise0 = 0.0; ph.phase = 'raise'
        out = ph._arm_for_phase(10.0)    # plan used up
        self.assertTrue(np.allclose(out, q[0])); self.assertTrue(np.allclose(ph.arm_qd, 0.0))
    def test_load_change_keeps_plan(self):
        ph, q, dt = make(); ph.t0 = 0.0; ph.phase = 'load_change'
        out = ph._arm_for_phase(0.105)
        self.assertTrue(np.allclose(out, 0.5 * (q[10] + q[11])))
        self.assertTrue(np.allclose(ph.arm_qd, (q[11] - q[10]) / dt))
    def test_failed_state_has_no_velocity(self):
        ph, q, dt = make(); ph.phase = 'failed'; ph.arm_qd = np.ones(2); ph._now = 0.1
        ph._status(0.0)
        self.assertIsNone(ph.arm_qd)
if __name__ == '__main__': unittest.main()
