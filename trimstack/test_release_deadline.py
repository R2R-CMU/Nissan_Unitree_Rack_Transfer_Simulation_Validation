"""Lowering deadline and the mid-lowering load change, driven through tick(). Plain numpy, no simulator."""
import unittest
import numpy as np
from trimstack import release_phases as RPH

def _plan(n=201, dt=0.01):
    q = np.stack([np.linspace(0, 0.4, n), np.linspace(0.1, -0.1, n)], axis=1)
    return dict(q_lower=q, dt_plan=dt, q_open=np.repeat(q[-1:], 20, axis=0), q_out=np.repeat(q[-1:], 20, axis=0)), q

def _make(t_end):
    p, q = _plan()
    ph = RPH.ReleasePhases(t_end, np.full(60, 1.32) + np.linspace(-0.01, 0.01, 60), dt=0.005, withdraw_s=1.0, noise_N=0.016, plan=p)
    return ph, q

class LoweringDeadline(unittest.TestCase):
    def test_no_deadline_given_fails_one_tick_after_the_plan_end(self):
        ph, q = _make(None); t0 = 50.0; t = t0
        while t <= t0 + 2.0 + 1e-9:
            ph.tick(t, 1.32); t = round(t + 0.005, 6)
        self.assertEqual(ph.phase, 'lowering')                    # still inside the plan at t0 + 2.0 s
        st = ph.tick(round(t, 6), 1.32)                           # first tick after the plan end (2.005 s)
        self.assertEqual(ph.phase, 'failed')
        self.assertIn('no load change', ph.failure)
    def test_mid_lowering_load_change_has_no_jump(self):   # explicit lowering end (the benches pass one); with None see the remark in the report
        ph, q = _make(2.0); t = 0.0; last = None; steps = []
        while t < 2.6:
            st = ph.tick(t, 1.32 - (1.5 if t >= 0.8 else 0.0))     # planted shelf drop at 0.8 s, in the middle of the lowering
            if st.get('arm_q') is not None:
                if last is not None: steps.append(float(np.max(np.abs(st['arm_q'] - last))))
                last = st['arm_q']
            if ph.phase in ('failed', 'done', 'not_confirmed'): break
            t += 0.005
        self.assertIsNotNone(ph.t_trigger)
        self.assertLess(max(steps), 1.1 * 0.2 * 0.005)              # the plan speed of this test times 5 ms: no step
if __name__ == '__main__': unittest.main()
