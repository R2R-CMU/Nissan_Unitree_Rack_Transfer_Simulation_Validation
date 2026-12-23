"""Tests of the S0-17 return phase (shadow every tick, hand-back to SONIC). Scripted sensors only; no privileged state read."""
import os, re, unittest
import numpy as np
import mujoco as mj
from . import return_phase as RP

ROOT = os.environ.get('S0_ROOT', '')          # the workcell folder (the launch environment)
WEIGHTS = os.environ.get('S0_WEIGHTS', '')    # the SONIC weights folder


class Pure(unittest.TestCase):
    def test_switch_default_off(self):
        old = os.environ.pop('TRIM_RETURN_STAND', None)
        try:
            self.assertFalse(RP.enabled())
            os.environ['TRIM_RETURN_STAND'] = '1'
            self.assertTrue(RP.enabled())
        finally:
            os.environ.pop('TRIM_RETURN_STAND', None)
            if old is not None:
                os.environ['TRIM_RETURN_STAND'] = old

    def test_weight_course(self):
        self.assertAlmostEqual(RP.smooth_weight(0.0, RP.BLEND_S), 0.0)
        self.assertAlmostEqual(RP.smooth_weight(RP.BLEND_S, RP.BLEND_S), 1.0)
        self.assertAlmostEqual(RP.smooth_weight(RP.BLEND_S / 2, RP.BLEND_S), 0.5)
        w = [RP.smooth_weight(x, RP.BLEND_S) for x in np.linspace(0, RP.BLEND_S, 50)]
        self.assertTrue(np.all(np.diff(w) >= -1e-12))
        self.assertAlmostEqual(RP.smooth_weight(9.0, RP.BLEND_S), 1.0)

    def test_rotation_angle(self):
        q = np.array([1.0, 0, 0, 0])
        self.assertAlmostEqual(RP.rotation_deg(q, q), 0.0, places=9)
        a = np.radians(10.0)
        qx = np.array([np.cos(a / 2), np.sin(a / 2), 0, 0])
        self.assertAlmostEqual(RP.rotation_deg(qx, q), 10.0, places=6)

    def test_no_privileged_names_in_module(self):
        with open(RP.__file__) as fh:
            src = fh.read()
        for bad in ('truth', 'trajectory', 'qpos_true', 'sim_state'):
            self.assertIsNone(re.search(bad, src), bad)


class Scripted(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        if not (ROOT and WEIGHTS and os.path.isdir(WEIGHTS)):
            raise unittest.SkipTest('S0_ROOT / S0_WEIGHTS unset')
        cls.m = mj.MjModel.from_xml_path(ROOT + '/g1_free.xml')
        from .unloaded import sonic
        cls.sonic = sonic
        cls.leg_lim = np.array([50., 88., 88., 139., 50., 50.] * 2)

    def phase(self, relaxed=False):
        ph = RP.ReturnPhase(self.m, WEIGHTS, np.arange(12), self.leg_lim, log=lambda s: None)
        if relaxed:
            ph.limit = np.full(12, 1e6)   # logic tests only; the production check is test_quiet_check_runs_on_the_shadow
        return ph

    def posture(self):
        j43 = np.zeros(43)
        for k, n in enumerate(self.sonic.NAMES):
            j43[self.m.joint(n).qposadr[0] - 7] = self.sonic.HOME[k]
        return j43

    def shadow(self, ph, seconds, tau=None, quat=None):
        j = self.posture(); r = np.zeros(43); gyro = np.zeros(3)
        quat = np.array([1.0, 0, 0, 0]) if quat is None else quat
        tau = np.zeros(12) if tau is None else tau
        ph.begin_shadow(0.0, j, quat)
        t = 0.0
        while t < seconds - 1e-9:
            t += 0.02
            ph.observe(t, j, r, gyro, quat, tau)
        return t, j, r, gyro, quat

    def test_quiet_check_runs_on_the_shadow(self):
        ph = self.phase()
        import time
        t, j, r, gyro, quat = self.shadow(ph, 1.5)
        ok = ph.handback_start(t, j, quat)
        mv, mm = ph.check['move'], ph.check['mean_minus_hold']
        ms = np.mean(ph.call_ms) if ph.call_ms else float('nan')
        print('\n  shadow %.1f s, %d ticks: movement %s Nm, mean SONIC-minus-hold %s Nm, SONIC call mean %.2f ms, state %s'
              % (t, ph.n_shadow, np.round(mv, 2).tolist(), np.round(mm, 2).tolist(), ms, ph.state))
        self.assertIsNotNone(ph.check)
        self.assertEqual(ph.check['ticks'] >= 20, True)

    def test_blend_and_failure_exits(self):
        for kind in ('rot', 'slip'):
            ph = self.phase(relaxed=True)
            t, j, r, gyro, quat = self.shadow(ph, 1.5)
            self.assertTrue(ph.handback_start(t, j, quat), kind)
            q2, slip = quat, 0.0
            if kind == 'rot':
                a = np.radians(6.0); q2 = np.array([np.cos(a / 2), np.sin(a / 2), 0, 0])
            else:
                slip = 0.02
            t += 0.02
            ph.step(t, j, r, gyro, q2, np.zeros(12), slip)
            self.assertTrue(ph.full_sonic, kind)
            self.assertTrue(ph.failed, kind)
            self.assertIsNotNone(ph.fail_cause, kind)      # the cause is kept (the reason is set when the ramp ends)
            for _ in range(200):
                t += 0.02
                ph.step(t, j, r, gyro, quat, np.ones(12) * 5.0, 0.0)
                if t - ph.t_fail >= RP.RAMP_FAIL_S:
                    self.assertEqual(ph.rows[-1]['w'], 1.0, kind)

    def test_failure_ramp_has_no_step(self):
        ph = self.phase(relaxed=True)
        t, j, r, gyro, quat = self.shadow(ph, 1.5)
        self.assertTrue(ph.handback_start(t, j, quat))
        t += 0.02
        ph.step(t, j, r, gyro, quat, np.zeros(12), 0.0)
        w_before = ph.w_last
        a = np.radians(6.0); q2 = np.array([np.cos(a / 2), np.sin(a / 2), 0, 0])
        t += 0.02
        ph.step(t, j, r, gyro, q2, np.zeros(12), 0.0)
        self.assertTrue(ph.full_sonic)
        self.assertLess(abs(ph.w_last - w_before), 0.2)   # the first ramp tick moves the weight a little, not to 1

    def test_non_finite_input_fails(self):
        ph = self.phase(relaxed=True)
        t, j, r, gyro, quat = self.shadow(ph, 1.5)
        self.assertTrue(ph.handback_start(t, j, quat))
        bad = j.copy(); bad[3] = np.nan
        t += 0.02
        ph.step(t, bad, r, gyro, quat, np.zeros(12), 0.0)
        self.assertEqual(ph.state, 'done')
        self.assertTrue(ph.reason.startswith('FAILED'))

    def test_nominal_weight_course(self):
        ph = self.phase(relaxed=True)
        t, j, r, gyro, quat = self.shadow(ph, 1.5)
        self.assertTrue(ph.handback_start(t, j, quat))
        hold = np.ones(12) * 2.0
        t0 = t
        while ph.state != 'done' and t < t0 + 20.0:
            t += 0.02
            ph.step(t, j, r, gyro, quat, hold, 0.0)
        ws = [row['w'] for row in ph.rows if row['state'] == 'blend']
        self.assertTrue(len(ws) > 0)
        self.assertAlmostEqual(ws[0], 0.0, places=2)
        self.assertAlmostEqual(max(row['w'] for row in ph.rows), 1.0, places=6)
        self.assertFalse(ph.failed)
        self.assertEqual(ph.state, 'done')


if __name__ == '__main__':
    unittest.main()
