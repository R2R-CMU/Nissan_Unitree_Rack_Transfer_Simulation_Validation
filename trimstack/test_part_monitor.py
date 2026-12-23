"""Unit tests for the part-loss monitor (planted cases and the leak check).

Run: python -B -m unittest trimstack.test_part_monitor -v
"""
import ast
import os
import pathlib
import unittest
from unittest import mock

import numpy as np

from trimstack import part_monitor as pm

ROOT = pathlib.Path(__file__).resolve().parent
TRUTH_TOKENS = ('qpos', 'trajectory', 'truth', 'contact', 'tactile', 'geom', 'part_pose', 'part_xyz', 'simulator', 'mujoco', 'pose')

GRIP_TAU = np.array([0.18, -0.47, -0.14, 0.22, 0.14, 0.07, 0.05])   # right hand at carry start (N m)
GRIP_Q = np.array([-0.138, -0.525, -1.056, 0.259, 0.130, 0.141, 0.271])


def _window(n=1000, q=GRIP_Q, tau=GRIP_TAU, noise=0.0, seed=0):
    rng = np.random.default_rng(seed)
    return q + noise*rng.standard_normal((n, 7)), tau + noise*rng.standard_normal((n, 7))


def _monitor(**kw):
    q_win, t_win = _window()
    return pm.from_window(q_win, t_win, **kw)


class TestFlag(unittest.TestCase):
    def test_default_off(self):
        with mock.patch.dict(os.environ, {}, clear=False):
            os.environ.pop(pm.ENV_FLAG, None)
            self.assertFalse(pm.enabled())
            mon = _monitor()
            for k in range(1000):
                st = mon.update(k*0.001, GRIP_Q + np.array([0, 0, 0, 0, 0, 0.1, 0.1]), np.zeros(7))
                self.assertEqual(st, 'off')
            self.assertIsNone(mon.alarm)

    def test_flag_on_arms(self):
        with mock.patch.dict(os.environ, {pm.ENV_FLAG: '1'}):
            self.assertTrue(pm.enabled())


class TestReference(unittest.TestCase):
    def test_no_grip_gives_no_monitor(self):
        q_win, t_win = _window(tau=np.zeros(7))
        self.assertIsNone(pm.from_window(q_win, t_win))

    def test_all_nan_window_gives_no_monitor(self):
        q_win, t_win = _window()
        q_win[:] = np.nan
        self.assertIsNone(pm.from_window(q_win, t_win))

    def test_nan_rows_are_skipped_in_reference(self):
        q_win, t_win = _window()
        q_win[:100] = np.nan
        ref = pm.reference(q_win, t_win)
        np.testing.assert_allclose(ref['q_ref'], GRIP_Q)


class TestRule(unittest.TestCase):
    def _run(self, mon, n_ticks, q_fn, tau_fn, t0=0.):
        out = []
        for k in range(n_ticks):
            out.append(mon.update(t0 + k*0.001, q_fn(k), tau_fn(k)))
        return out

    def test_planted_loss_alarms_after_n_ms_and_not_before(self):
        with mock.patch.dict(os.environ, {pm.ENV_FLAG: '1'}):
            mon = _monitor()
            # stable grip for 0.5 s, then the fingers close 0.08 rad past the grip and the grip effort collapses
            q = lambda k: GRIP_Q if k < 500 else GRIP_Q + np.array([0, -0.08, 0, 0.03, 0.02, 0, 0])
            tau = lambda k: GRIP_TAU if k < 500 else 0.01*np.ones(7)
            st = self._run(mon, 1000, q, tau)
            first = st.index('alarm')
            self.assertEqual(first, 500 + pm.N_MS - 1)
            self.assertEqual(st[first:], ['alarm']*(1000 - first))      # latched after the first alarm
            self.assertAlmostEqual(mon.alarm['t'], 0.599, places=6)

    def test_stiff_grip_never_alarms(self):
        with mock.patch.dict(os.environ, {pm.ENV_FLAG: '1'}):
            mon = _monitor()
            st = self._run(mon, 5000, lambda k: GRIP_Q + 0.002*np.sin(k/50.), lambda k: GRIP_TAU*1.05)
            self.assertNotIn('alarm', st)

    def test_finger_at_stop_without_part_does_not_alarm(self):
        """Fingers pinned 0.15 rad past the grip with the grip effort still commanded: excursion alone is not enough."""
        with mock.patch.dict(os.environ, {pm.ENV_FLAG: '1'}):
            mon = _monitor()
            q = lambda k: GRIP_Q + np.array([0, -0.15, 0, 0.1, 0.05, 0.03, 0.02])
            st = self._run(mon, 5000, q, lambda k: GRIP_TAU)
            self.assertNotIn('alarm', st)

    def test_collapse_without_excursion_does_not_alarm(self):
        with mock.patch.dict(os.environ, {pm.ENV_FLAG: '1'}):
            mon = _monitor()
            st = self._run(mon, 3000, lambda k: GRIP_Q, lambda k: 0.01*np.ones(7))
            self.assertNotIn('alarm', st)

    def test_short_blip_below_n_ms_does_not_alarm(self):
        with mock.patch.dict(os.environ, {pm.ENV_FLAG: '1'}):
            mon = _monitor()
            bad = lambda k: 300 <= k < 300 + pm.N_MS - 1
            q = lambda k: GRIP_Q + np.array([0, -0.08, 0, 0.03, 0.02, 0, 0]) if bad(k) else GRIP_Q
            tau = lambda k: 0.01*np.ones(7) if bad(k) else GRIP_TAU
            st = self._run(mon, 1000, q, tau)
            self.assertNotIn('alarm', st)

    def test_alarm_latches(self):
        with mock.patch.dict(os.environ, {pm.ENV_FLAG: '1'}):
            mon = _monitor()
            q = lambda k: GRIP_Q + np.array([0, -0.08, 0, 0.03, 0.02, 0, 0])
            self._run(mon, 300, q, lambda k: 0.01*np.ones(7))
            self.assertIsNotNone(mon.alarm)
            self.assertEqual(mon.update(1.0, GRIP_Q, GRIP_TAU), 'alarm')


class TestInvalid(unittest.TestCase):
    def test_nan_is_invalid_not_alarm_and_restarts_timer(self):
        with mock.patch.dict(os.environ, {pm.ENV_FLAG: '1'}):
            mon = _monitor()
            bad_q = GRIP_Q + np.array([0, -0.08, 0, 0.03, 0.02, 0, 0])
            coll = 0.01*np.ones(7)
            st = []
            for k in range(60):
                st.append(mon.update(k*0.001, bad_q, coll))
            nan_q = bad_q.copy(); nan_q[2] = np.nan
            for k in range(60, 300):           # 240 ms of dropout in one encoder, collapse still reported
                st.append(mon.update(k*0.001, nan_q, coll))
            self.assertEqual(st[60:], ['invalid']*240)
            self.assertIsNone(mon.alarm)
            # after dropout the collapse must hold N_MS again before an alarm
            tail = [mon.update(k*0.001, bad_q, coll) for k in range(300, 300 + pm.N_MS)]
            self.assertEqual(tail.index('alarm'), pm.N_MS - 1)

    def test_nan_torque_and_wrong_shape_are_invalid(self):
        with mock.patch.dict(os.environ, {pm.ENV_FLAG: '1'}):
            mon = _monitor()
            self.assertEqual(mon.update(0.0, GRIP_Q, np.full(7, np.nan)), 'invalid')
            self.assertEqual(mon.update(0.001, GRIP_Q[:6], GRIP_TAU), 'invalid')
            self.assertEqual(mon.update(float('nan'), GRIP_Q, GRIP_TAU), 'invalid')
            self.assertIsNone(mon.alarm)


class TestBusMapping(unittest.TestCase):
    def test_columns_follow_qpos_for_encoders_and_actuators_for_torques(self):
        row = np.arange(94, dtype=float)                 # column index as the value
        ctrl = np.arange(43, dtype=float)
        q, tau = pm.bus_inputs(row, ctrl)
        # encoders: thumb0, thumb1, thumb2, middle0, middle1, index0, index1 = qpos order 36..42
        np.testing.assert_array_equal(q, [36, 37, 38, 39, 40, 41, 42])
        # torques: thumb0..2 = 36..38, index0 = actuator 39, index1 = 40, middle0 = 41, middle1 = 42
        np.testing.assert_array_equal(tau, [36, 37, 38, 41, 42, 39, 40])


class TestEdges(unittest.TestCase):
    def test_opening_excursion_is_not_a_loss(self):
        """Fingers moving the opening way with the grip effort collapsed must not alarm (sign check)."""
        with mock.patch.dict(os.environ, {pm.ENV_FLAG: '1'}):
            mon = _monitor()
            q = GRIP_Q - np.sign(GRIP_TAU)*0.08        # each joint moved 0.08 rad the opening way
            st = [mon.update(k*0.001, q, 0.01*np.ones(7)) for k in range(1000)]
            self.assertNotIn('alarm', st)

    def test_non_gripping_joint_excursion_is_ignored(self):
        """Excursion on a joint that was not gripping (|tau_ref| < 0.05) must not count."""
        with mock.patch.dict(os.environ, {pm.ENV_FLAG: '1'}):
            mon = _monitor()
            q_win, t_win = _window(tau=GRIP_TAU*np.array([1, 1, 1, 1, 1, 1, 0.5]))
            mon = pm.from_window(q_win, t_win)
            q = GRIP_Q + np.array([0, 0, 0, 0, 0, 0, 0.5])     # only index1 moves far past the grip
            st = [mon.update(k*0.001, q, 0.01*np.ones(7)) for k in range(1000)]
            self.assertNotIn('alarm', st)

    def test_thresholds_at_frozen_values(self):
        self.assertEqual((pm.X_THR, pm.F_THR, pm.N_MS, pm.REF_S, pm.GRIP_NM), (0.020, 0.30, 100, 1.0, 0.05))

    def test_f_boundary(self):
        with mock.patch.dict(os.environ, {pm.ENV_FLAG: '1'}):
            mon = _monitor()
            # torque at 0.30 of reference is NOT below F_THR (strict), so no alarm; at 0.29 it is
            q = GRIP_Q + np.array([0, -0.08, 0, 0.03, 0.02, 0, 0])
            st = [mon.update(k*0.001, q, 0.30*GRIP_TAU) for k in range(300)]
            self.assertNotIn('alarm', st)
            mon = _monitor()
            st = [mon.update(k*0.001, q, 0.29*GRIP_TAU) for k in range(300)]
            self.assertEqual(st.index('alarm'), pm.N_MS - 1)

    def test_x_boundary(self):
        with mock.patch.dict(os.environ, {pm.ENV_FLAG: '1'}):
            mon = _monitor()
            q = GRIP_Q + np.array([0, -0.0195, 0, 0, 0, 0, 0])     # thumb1 sign -1: excursion 0.0195, below X_THR
            st = [mon.update(k*0.001, q, 0.01*np.ones(7)) for k in range(300)]
            self.assertNotIn('alarm', st)
            mon = _monitor()
            q = GRIP_Q + np.array([0, -0.0210, 0, 0, 0, 0, 0])
            st = [mon.update(k*0.001, q, 0.01*np.ones(7)) for k in range(300)]
            self.assertEqual(st.index('alarm'), pm.N_MS - 1)

    def test_tick_clock_conversion(self):
        with mock.patch.dict(os.environ, {pm.ENV_FLAG: '1'}):
            mon = _monitor(tick_s=0.002)
            self.assertEqual(mon.n_ticks, 50)


class TestLeak(unittest.TestCase):
    def test_module_reads_no_truth_names(self):
        src = (ROOT / 'part_monitor.py').read_text()
        tree = ast.parse(src)
        doc_nodes = {id(n.body[0].value) for n in ast.walk(tree)
                     if isinstance(n, (ast.Module, ast.FunctionDef, ast.ClassDef)) and n.body
                     and isinstance(n.body[0], ast.Expr) and isinstance(getattr(n.body[0], 'value', None), ast.Constant)}
        hits = []
        for node in ast.walk(tree):
            if isinstance(node, ast.Name):
                hits.append(node.id)
            elif isinstance(node, ast.Attribute):
                hits.append(node.attr)
            elif isinstance(node, ast.Constant) and isinstance(node.value, str) and id(node) not in doc_nodes:
                hits.append(node.value)
            elif isinstance(node, ast.alias):
                hits.append(node.name)
            elif isinstance(node, ast.ImportFrom) and node.module:
                hits.append(node.module)
        bad = [h for h in hits for t in TRUTH_TOKENS if t in h.lower()]
        self.assertEqual(bad, [])


if __name__ == '__main__':
    unittest.main()
