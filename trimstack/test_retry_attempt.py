"""Tests of the second-attempt sequencing (trimstack/retry_attempt.py). Stand-in planner and guard; no simulation."""
import unittest
import numpy as np

from trimstack import retry_attempt as RA


class FakeGuard:
    """zero_collect gets the raw norm as tau_cmd (test shortcut); zero_ok is False when a raw sample reaches 2 N."""
    def __init__(self, zero_fail=False):
        self.zero_buf = []; self.zero_ok = True; self.zero_fail = zero_fail; self.activated = []; self.zero = None
    def zero_collect(self, qpos, qvel, qacc, tau_cmd):
        n = float(np.linalg.norm(np.atleast_1d(tau_cmd)))
        self.zero_buf.append(n)
        if n >= 2.0 or self.zero_fail:
            self.zero_ok = False
    def zero_finish(self):
        if not self.zero_ok:
            raise ValueError('zero_finish: raw residual above 2.0 N')
        self.zero = np.zeros(8); return self.zero
    def activate(self, t):
        self.activated.append(t)


def planner_ok(joints, body, W, posture, mouth_dy_mm=12.0, end_dz_mm=4.0, rest_ramp_m=0.10):
    return dict(ok=True, reason='', t=np.zeros(3), q=np.zeros((3, 8)))


def planner_refuse(joints, body, W, posture, mouth_dy_mm=12.0, end_dz_mm=4.0, rest_ramp_m=0.10):
    return dict(ok=False, reason='no path with all rules')


def planner_raises(joints, body, W, posture, mouth_dy_mm=12.0, end_dz_mm=4.0, rest_ramp_m=0.10):
    raise RuntimeError('boom')


PICK = dict(pos=(0.0, 0.0, 1.0), rpy=(0.0, 0.0, 0.0))
MEAS_OK = dict(pos=(0.005, 0.0, 1.0), rpy=(0.0, 0.0, np.radians(2.0)))


def stop(att, zero_norm=0.1, meas=MEAS_OK, t_wp=11.5):
    """Runs the 2.5 s stop at 100 Hz from t_wp, zero samples in [1, 2), measurement at the end."""
    t = t_wp
    att.on_waiting_point(t)
    for k in range(1, 251):
        t = t_wp + 0.01 * k
        s = t - t_wp
        m = meas if s >= RA.STOP_S - 1e-9 else None
        att.on_stop_sample(t, np.zeros(8), np.zeros(8), np.zeros(8), np.array([zero_norm]), np.zeros(8), np.zeros(6), m, 'bench truth (labelled)')
    return t


def through_backoff(att, t_alarm=10.0):
    att.on_alarm(t_alarm); att.on_alarm_clear(t_alarm + 0.2)
    att.on_backoff_done(t_alarm + 0.8)


class Sequence(unittest.TestCase):
    def test_full_sequence_reaches_path_and_logs_the_age(self):
        g = FakeGuard(); att = RA.Attempt(PICK, planner_ok, {}, g)
        through_backoff(att); stop(att)
        self.assertEqual(att.state, 'enter', att.log)
        self.assertEqual(len(g.activated), 1)
        att.on_path_start(att.meas['t'] + 3.0)
        self.assertEqual(att.state, 'path'); self.assertTrue(any('measurement age 3.00' in x for x in att.log))
        att.on_insertion_end(att.meas['t'] + 6.0); self.assertEqual(att.state, 'done')

    def test_second_contact_in_each_step_is_failed(self):
        att = RA.Attempt(PICK, planner_ok, {}, FakeGuard()); through_backoff(att)
        att.on_waiting_point(11.5); att.on_alarm(11.6)
        self.assertEqual(att.state, 'failed')

    def test_alarm_during_backoff_not_cleared_is_failed(self):
        att = RA.Attempt(PICK, planner_ok, {}, FakeGuard())
        att.on_alarm(10.0); att.on_backoff_done(10.8)
        self.assertEqual(att.state, 'failed'); self.assertIn('not cleared', att.reason)

    def test_repeated_alarm_in_backoff_keeps_backing_off(self):
        att = RA.Attempt(PICK, planner_ok, {}, FakeGuard())
        att.on_alarm(10.0); r = att.on_alarm(10.1)
        self.assertEqual(r['cmd'], 'backoff')

    def test_planner_refusal_and_exception_are_failed(self):
        att = RA.Attempt(PICK, planner_refuse, {}, FakeGuard()); through_backoff(att); stop(att)
        self.assertEqual(att.state, 'failed'); self.assertIn('planner refused', att.reason)
        att = RA.Attempt(PICK, planner_raises, {}, FakeGuard()); through_backoff(att); stop(att)
        self.assertEqual(att.state, 'failed'); self.assertIn('planner exception', att.reason)

    def test_measurement_refusals(self):
        for bad in (None, dict(pos=(np.nan, 0, 1.0), rpy=(0, 0, 0)), dict(pos=(0, 0, 1.0))):
            att = RA.Attempt(PICK, planner_ok, {}, FakeGuard()); through_backoff(att); stop(att, meas=bad)
            self.assertEqual(att.state, 'failed', bad); self.assertIn('measurement refused', att.reason)

    def test_zero_refusals(self):
        att = RA.Attempt(PICK, planner_ok, {}, FakeGuard()); through_backoff(att); stop(att, zero_norm=2.5)
        self.assertEqual(att.state, 'failed'); self.assertIn('zero refused', att.reason)
        att = RA.Attempt(PICK, planner_ok, {}, FakeGuard(zero_fail=True)); through_backoff(att); stop(att)
        self.assertEqual(att.state, 'failed'); self.assertIn('zero refused', att.reason)

    def test_too_few_zero_samples_refused(self):
        att = RA.Attempt(PICK, planner_ok, {}, FakeGuard()); through_backoff(att)
        att.on_waiting_point(11.5); att.zero_n = 3
        att.on_stop_sample(14.0, np.zeros(8), np.zeros(8), np.zeros(8), np.array([0.1]), np.zeros(8), np.zeros(6), MEAS_OK, 'x')
        self.assertEqual(att.state, 'failed'); self.assertIn('samples', att.reason)

    def test_part_beyond_the_pick_limits(self):
        far = dict(pos=(0.025, 0.0, 1.0), rpy=(0.0, 0.0, 0.0))            # 25 mm
        att = RA.Attempt(PICK, planner_ok, {}, FakeGuard()); through_backoff(att); stop(att, meas=far)
        self.assertEqual(att.state, 'failed'); self.assertIn('beyond the limit', att.reason)
        pitched = dict(pos=(0.0, 0.0, 1.0), rpy=(0.0, np.radians(10.45), 0.0))   # 10.45 deg in pitch
        att = RA.Attempt(dict(pos=(0.0, 0.0, 1.0), rpy=(0.0, np.radians(45.0), 0.0)), planner_ok, {}, FakeGuard())
        through_backoff(att); stop(att, meas=dict(pos=(0.0, 0.0, 1.0), rpy=(0.0, np.radians(55.45), 0.0)))
        self.assertEqual(att.state, 'failed'); self.assertIn('beyond the limit', att.reason)

    def test_budget_enforced_at_path_start(self):
        att = RA.Attempt(PICK, planner_ok, {}, FakeGuard()); through_backoff(att); stop(att)
        att.on_path_start(att.meas['t'] + 86.0)
        self.assertEqual(att.state, 'failed'); self.assertIn('budget', att.reason)

    def test_enabled_only_with_the_switch(self):
        self.assertFalse(RA.enabled({})); self.assertTrue(RA.enabled({'TRIM_RETRY': '1'}))


if __name__ == '__main__':
    unittest.main()
