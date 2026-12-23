"""wrist_fit_bg: the result comes never sooner than the budget and later if the calculation was slower; a refusal is a result."""
import os
import unittest
from unittest import mock
import numpy as np
from trimstack import wrist_fit as wf
from trimstack import wrist_fit_bg as bg

DEPTH, JOINTS = np.ones((540, 960)), np.zeros(43)
GOOD = dict(ok=True, reason='accepted', T_wrist_part=np.eye(4), moved_mm=12.5, moved_deg=1.5)


def job(result=GOOD, wall=1., t0=100., error=None, **budget):
    """A job started at t0 whose calculation took `wall` seconds on the wall clock."""
    fit = mock.Mock()
    fit.walk_end.return_value, fit.walk_end.side_effect = result, error
    j = bg.WalkEndJob(fit, **budget)
    with mock.patch.object(bg.time, 'perf_counter', side_effect=[0., wall]):
        j.start(DEPTH, JOINTS, .02, t0)
    (d, q, age), _ = fit.walk_end.call_args
    assert d is DEPTH and q is JOINTS and age == .02
    return j


class TestWalkEndJob(unittest.TestCase):
    def test_not_sooner_than_the_budget(self):
        self.assertEqual(bg.BUDGET_S, 3.5)
        j = job(wall=1.)
        self.assertIsNone(j.poll(100.))
        self.assertIsNone(j.poll(103.498))
        r = j.poll(103.5)
        self.assertEqual((r['ok'], r['compute_s'], r['charged_s']), (True, 1., 3.5))
        self.assertIs(j.poll(200.), r)

    def test_other_budget(self):
        fast, slow = job(wall=.2, budget_s=.5), job(wall=.7, budget_s=.5)
        self.assertIsNone(fast.poll(100.499))
        self.assertEqual(fast.poll(100.5)['charged_s'], .5)
        self.assertIsNone(slow.poll(100.5))                      # slot over, not ready: the flow refuses
        self.assertEqual(slow.poll(100.7)['charged_s'], .7)
        for bad in (float('nan'), float('inf'), None, '1', -1.):
            self.assertRaises(ValueError, bg.WalkEndJob, mock.Mock(), bad)

    def test_rounding_of_the_clock(self):
        self.assertLess(32.12 - 28.62, 3.5)                      # the case the tolerance is for
        self.assertTrue(job(t0=28.62).poll(32.12)['ok'])
        self.assertIsNone(job(t0=28.62).poll(32.1199))

    def test_error_in_walk_end_is_a_refusal(self):
        j = job(error=TypeError('x'))
        self.assertIsNone(j.poll(100.))
        r = j.poll(103.5)
        self.assertEqual((r['ok'], r['reason'], r['T_wrist_part'], r['charged_s']), (False, 'walk_end failed: TypeError: x', None, 3.5))

    def test_slow_calculation_is_charged_in_full(self):
        j = job(wall=6.)
        self.assertIsNone(j.poll(105.99))
        self.assertEqual(j.poll(106.)['charged_s'], 6.)

    def test_refusal_is_a_result_and_also_waits(self):
        j = job(dict(ok=False, reason='second pose', T_wrist_part=None))
        self.assertIsNone(j.poll(103.))
        r = j.poll(104.)
        self.assertEqual((r['ok'], r['reason'], r['T_wrist_part'], r['used_mm']), (False, 'second pose', None, (None, 35.)))

    def test_used_share_of_the_movement_limit(self):
        r = job().poll(200.)
        self.assertEqual((r['used_mm'], r['used_deg']), ((12.5, 35.), (1.5, 6.)))

    def test_wrong_use_is_an_error(self):
        self.assertRaises(RuntimeError, bg.WalkEndJob(mock.Mock()).poll, 0.)
        for clock in (float('nan'), float('inf'), None, '1'):
            self.assertRaises(ValueError, bg.WalkEndJob(mock.Mock()).start, DEPTH, JOINTS, 0., clock)
            self.assertRaises(ValueError, job().poll, clock)
        self.assertRaises(RuntimeError, job().start, DEPTH, JOINTS, 0., 101.)


class TestWaitingPointJob(unittest.TestCase):
    LAST = np.eye(4)

    def job(self, wall, result=GOOD, last=LAST):
        fit = mock.Mock(spec=['waiting_point'])                  # any other call of the fit is an error
        fit.waiting_point.return_value = result
        j = bg.WaitingPointJob(fit, .5)
        with mock.patch.object(bg.time, 'perf_counter', side_effect=[0., wall]):
            j.start(DEPTH, JOINTS, last, .02, 10.)
        (d, q, given, age), _ = fit.waiting_point.call_args
        self.assertTrue(d is DEPTH and q is JOINTS and given is last and age == .02)
        return j

    def test_calls_waiting_point_with_the_last_pose_and_charges_the_time(self):
        j = self.job(.2)
        self.assertIsNone(j.poll(10.499))
        r = j.poll(10.5)
        self.assertEqual((r['ok'], r['reason'], r['charged_s'], r['used_mm']), (True, 'accepted', .5, (12.5, 35.)))

    def test_late_result_is_not_ready_at_the_end_of_the_slot(self):
        j = self.job(.73)
        self.assertIsNone(j.poll(10.5))
        self.assertEqual(j.poll(10.73)['charged_s'], .73)

    def test_missing_last_pose_is_a_refusal(self):
        fit = object.__new__(wf.WristFit)
        j = bg.WaitingPointJob(fit, .5)
        with mock.patch.dict(os.environ, {wf.FLAG: '1'}):
            j.start(DEPTH, JOINTS, None, .02, 0.)
        r = j.poll(5.)
        self.assertEqual((r['ok'], r['reason'], r['T_wrist_part']), (False, 'no earlier estimate', None))

    def test_budget_must_be_given(self):
        self.assertRaises(TypeError, bg.WaitingPointJob, mock.Mock())
        self.assertRaises(ValueError, bg.WaitingPointJob, mock.Mock(), float('nan'))

    def test_error_names_the_call(self):
        fit = mock.Mock()
        fit.waiting_point.side_effect = KeyError('x')
        j = bg.WaitingPointJob(fit, .5)
        j.start(DEPTH, JOINTS, self.LAST, .02, 0.)
        self.assertEqual(j.poll(5.)['reason'], "waiting_point failed: KeyError: 'x'")


if __name__ == '__main__':
    unittest.main()
