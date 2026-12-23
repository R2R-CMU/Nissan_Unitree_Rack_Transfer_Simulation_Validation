"""Release phases (no simulation): detector on the measured signal, blend, phase sequence, confirm, named failure exits,
and the background build. Signal values from the bench: noise sd 0.016 N, peak drop at shelf contact 0.42 N (true shelf
force 0.67 N); the confirm threshold is 0.66 N. NOISE here is the bench value, not a fit."""
import time
import unittest
from unittest import mock
import numpy as np

from trimstack import release_phases as RPH
from trimstack import release_phase as RP

DT = 0.005
NOISE = 0.016                   # bench standstill sd (N)
BASE = [0.0] * 60               # pre-lowering baseline (300 ms of samples)
NORMAL = 0.0                    # signal at the baseline (part carried, no contact)
SHELF_OK = -0.70                # drop 0.70 N: above the confirm threshold (0.66 N)
SHELF_TRIGGER = -0.42           # the bench peak drop at shelf contact: this fires the trigger (0.42 N > 0.2 N)
SHELF_WEAK = -0.42              # the same contact, if it stays at that level through the fade: below the 0.66 N confirm


def make(placement=lambda: (True, ''), t_low_end=None, withdraw_s=1.0):
    return RPH.ReleasePhases(t_lowering_end=t_low_end, baseline_samples=BASE, dt=DT, withdraw_s=withdraw_s,
                             noise_N=NOISE, placement_check=placement)


def drive(ph, t0, t1, residual=NORMAL, fingers=False, withdraw=True):
    st, t = None, t0
    while t <= t1 + 1e-9:
        st = ph.tick(t, residual, fingers_open=fingers, withdraw_ok=withdraw)
        t += DT
    return st


class Detector(unittest.TestCase):
    def test_threshold_is_the_larger_of_0p2_N_and_four_noise_sd(self):
        self.assertAlmostEqual(RPH.LoadDetector(DT, 0.016).thr, 0.2)        # 4 x 0.016 = 0.064 < 0.2
        self.assertAlmostEqual(RPH.LoadDetector(DT, 0.1).thr, 0.4)          # 4 x 0.1 = 0.4 > 0.2

    def test_a_drop_held_for_100_ms_fires(self):
        det = RPH.LoadDetector(DT, NOISE)
        det.set_baseline(BASE)
        fired = False
        for _ in range(int(0.2 / DT)):
            fired = fired or det.update(SHELF_OK)
        self.assertTrue(fired)

    def test_a_short_dip_does_not_fire(self):
        det = RPH.LoadDetector(DT, NOISE)
        det.set_baseline(BASE)
        fired = False
        for _ in range(int(0.04 / DT)):
            fired = fired or det.update(SHELF_OK)
        for _ in range(int(0.2 / DT)):
            fired = fired or det.update(NORMAL)
        self.assertFalse(fired)

    def test_the_noise_must_be_measured(self):
        for bad in (None, 0.0, float('nan')):
            with self.assertRaises(ValueError):
                RPH.LoadDetector(DT, bad)

    def test_the_baseline_must_be_set_first(self):
        with self.assertRaises(RuntimeError):
            RPH.LoadDetector(DT, NOISE).update(0.0)


class Blend(unittest.TestCase):
    def test_weight_ramps_and_output_is_continuous(self):
        self.assertEqual(RPH.blend_weight(0.9, 1.0), 0.0)
        self.assertAlmostEqual(RPH.blend_weight(1.25, 1.0), 0.5)
        self.assertEqual(RPH.blend_weight(2.0, 1.0), 1.0)
        ua, ub = np.array([1.0, 2.0]), np.array([0.0, 0.0])
        u_prev = RPH.blend_u(ua, ub, RPH.blend_weight(1.0, 1.0))
        u_next = RPH.blend_u(ua, ub, RPH.blend_weight(1.0 + DT, 1.0))
        self.assertLess(float(np.max(np.abs(u_next - u_prev))), 0.1)
        self.assertAlmostEqual(RPH.part_factor(0.0), 1.0)
        self.assertAlmostEqual(RPH.part_factor(1.0), 0.0)


class Sequence(unittest.TestCase):
    def test_full_sequence_lower_detect_confirm_open_withdraw_done(self):
        ph = make()
        drive(ph, 0.0, 1.0, residual=NORMAL)                       # lowering, no contact
        drive(ph, 1.0, 1.5, residual=SHELF_TRIGGER)                # shelf contact at the 0.42 N peak
        st = drive(ph, 1.5, 2.0, residual=-1.3)                    # the drop grows during the fade and confirms
        self.assertIn(st['phase'], ('load_change', 'opening'))
        st = drive(ph, 2.0, 2.2, residual=SHELF_OK, fingers=True)
        self.assertEqual(st['phase'], 'withdrawal')
        self.assertEqual(st['hand'], 'open')
        st = drive(ph, 2.2, 3.5, residual=SHELF_OK, fingers=True)
        self.assertEqual(st['phase'], 'standing')
        st = drive(ph, 3.5, 7.0, residual=SHELF_OK, fingers=True)
        self.assertEqual(st['phase'], 'done')
        self.assertIsNone(st['failure'])


class LoweringGate(unittest.TestCase):
    def test_the_opening_waits_for_the_end_of_the_lowering_path(self):
        ph = make(t_low_end=2.0)
        drive(ph, 0.0, 1.0, residual=NORMAL)
        drive(ph, 1.0, 1.6, residual=SHELF_OK)
        st = drive(ph, 1.6, 1.9, residual=SHELF_OK)               # the fade is over but the path is not
        self.assertEqual(st['phase'], 'load_change')
        st = ph.tick(2.0, SHELF_OK, fingers_open=False)
        self.assertEqual(st['phase'], 'opening')

    def test_a_non_finite_signal_while_lowering_fails_closed(self):
        ph = make()
        drive(ph, 0.0, 1.0, residual=NORMAL)
        st = ph.tick(1.0, float('nan'))
        self.assertEqual(st['phase'], 'failed')
        self.assertEqual(st['hand'], 'closed')

    def test_a_nan_drop_does_not_pass_the_confirm(self):
        ph = make()
        drive(ph, 0.0, 1.0, residual=NORMAL)
        drive(ph, 1.0, 1.5, residual=SHELF_WEAK)
        st = ph.tick(1.5, float('nan'))
        self.assertEqual(st['phase'], 'failed')
        self.assertEqual(st['hand'], 'closed')


class Exits(unittest.TestCase):
    def test_no_contact_by_the_lowering_end_fails_with_the_hand_closed(self):
        ph = make(t_low_end=2.0)
        st = drive(ph, 0.0, 2.5, residual=NORMAL)
        self.assertEqual(st['phase'], 'failed')
        self.assertIn('no load change', st['failure'])
        self.assertEqual(st['hand'], 'closed')

    def test_a_contact_below_the_confirm_threshold_stays_closed(self):
        ph = make()
        drive(ph, 0.0, 1.0, residual=NORMAL)
        drive(ph, 1.0, 1.5, residual=SHELF_WEAK)
        st = drive(ph, 1.5, 2.5, residual=SHELF_WEAK)
        self.assertEqual(st['phase'], 'not_confirmed')
        self.assertIn('confirm', st['failure'])
        self.assertEqual(st['hand'], 'closed')
        self.assertTrue(st['retry_allowed'])

    def test_confirm_uses_the_drop_during_the_fade_not_the_trigger_value(self):
        # trigger at the 0.42 N peak, then the signal drops further to -1.3 N during the fade: must confirm
        ph = make()
        drive(ph, 0.0, 1.0, residual=NORMAL)
        drive(ph, 1.0, 1.15, residual=SHELF_TRIGGER)
        st = drive(ph, 1.15, 2.0, residual=-1.3)
        self.assertEqual(st['phase'], 'opening')
        # trigger at 0.70 N, signal back to 0 during the fade: must fail with the hand closed
        ph = make()
        drive(ph, 0.0, 1.0, residual=NORMAL)
        drive(ph, 1.0, 1.15, residual=SHELF_OK)
        st = drive(ph, 1.15, 2.5, residual=NORMAL)
        self.assertEqual(st['phase'], 'not_confirmed')
        self.assertIn('confirm', st['failure'])
        self.assertEqual(st['hand'], 'closed')

    def test_fingers_that_do_not_open_stop_in_the_opening_with_the_hand_open(self):
        ph = make()
        drive(ph, 0.0, 1.0, residual=NORMAL)
        drive(ph, 1.0, 1.7, residual=SHELF_OK)
        st = drive(ph, 1.7, 1.7 + RPH.OPEN_TIMEOUT_S + 0.5, residual=SHELF_OK, fingers=False)
        self.assertEqual(st['phase'], 'stopped_in_opening')
        self.assertEqual(st['hand'], 'open')
        self.assertEqual(st['arm'], 'hold')
        st2 = drive(ph, 5.0, 6.0, residual=SHELF_OK, fingers=True)
        self.assertEqual(st2['phase'], 'stopped_in_opening')    # terminal

    def test_a_late_arm_holds_and_then_fails_after_the_deadline(self):
        ph = make()
        drive(ph, 0.0, 1.0, residual=NORMAL)
        drive(ph, 1.0, 1.6, residual=SHELF_OK)
        drive(ph, 1.6, 1.8, residual=SHELF_OK, fingers=True)
        st = drive(ph, 1.8, 2.5, residual=SHELF_OK, fingers=True, withdraw=False)
        self.assertEqual(st['phase'], 'withdrawal')
        st = drive(ph, 2.5, 4.5, residual=SHELF_OK, fingers=True, withdraw=False)
        self.assertEqual(st['phase'], 'withdrawal')
        st = drive(ph, 4.5, 5.0, residual=SHELF_OK, fingers=True, withdraw=False)
        self.assertEqual(st['phase'], 'failed')
        self.assertEqual(st['hand'], 'open')

    def test_an_undecided_placement_fails_by_name(self):
        ph = make(placement=lambda: (None, 'limits not validated'), withdraw_s=0.5)
        drive(ph, 0.0, 1.0, residual=NORMAL)
        drive(ph, 1.0, 1.6, residual=SHELF_OK)
        drive(ph, 1.6, 2.2, residual=SHELF_OK, fingers=True)
        st = drive(ph, 2.2, 6.0, residual=SHELF_OK, fingers=True)
        self.assertEqual(st['phase'], 'failed')
        self.assertIn('not decided', st['failure'])
        self.assertEqual(st['hand'], 'open')

    def test_a_placement_check_error_is_a_named_failure(self):
        def boom():
            raise RuntimeError('camera lost')
        ph = make(placement=boom, withdraw_s=0.5)
        drive(ph, 0.0, 1.0, residual=NORMAL)
        drive(ph, 1.0, 1.6, residual=SHELF_OK)
        drive(ph, 1.6, 2.2, residual=SHELF_OK, fingers=True)
        st = drive(ph, 2.2, 6.0, residual=SHELF_OK, fingers=True)
        self.assertEqual(st['phase'], 'failed')
        self.assertIn('check raised', st['failure'])
        self.assertEqual(st['hand'], 'open')

    def test_w_does_not_step_back_after_a_failure(self):
        ph = make()
        drive(ph, 0.0, 1.0, residual=NORMAL)
        drive(ph, 1.0, 1.7, residual=SHELF_OK)
        w_before = ph.w
        st = ph.tick(1.8, SHELF_OK, fingers_open=False)
        self.assertEqual(st['w'], w_before)

    def test_the_real_placement_check_is_undecided_until_the_limits_are_set(self):
        ph = make(placement=lambda: RP.placement_check(np.zeros(7), np.zeros(7), np.zeros(7),
                                                      slot_offset=0.0, slot_yaw_deg=0.0, hold_ok_s=1.0), withdraw_s=0.5)
        drive(ph, 0.0, 1.0, residual=NORMAL)
        drive(ph, 1.0, 1.6, residual=SHELF_OK)
        drive(ph, 1.6, 2.2, residual=SHELF_OK, fingers=True)
        st = drive(ph, 2.2, 6.0, residual=SHELF_OK, fingers=True)
        self.assertEqual(st['phase'], 'failed')
        self.assertIn('not decided', st['failure'])


class BackgroundBuild(unittest.TestCase):
    def test_both_tables_are_built_in_the_background_and_returned(self):
        blend = RPH.TableBlend(lambda: 'A', lambda: 'B').start()
        self.assertEqual(blend.get(), ('A', 'B'))
        self.assertTrue(blend.ready())

    def test_get_times_out_instead_of_blocking(self):
        blend = RPH.TableBlend(lambda: (time.sleep(2.0), 'A')[1], lambda: 'B').start()
        with self.assertRaises(RuntimeError):
            blend.get(timeout=0.05)
        self.assertFalse(blend.ready())

    def test_a_failed_build_is_surfaced_and_not_ready(self):
        def bad():
            raise ValueError('no load split')
        blend = RPH.TableBlend(lambda: 'A', bad).start()
        with self.assertRaises(RuntimeError):
            blend.get()
        self.assertFalse(blend.ready())

    def test_a_system_exit_in_a_build_is_surfaced(self):
        def exits():
            raise SystemExit(3)
        blend = RPH.TableBlend(lambda: 'A', exits).start()
        with self.assertRaises(RuntimeError):
            blend.get()


if __name__ == '__main__':
    unittest.main()


class Raise(unittest.TestCase):
    def _plan(self):
        n = 201
        q_lower = np.linspace(np.zeros(8), np.ones(8), n)
        return dict(q_lower=q_lower, q_open=np.zeros((51, 8)), q_out=np.zeros((681, 8)), dt_plan=0.01)

    def test_a_failed_confirm_raises_along_the_reversed_path_and_ramps_the_weight_back(self):
        ph = RPH.ReleasePhases(None, BASE, DT, 1.0, NOISE, plan=self._plan(), retries_left=1)
        drive(ph, 0.0, 1.0, residual=NORMAL)
        st = drive(ph, 1.0, 1.7, residual=SHELF_WEAK)          # trigger at 1.115 s; the weight is full at 1.615 s
        self.assertEqual(st['phase'], 'raise')
        st = ph.tick(1.7, SHELF_WEAK)
        self.assertLess(st['w'], 1.0)
        st = ph.tick(2.2, SHELF_WEAK)
        self.assertEqual(st['w'], 0.0)
        self.assertLess(float(st['arm_q'].mean()), 1.0)          # moving back along the reversed path
        st = drive(ph, 2.2, 4.5, residual=SHELF_WEAK)
        self.assertEqual(st['phase'], 'not_confirmed')
        self.assertTrue(st['retry_allowed'])

    def test_no_retry_left_is_reported(self):
        ph = RPH.ReleasePhases(None, BASE, DT, 1.0, NOISE, plan=self._plan(), retries_left=0)
        drive(ph, 0.0, 1.0, residual=NORMAL)
        drive(ph, 1.0, 1.5, residual=SHELF_WEAK)
        st = drive(ph, 1.5, 4.5, residual=SHELF_WEAK)
        self.assertEqual(st['phase'], 'not_confirmed')
        self.assertFalse(st['retry_allowed'])

    def test_the_withdrawal_arm_command_starts_at_the_phase_entry(self):
        plan = self._plan()
        plan['q_out'] = np.array([np.full(8, 0.1 * k) for k in range(681)])
        ph = RPH.ReleasePhases(None, BASE, DT, 6.0, NOISE, plan=plan)
        drive(ph, 0.0, 1.0, residual=NORMAL)
        drive(ph, 1.0, 1.6, residual=SHELF_OK)
        st = drive(ph, 1.6, 2.0, residual=SHELF_OK, fingers=False)            # the arm is still at the lift: no entry yet
        self.assertEqual(st['phase'], 'opening')
        st = ph.tick(3.0, SHELF_OK, fingers_open=True)                       # entry at 3.0 s: the withdrawal command is q_out[0]
        self.assertEqual(st['phase'], 'withdrawal')
        np.testing.assert_allclose(st['arm_q'], plan['q_out'][0])
        st = ph.tick(3.5, SHELF_OK, fingers_open=True, withdraw_ok=True)
        np.testing.assert_allclose(st['arm_q'], plan['q_out'][50])
