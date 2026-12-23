"""Release phases (no simulation): detector, blend, phase sequence, named failures with the hand closed, background build."""
import unittest
import numpy as np

from trimstack import release_phases as RPH
from trimstack import release_phase as RP

CARRIED = 0.135 * 9.81          # carried part reading (N), about 1.32 N
NOISE = 0.05                    # TEST-ONLY residual noise sigma (N); the real value is measured, not assumed
DT = 0.005


def drive(ph, t0, t1, residual=CARRIED, fingers=False, withdraw=True):
    st = None
    t = t0
    while t <= t1 + 1e-9:
        st = ph.tick(t, residual, fingers_open=fingers, withdraw_ok=withdraw)
        t += DT
    return st


class Detector(unittest.TestCase):
    def test_on_shelf_needs_the_mean_below_half_for_100_ms(self):
        det = RPH.LoadDetector(CARRIED, DT, NOISE)
        for _ in range(int(0.2 / DT)):
            det.update(CARRIED)
        out = False
        for _ in range(int(0.2 / DT)):
            out = det.update(0.2 * CARRIED)
        self.assertTrue(out)

    def test_a_short_dip_does_not_trigger(self):
        det = RPH.LoadDetector(CARRIED, DT, NOISE)
        for _ in range(int(0.2 / DT)):
            det.update(CARRIED)
        fired = False
        for _ in range(int(0.04 / DT)):                       # 40 ms below, shorter than the 100 ms hold
            fired = fired or det.update(0.0)
        for _ in range(int(0.2 / DT)):
            fired = fired or det.update(CARRIED)
        self.assertFalse(fired)


class Blend(unittest.TestCase):
    def test_weight_ramps_and_output_is_continuous(self):
        self.assertEqual(RPH.blend_weight(0.9, 1.0), 0.0)
        self.assertAlmostEqual(RPH.blend_weight(1.25, 1.0), 0.5)
        self.assertEqual(RPH.blend_weight(2.0, 1.0), 1.0)
        ua, ub = np.array([1.0, 2.0]), np.array([0.0, 0.0])
        u_prev = RPH.blend_u(ua, ub, RPH.blend_weight(1.0, 1.0))
        u_next = RPH.blend_u(ua, ub, RPH.blend_weight(1.0 + DT, 1.0))
        self.assertLess(float(np.max(np.abs(u_next - u_prev))), 0.1)     # no step
        self.assertAlmostEqual(RPH.part_factor(0.0), 1.0)
        self.assertAlmostEqual(RPH.part_factor(1.0), 0.0)


class Phases(unittest.TestCase):
    def test_full_sequence_with_placed_check(self):
        ph = RPH.ReleasePhases(t_lowering_end=3.0, carried_N=CARRIED, dt=DT, noise_N=NOISE, withdraw_s=1.0,
                               placement_check=lambda: (True, 'placed'))
        drive(ph, 0.0, 1.0, residual=CARRIED)                 # carried
        drive(ph, 1.0, 1.5, residual=0.0)                     # on the shelf
        st = drive(ph, 1.5, 2.0, residual=0.0)
        self.assertIn(st['phase'], ('load_change', 'opening'))
        st = drive(ph, 2.0, 2.2, residual=0.0, fingers=True)
        self.assertEqual(st['phase'], 'withdrawal')
        self.assertEqual(st['hand'], 'open')
        st = drive(ph, 2.2, 3.5, residual=0.0, fingers=True)
        self.assertEqual(st['phase'], 'standing')
        st = drive(ph, 3.5, 7.0, residual=0.0, fingers=True)
        self.assertEqual(st['phase'], 'done')
        self.assertIsNone(st['failure'])

    def test_no_load_change_by_the_lowering_end_fails_with_the_hand_closed(self):
        ph = RPH.ReleasePhases(t_lowering_end=2.0, carried_N=CARRIED, dt=DT, noise_N=NOISE, withdraw_s=1.0,
                               placement_check=lambda: (True, ''))
        st = drive(ph, 0.0, 2.5, residual=CARRIED)
        self.assertEqual(st['phase'], 'failed')
        self.assertIn('no load change', st['failure'])
        self.assertEqual(st['hand'], 'closed')          # before the opening the hand closes

    def test_fingers_that_do_not_open_fail_and_keep_the_hand_closed(self):
        ph = RPH.ReleasePhases(t_lowering_end=3.0, carried_N=CARRIED, dt=DT, noise_N=NOISE, withdraw_s=1.0,
                               placement_check=lambda: (True, ''))
        drive(ph, 0.0, 1.0, residual=CARRIED)
        drive(ph, 1.0, 1.7, residual=0.0)
        st = drive(ph, 1.7, 1.7 + RPH.OPEN_TIMEOUT_S + 0.5, residual=0.0, fingers=False)
        self.assertEqual(st['phase'], 'stopped_in_opening')
        self.assertIn('did not reach the open posture', st['failure'])
        self.assertEqual(st['hand'], 'open')          # from the opening on, the hand never closes
        self.assertEqual(st['arm'], 'hold')

    def test_an_undecided_placement_fails_by_name(self):
        ph = RPH.ReleasePhases(t_lowering_end=3.0, carried_N=CARRIED, dt=DT, noise_N=NOISE, withdraw_s=0.5,
                               placement_check=lambda: (None, 'limits not validated'))
        drive(ph, 0.0, 1.0, residual=CARRIED)
        drive(ph, 1.0, 1.6, residual=0.0)
        drive(ph, 1.6, 2.2, residual=0.0, fingers=True)
        st = drive(ph, 2.2, 6.0, residual=0.0, fingers=True)
        self.assertEqual(st['phase'], 'failed')
        self.assertIn('not decided', st['failure'])
        self.assertEqual(st['hand'], 'open')


class MoreCases(unittest.TestCase):
    def test_w_does_not_step_back_after_a_failure(self):
        ph = RPH.ReleasePhases(t_lowering_end=3.0, carried_N=CARRIED, dt=DT, noise_N=NOISE, withdraw_s=1.0,
                               placement_check=lambda: (True, ''))
        drive(ph, 0.0, 1.0, residual=CARRIED)
        drive(ph, 1.0, 1.7, residual=0.0)                 # blend complete, opening
        w_before = ph.w
        st = ph.tick(1.8, 0.0, fingers_open=False)
        self.assertEqual(st['w'], w_before)
        for _ in range(5):
            st = ph.tick(1.9, 0.0, fingers_open=False)
        self.assertGreaterEqual(st['w'], w_before)

    def test_a_trigger_after_the_lowering_end_is_not_accepted(self):
        ph = RPH.ReleasePhases(t_lowering_end=1.0, carried_N=CARRIED, dt=DT, noise_N=NOISE, withdraw_s=1.0,
                               placement_check=lambda: (True, ''))
        drive(ph, 0.0, 0.9, residual=CARRIED)
        st = drive(ph, 0.95, 1.5, residual=0.0)
        self.assertEqual(st['phase'], 'failed')
        self.assertIn('no load change', st['failure'])

    def test_no_trigger_without_a_carried_reading_first(self):
        det = RPH.LoadDetector(CARRIED, DT, NOISE)
        fired = False
        for _ in range(int(0.5 / DT)):
            fired = fired or det.update(0.0)                # never carried: not armed
        self.assertFalse(fired)

    def test_withdraw_ok_false_before_the_deadline_holds_and_then_fails(self):
        ph = RPH.ReleasePhases(t_lowering_end=3.0, carried_N=CARRIED, dt=DT, noise_N=NOISE, withdraw_s=1.0,
                               placement_check=lambda: (True, ''))
        drive(ph, 0.0, 1.0, residual=CARRIED)
        drive(ph, 1.0, 1.6, residual=0.0)
        drive(ph, 1.6, 1.8, residual=0.0, fingers=True)
        st = drive(ph, 1.8, 2.5, residual=0.0, fingers=True, withdraw=False)
        self.assertEqual(st['phase'], 'withdrawal')         # late arm: holds, no early pass
        st = drive(ph, 2.5, 4.5, residual=0.0, fingers=True, withdraw=False)
        self.assertEqual(st['phase'], 'withdrawal')         # still inside the deadline (1.8 + 1.0 + 2.0 s)
        st = drive(ph, 4.5, 5.0, residual=0.0, fingers=True, withdraw=False)
        self.assertEqual(st['phase'], 'failed')
        self.assertEqual(st['hand'], 'open')

    def test_withdrawal_needs_the_flag(self):
        ph = RPH.ReleasePhases(t_lowering_end=3.0, carried_N=CARRIED, dt=DT, noise_N=NOISE, withdraw_s=1.0,
                               placement_check=lambda: (True, ''))
        drive(ph, 0.0, 1.0, residual=CARRIED)
        drive(ph, 1.0, 1.6, residual=0.0)
        drive(ph, 1.6, 1.8, residual=0.0, fingers=True)
        with self.assertRaises(ValueError):
            ph.tick(2.0, 0.0, fingers_open=True, withdraw_ok=None)

    def test_a_placement_check_error_is_a_named_failure(self):
        def boom():
            raise RuntimeError('camera lost')
        ph = RPH.ReleasePhases(t_lowering_end=3.0, carried_N=CARRIED, dt=DT, noise_N=NOISE, withdraw_s=0.5, placement_check=boom)
        drive(ph, 0.0, 1.0, residual=CARRIED)
        drive(ph, 1.0, 1.6, residual=0.0)
        drive(ph, 1.6, 2.2, residual=0.0, fingers=True)
        st = drive(ph, 2.2, 6.0, residual=0.0, fingers=True)
        self.assertEqual(st['phase'], 'failed')
        self.assertIn('check raised', st['failure'])
        self.assertEqual(st['hand'], 'open')

    def test_the_real_placement_check_is_undecided_until_the_limits_are_set(self):
        from trimstack import release_phase as RPx
        ph = RPH.ReleasePhases(t_lowering_end=3.0, carried_N=CARRIED, dt=DT, noise_N=NOISE, withdraw_s=0.5,
                               placement_check=lambda: RPx.placement_check(np.zeros(7), np.zeros(7), np.zeros(7),
                                                                           slot_offset=0.0, slot_yaw_deg=0.0, hold_ok_s=1.0))
        drive(ph, 0.0, 1.0, residual=CARRIED)
        drive(ph, 1.0, 1.6, residual=0.0)
        drive(ph, 1.6, 2.2, residual=0.0, fingers=True)
        st = drive(ph, 2.2, 6.0, residual=0.0, fingers=True)
        self.assertEqual(st['phase'], 'failed')
        self.assertIn('not decided', st['failure'])


class BackgroundBuild(unittest.TestCase):
    def test_get_times_out_instead_of_blocking(self):
        import time
        blend = RPH.TableBlend(lambda: (time.sleep(2.0), 'A')[1], lambda: 'B').start()
        with self.assertRaises(RuntimeError):
            blend.get(timeout=0.05)
        self.assertFalse(blend.ready())

    def test_ready_is_false_after_a_failed_build(self):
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

    def test_both_tables_are_built_in_the_background_and_returned(self):
        blend = RPH.TableBlend(lambda: 'A', lambda: 'B').start()
        self.assertEqual(blend.get(), ('A', 'B'))
        self.assertTrue(blend.ready())

    def test_a_failed_build_is_surfaced_not_silent(self):
        def bad():
            raise ValueError('no load split')
        blend = RPH.TableBlend(lambda: 'A', bad).start()
        with self.assertRaises(RuntimeError):
            blend.get()


class Rules(unittest.TestCase):
    def test_the_detector_refuses_to_run_without_a_measured_noise(self):
        with self.assertRaises(ValueError):
            RPH.LoadDetector(CARRIED, DT, None)
        with self.assertRaises(ValueError):
            RPH.LoadDetector(CARRIED, DT, 0.0)

    def test_a_failure_during_the_opening_stops_with_the_hand_open(self):
        ph = RPH.ReleasePhases(t_lowering_end=3.0, carried_N=CARRIED, dt=DT, noise_N=NOISE, withdraw_s=1.0,
                               placement_check=lambda: (True, ''))
        drive(ph, 0.0, 1.0, residual=CARRIED)
        drive(ph, 1.0, 1.7, residual=0.0)
        st = drive(ph, 1.7, 1.7 + RPH.OPEN_TIMEOUT_S + 0.5, residual=0.0, fingers=False)
        self.assertEqual(st['phase'], 'stopped_in_opening')
        self.assertEqual(st['hand'], 'open')
        self.assertEqual(st['arm'], 'hold')
        st2 = drive(ph, 5.0, 6.0, residual=0.0, fingers=True)
        self.assertEqual(st2['phase'], 'stopped_in_opening')  # terminal: no automatic retreat or re-open


if __name__ == '__main__':
    unittest.main()
