"""Release, withdrawal and placement check (variant c). Pure logic: the simulator enters through callables only."""
import unittest
from unittest import mock
import numpy as np

from trimstack import release_phase as RP


class OpenRows(unittest.TestCase):
    def test_rows_go_from_closed_to_open_and_the_part_weight_fades_to_zero(self):
        close = np.zeros(7)
        opn = np.ones(7) * 0.8
        rows, w = RP.open_rows(close, opn, secs=0.5, dt=0.01)
        np.testing.assert_allclose(rows[0], close)
        np.testing.assert_allclose(rows[-1], opn)
        self.assertEqual(len(rows), len(w))
        self.assertAlmostEqual(w[0], 1.0)
        self.assertAlmostEqual(w[-1], 0.0)
        self.assertTrue(np.all(np.diff(w) <= 0))

    def test_shape_mismatch_is_refused(self):
        with self.assertRaises(ValueError):
            RP.open_rows(np.zeros(7), np.zeros(6))


class Withdraw(unittest.TestCase):
    def _kin(self, front0):
        # synthetic: the hand front moves 1 m per m of withdrawal along -x; the posture changes slightly per step
        state = dict(s=0.0)

        def ik(z_prev, pos):
            state['s'] = float(pos[0]) * -1.0          # pos = s * direction, direction (-1, 0, 0)
            z = np.asarray(z_prev, float) + 1e-4
            return z, np.array([state['s']])

        def front(q_full):
            return front0 - float(q_full[0])          # q_full carries the distance travelled
        return ik, front

    def test_the_line_stops_at_the_front_threshold_and_the_smoothed_end_passes(self):
        ik, front = self._kin(-0.05)
        z0 = np.zeros(8)
        rows, info = RP.withdraw_path(z0, np.array([-1.0, 0.0, 0.0]), ik, front)
        self.assertLessEqual(info['front_end_raw_m'], RP.WITHDRAW_STOP_X_M + 1e-9)
        self.assertEqual(rows.shape[1], 8)
        np.testing.assert_allclose(rows[0], z0)
        self.assertTrue(RP.end_check(-0.12))

    def test_a_withdrawal_that_never_reaches_the_stop_is_refused(self):
        def ik(z_prev, pos):
            return np.asarray(z_prev, float), np.array([float(pos[0]) * -0.05])

        def front(q_full):
            return -0.05 - float(q_full[0])
        with self.assertRaises(ValueError):
            RP.withdraw_path(np.zeros(8), np.array([-1.0, 0.0, 0.0]), ik, front)

    def test_a_smoothed_end_above_the_limit_is_refused(self):
        with self.assertRaises(ValueError):
            RP.end_check(-0.09)
        self.assertTrue(RP.end_check(-0.11))


class PlacementCheck(unittest.TestCase):
    OPEN = np.zeros(7)

    def setUp(self):
        # TEST-ONLY limits so the decision logic runs; the module constants stay None until validated
        patcher = mock.patch.multiple(RP, FINGER_TAU_MAX_NM=0.5, SLOT_TOL_M=0.006, SLOT_TOL_DEG=2.0)
        patcher.start()
        self.addCleanup(patcher.stop)

    def test_unvalidated_limits_refuse_the_decision(self):
        with mock.patch.multiple(RP, FINGER_TAU_MAX_NM=None):
            ok, why, _ = RP.placement_check(self.OPEN, self.OPEN, np.zeros(7), slot_offset=0.0, slot_yaw_deg=0.0, hold_ok_s=1.0)
        self.assertFalse(ok)
        self.assertIn('not validated', why)

    def test_part_still_in_the_hand_is_not_placed(self):
        f = np.full(7, 0.2)                  # fingers not at open
        ok, why, d = RP.placement_check(f, self.OPEN, np.zeros(7), slot_offset=0.0, slot_yaw_deg=0.0, hold_ok_s=1.0)
        self.assertFalse(ok)
        self.assertIn('still be in the hand', why)

    def test_a_loaded_hand_is_not_placed(self):
        tau = np.zeros(7)
        tau[2] = 1.0
        ok, why, _ = RP.placement_check(self.OPEN, self.OPEN, tau, slot_offset=0.0, slot_yaw_deg=0.0, hold_ok_s=1.0)
        self.assertFalse(ok)

    def test_open_hand_but_no_slot_view_is_not_placed(self):
        ok, why, _ = RP.placement_check(self.OPEN, self.OPEN, np.zeros(7), slot_offset=None, slot_yaw_deg=None, hold_ok_s=1.0)
        self.assertFalse(ok)
        self.assertIn('not seen', why)

    def test_part_outside_the_slot_tolerance_is_not_placed(self):
        ok, why, _ = RP.placement_check(self.OPEN, self.OPEN, np.zeros(7), slot_offset=0.02, slot_yaw_deg=0.0, hold_ok_s=1.0)
        self.assertFalse(ok)
        self.assertIn('outside the slot', why)

    def test_evidence_must_hold_before_placed(self):
        ok, why, _ = RP.placement_check(self.OPEN, self.OPEN, np.zeros(7), slot_offset=0.001, slot_yaw_deg=0.5, hold_ok_s=0.1)
        self.assertFalse(ok)
        self.assertIn('need', why)

    def test_all_evidence_placed(self):
        ok, why, d = RP.placement_check(self.OPEN, self.OPEN, np.zeros(7), slot_offset=0.001, slot_yaw_deg=0.5, hold_ok_s=0.6)
        self.assertTrue(ok)
        self.assertTrue(d['hand_open'])


class Sequence(unittest.TestCase):
    def test_phases_go_open_withdraw_stand_check_done_and_the_part_weight_is_zero_after_opening(self):
        seq = RP.ReleaseSequence(open_secs=0.5, stand_s=2.0)
        seq.set_withdraw(1.5)
        seq.start(10.0)
        self.assertEqual(seq.advance(10.2), 'open')
        self.assertAlmostEqual(seq.part_weight(10.25), 0.5)
        self.assertEqual(seq.advance(10.6), 'withdraw')
        self.assertEqual(seq.part_weight(10.6), 0.0)            # part_kg 0 from the moment the hand is open
        self.assertEqual(seq.advance(12.2), 'stand')
        self.assertEqual(seq.advance(14.0), 'check')            # stand over, no placement result yet
        self.assertEqual(seq.advance(14.1, check_ready=True), 'done')

    def test_the_part_weight_is_one_before_the_release(self):
        seq = RP.ReleaseSequence()
        seq.start(5.0)
        self.assertEqual(seq.part_weight(4.9), 1.0)

    def test_advance_before_start_is_refused(self):
        with self.assertRaises(RuntimeError):
            RP.ReleaseSequence().advance(0.0)



class FingerEstimate(unittest.TestCase):
    def test_withdraw_direction_is_pure_minus_x_in_the_rack_frame(self):
        np.testing.assert_allclose(RP.WITHDRAW_DIR, [-1.0, 0.0, 0.0])

    def test_estimate_is_the_pd_term_plus_feedforward(self):
        tau = RP.finger_torque_estimate(q_cmd=0.2, q=0.1, qd_cmd=0.0, qd=0.0, kp=5.0, kd=0.5, ff=0.1)
        self.assertAlmostEqual(float(tau), 5.0 * 0.1 + 0.1)
        tau2 = RP.finger_torque_estimate(q_cmd=0.0, q=0.0, qd_cmd=1.0, qd=0.0, kp=5.0, kd=0.5, ff=0.0)
        self.assertAlmostEqual(float(tau2), 0.5)


class RackDirection(unittest.TestCase):
    def test_a_yawed_rack_turns_the_withdrawal_direction(self):
        from scipy.spatial.transform import Rotation as R
        yaw = np.radians(15.0)
        Rz = R.from_euler('z', yaw).as_matrix()
        d = RP.withdraw_direction_world(Rz)
        np.testing.assert_allclose(d, Rz @ np.array([-1.0, 0.0, 0.0]), atol=1e-12)
        self.assertAlmostEqual(float(np.linalg.norm(d)), 1.0)


if __name__ == '__main__':
    unittest.main()
