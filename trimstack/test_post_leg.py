"""Post-leg stage (post_leg.py): pure logic, no simulator. Rest check from closeout; reach from post_leg_reach.json."""
import math
import unittest

from trimstack import post_leg as P

REST = dict(leg_mean=0.0, gyro_mean=0.0, cam_change=0.0)     # below the closeout rest thresholds
MOVING = dict(leg_mean=1.0, gyro_mean=1.0, cam_change=1.0)
IN_RNG, IN_LAT = 0.43, -0.10                                 # inside the preliminary table


def feed(stage, n, rng, lat, yaw=0.0, rest=REST, t0=0.0):
    """Runs n ticks, each with its own camera frame id; returns the first decision (not 'hold'), or the last output."""
    out = None
    for k in range(n):
        out = stage.tick(t0 + 0.1 * k, fit_ok=True, rng=rng, lat=lat, yaw=yaw,
                         frame_id=int(round((t0 + 0.1 * k) * 1000)), **rest)
        if out[0] != 'hold':
            return out
    return out


def fresh(**kw):
    s = P.PostLegStage(**kw)
    s.tick(0.0, fit_ok=False, rng=None, lat=None, yaw=None, **REST)
    return s


class _Attached:
    def take_over(self, tick):
        pass

    def pelvis_target(self, inputs):
        return None

    def release(self, tick):
        pass


class Table(unittest.TestCase):
    def test_table_is_loaded_and_labelled_preliminary(self):
        self.assertIn('PRELIMINARY', P.REACH['label'])
        self.assertEqual((P.REACH['lateral_min_m'], P.REACH['lateral_max_m']), (-0.24, 0.04))
        self.assertEqual((P.REACH['range_min_m'], P.REACH['range_max_m']), (0.36, 0.52))   # limits from the one constant pair (review 2026-12-23); upper limit from the path calculation (9332 0.485, 9314 0.52 pass; 9340 0.55 to 0.57 none)

    def test_reach_side(self):
        self.assertEqual(P.reach_side(IN_RNG, IN_LAT), ('in', True))
        self.assertEqual(P.reach_side(0.60, IN_LAT), ('above', True))
        self.assertEqual(P.reach_side(0.20, IN_LAT), ('below', True))
        self.assertEqual(P.reach_side(IN_RNG, 0.10), ('in', False))


class Correction(unittest.TestCase):
    def test_empty_table_refuses_with_reason(self):
        cmd, why = P.correction_for(0.06)
        self.assertIsNone(cmd)
        self.assertIn('not measured', why)

    def test_limit_is_020_m(self):
        cmd, why = P.correction_for(0.25, table=((0.0, 1.0, 0.3, 1.0),))
        self.assertIsNone(cmd)
        self.assertIn('limit', why)

    def test_sign_follows_the_error(self):
        table = ((0.0, 0.2, 0.3, 1.0),)
        self.assertEqual(P.correction_for(0.1, table)[0], (-0.3, 1.0))
        self.assertEqual(P.correction_for(-0.1, table)[0], (0.3, 1.0))


class Stage(unittest.TestCase):
    def test_settle_needs_rest_then_five_fits(self):
        s = P.PostLegStage()
        self.assertEqual(s.tick(0.0, fit_ok=True, rng=IN_RNG, lat=IN_LAT, yaw=0.0, **MOVING)[0], 'hold')
        self.assertEqual(s.stage, 'settle')
        feed(s, 3, IN_RNG, IN_LAT)
        self.assertEqual(s.stage, 'fit')

    def test_docks_at_handover_time_with_the_pose(self):
        s = fresh(hook=_Attached())
        act, rec = feed(s, 5, IN_RNG, IN_LAT, t0=2.0)
        self.assertEqual(act, 'docked')
        self.assertAlmostEqual(rec['t_handover'], 2.4, places=3)      # 5th fit tick at rest
        self.assertEqual(rec['side'], 'in')

    def test_yaw_over_5_deg_without_hook_fails_with_the_reason(self):
        act, why = feed(fresh(), 5, IN_RNG, IN_LAT, yaw=math.radians(9.0))
        self.assertEqual(act, 'failed')
        self.assertIn('hook is not attached', why)

    def test_yaw_9_deg_docks_with_an_attached_hook(self):
        act, rec = feed(fresh(hook=_Attached()), 5, IN_RNG, IN_LAT, yaw=math.radians(9.0))
        self.assertEqual(act, 'docked')
        self.assertEqual(rec['target_yaw'], 0.0)

    def test_yaw_over_the_preliminary_16_deg_limit_never_docks_even_with_hook(self):
        act, why = feed(fresh(hook=_Attached()), 5, IN_RNG, IN_LAT, yaw=math.radians(16.5))
        self.assertEqual(act, 'failed')
        self.assertIn('hook limit', why)

    def test_yaw_inside_16_deg_docks_with_hook(self):
        act, rec = feed(fresh(hook=_Attached()), 5, IN_RNG, IN_LAT, yaw=math.radians(15.9))
        self.assertEqual(act, 'docked')
        self.assertEqual(rec['target_yaw'], 0.0)

    def test_in_reach_without_hook_is_not_docked(self):
        act, why = feed(fresh(), 5, IN_RNG, IN_LAT, yaw=0.0)
        self.assertEqual(act, 'failed')
        self.assertIn('not docked', why)
        self.assertIn('hook is not attached', why)

    def test_hook_placeholder_is_not_an_attached_controller(self):
        from trimstack import standing_hook as H
        act, why = feed(fresh(hook=H.NotWired()), 5, IN_RNG, IN_LAT, yaw=math.radians(9.0))
        self.assertIn('hook is not attached', why)

    def test_exactly_020_m_is_inside_the_limit(self):
        cmd, why = P.correction_for(0.20, table=((0.0, 0.2, 0.3, 1.0),))
        self.assertIsNotNone(cmd)                              # boundary: accepted by the limit (table row up to 0.20)
        self.assertIsNone(why)

    def test_correction_aims_3_cm_inside_the_edge(self):
        lo, hi = P.REACH['lateral_min_m'], P.REACH['lateral_max_m']
        self.assertAlmostEqual(P.correction_target(hi + 0.10), hi - 0.03)
        self.assertAlmostEqual(P.correction_target(lo - 0.10), lo + 0.03)
        self.assertEqual(P.correction_target(0.0), 0.0)

    def test_feasible_is_the_table_target_inside_and_none_outside(self):
        self.assertIsNotNone(P.feasible(IN_RNG, IN_LAT))
        self.assertIsNone(P.feasible(0.60, IN_LAT))
        self.assertIsNone(P.feasible(IN_RNG, 0.10))

    def test_range_above_table_is_refused_too_far_from_the_rack(self):
        act, why = feed(fresh(), 5, 0.60, IN_LAT)
        self.assertEqual(act, 'failed')
        self.assertIn('too far from the rack', why)

    def test_range_just_above_the_upper_limit_is_refused(self):
        act, why = feed(fresh(), 5, 0.53, IN_LAT)
        self.assertEqual(act, 'failed')
        self.assertIn('too far from the rack', why)

    def test_quiet_with_no_accepted_fit_gives_that_reason(self):
        s = P.PostLegStage()
        act, why = None, None
        for k in range(200):
            act, why = s.tick(0.1 * k, leg_mean=0.0, gyro_mean=0.0, cam_change=None, fit_ok=False, rng=None, lat=None, yaw=None)
            if act == 'failed':
                break
        self.assertIn('no accepted fit', why)

    def test_range_below_table_is_an_overshoot(self):
        act, why = feed(fresh(), 5, 0.20, IN_LAT)
        self.assertEqual(act, 'failed')
        self.assertIn('overshoot', why)

    def test_lateral_outside_window_without_table_fails_with_reason(self):
        act, why = feed(fresh(), 5, IN_RNG, 0.10)        # 0.06 m beyond the table's upper edge
        self.assertEqual(act, 'failed')
        self.assertIn('not measured', why)

    def test_correction_targets_the_nearest_edge_then_second_failure_stops(self):
        s = fresh(table=((0.0, 0.2, 0.3, 1.0),), hook=_Attached())
        act, cmd = feed(s, 5, IN_RNG, 0.10)
        self.assertEqual(act, 'correct')
        self.assertEqual(cmd, (-0.3, 1.0))                 # 0.06 m above the upper edge: move toward smaller y
        s.correction_done()
        act, why = feed(s, 6, IN_RNG, 0.10, t0=10.0)
        self.assertEqual(act, 'failed')
        self.assertIn('after the correction', why)

    def test_correction_without_hook_is_refused(self):
        s = fresh(table=((0.0, 0.2, 0.3, 1.0),))
        act, why = feed(s, 5, IN_RNG, 0.10)
        self.assertEqual(act, 'failed')
        self.assertIn('hook is not attached', why)

    def test_correction_then_in_reach_docks(self):
        s = fresh(table=((0.0, 0.2, 0.3, 1.0),), hook=_Attached())
        self.assertEqual(feed(s, 5, IN_RNG, 0.10)[0], 'correct')
        s.correction_done()
        self.assertEqual(feed(s, 5, IN_RNG, IN_LAT, t0=10.0)[0], 'docked')

    def test_moving_restarts_the_fit_count(self):
        s = fresh()
        feed(s, 4, IN_RNG, IN_LAT)
        s.tick(1.0, fit_ok=True, rng=IN_RNG, lat=IN_LAT, yaw=0.0, **MOVING)
        self.assertEqual(s.fits, [])

    def test_fit_without_frame_id_does_not_count(self):
        s = fresh()
        for k in range(10):
            s.tick(0.1 * k, fit_ok=True, rng=IN_RNG, lat=IN_LAT, yaw=0.0, **REST)
        self.assertEqual(s.fits, [])

    def test_short_fits_at_rest_give_the_count_in_the_reason(self):
        s = fresh()
        for k in range(2):
            s.tick(0.1 * k, fit_ok=True, rng=IN_RNG, lat=IN_LAT, yaw=0.0, frame_id=k, **REST)
        act, why = None, None
        for k in range(2, 200):
            act, why = s.tick(0.1 * k, fit_ok=False, rng=None, lat=None, yaw=None, **REST)
            if act == 'failed':
                break
        self.assertIn('only 2 of 5 accepted fits', why)

    def test_non_finite_fits_are_not_counted(self):
        s = fresh()
        for k in range(10):
            s.tick(0.1 * k, fit_ok=True, rng=float('nan'), lat=IN_LAT, yaw=0.0, **REST)
        self.assertEqual(s.fits, [])

    def test_same_camera_frame_counts_once(self):
        s = fresh()
        for k in range(6):
            s.tick(0.02 * k, fit_ok=True, rng=IN_RNG, lat=IN_LAT, yaw=0.0, frame_id=7, **REST)
        self.assertEqual(len(s.fits), 1)

    def test_rest_that_never_comes_times_out(self):
        s = P.PostLegStage()
        act = None
        for k in range(200):
            act, why = s.tick(0.1 * k, fit_ok=False, rng=None, lat=None, yaw=None, **MOVING)
            if act == 'failed':
                break
        self.assertEqual(act, 'failed')
        self.assertIn('rest not reached', why)


if __name__ == '__main__':
    unittest.main()
