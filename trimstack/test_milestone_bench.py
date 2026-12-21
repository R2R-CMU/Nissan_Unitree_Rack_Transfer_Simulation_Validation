"""Checks for the milestone bench wiring (NOTES 39ae; DEVELOPMENT, default off). Run: python -m unittest trimstack.test_milestone_bench

The pure checks need no simulation or design data. The plan check needs TRIM_ROOT, TRIM_HOLD_RUN, TRIM_CANDIDATE_LIB and the
release flags in the environment (TRIM_PLACE_SUPPORTED_RELEASE, TRIM_RELEASE_SWEPT, TRIM_RELEASE_START_DEPTH,
TRIM_SETDOWN_PRELOAD, TRIM_RETRACT_REVERSED); it is skipped otherwise."""
import os
import unittest

import numpy as np

from trimstack import insert_bench as ib

FLAGS = ('TRIM_PLACE_SUPPORTED_RELEASE', 'TRIM_RELEASE_SWEPT', 'TRIM_RELEASE_START_DEPTH', 'TRIM_SETDOWN_PRELOAD',
         'TRIM_RETRACT_REVERSED')


class GripCommandWeight(unittest.TestCase):
    def test_closed_stages_full_weight(self):
        for name in ('squeeze', 'raise trim', 'align at mouth', 'insert', 'set-down'):
            self.assertEqual(ib.grip_command_weight(name, 0.), 1.)
            self.assertEqual(ib.grip_command_weight(name, 5.), 1.)

    def test_settle_and_free_stages_no_offset(self):
        for name in ('settle', 'retract', 'walk posture', 'open out'):
            self.assertEqual(ib.grip_command_weight(name, 0.), 0.)

    def test_release_ramps_linearly_to_zero(self):
        ramp = ib.GRIP_RELEASE_RAMP_S
        self.assertEqual(ib.grip_command_weight('release', 0.), 1.)
        self.assertAlmostEqual(ib.grip_command_weight('release', ramp / 2), 0.5)
        self.assertEqual(ib.grip_command_weight('release', ramp), 0.)
        self.assertEqual(ib.grip_command_weight('release', 10. * ramp), 0.)

    def test_joint_order_offset_maps_to_named_fingers(self):
        # joint order: thumb 0-2, middle 3-4, index 5-6; motor order of the last 7 actuators: thumb, index, middle
        order = np.arange(43)
        order[36:43] = [36, 37, 38, 41, 42, 39, 40]
        g = np.array([1., 2., 3., 4., 5., 6., 7.])        # joint order
        m = ib.motor_grip_offset(g, order)
        np.testing.assert_allclose(m, [1., 2., 3., 6., 7., 4., 5.])   # index (6,7) lands on motor slots of index
        with self.assertRaises(ValueError):
            ib.motor_grip_offset(g[:6], order)

    def test_offset_is_added_to_fingers_only(self):
        # the composition used in Bench.run: only the last 7 entries (fingers) move, the arm is untouched
        planned = np.arange(43, dtype=float)
        off = np.zeros(7); off[:] = [0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7]
        out = np.array(planned, float, copy=True)
        out[-7:] += ib.grip_command_weight('insert', 0.) * off
        np.testing.assert_allclose(out[:-7], planned[:-7])
        np.testing.assert_allclose(out[-7:], planned[-7:] + off)


class BaseAimEquivalence(unittest.TestCase):
    def test_range_offset_minus_6cm_is_the_dx_plus_6_aim(self):
        # the milestone plan base (band_check._base(0.06, 0, 0)) equals the executed base offset dr = -0.06 (x + 0.06)
        b_aim = ib.base_pose_offset(0., 0., dr_m=-0.06)
        expect = np.asarray(ib.DOCK_BASE, float).copy()
        expect[0] += 0.06
        np.testing.assert_allclose(b_aim[:3], expect[:3], atol=1e-9)
        np.testing.assert_allclose(np.abs(b_aim[3:]), np.abs(expect[3:]), atol=1e-9)


class MilestoneGuards(unittest.TestCase):
    @unittest.skipUnless(all(os.environ.get(k) for k in ('TRIM_ROOT', 'TRIM_HOLD_RUN', 'TRIM_CANDIDATE_LIB')),
                         'needs TRIM_ROOT, TRIM_HOLD_RUN and TRIM_CANDIDATE_LIB')
    def test_milestone_refuses_without_release_flags(self):
        if any(os.environ.get(k) == '1' for k in FLAGS):
            self.skipTest('release flags are set in this environment')
        with self.assertRaises(ValueError) as cm:
            ib.plan_variant(ib.ROOT, 'part1-83-66784-c80', 'D01', [0., 0., 0.], milestone=True, mode='insert')
        self.assertIn('TRIM_PLACE_SUPPORTED_RELEASE', str(cm.exception))


class MilestonePlan(unittest.TestCase):
    @unittest.skipUnless(all(os.environ.get(k) for k in ('TRIM_ROOT', 'TRIM_HOLD_RUN', 'TRIM_CANDIDATE_LIB')) and
                         all(os.environ.get(k) == '1' for k in FLAGS), 'needs the milestone environment (see module doc)')
    def test_milestone_plan_has_seven_segments(self):
        # the same plan as test_insert_plan.ReversedRetract, through the bench wiring
        planner, segs, rep, _grid, q_hold, _T, _slots = ib.plan_variant(
            ib.ROOT, 'part1-83-66784-c80', 'D01', [0., 0., 0.], mode='insert', milestone=True,
            plan_base=ib.base_pose_offset(0., 0., dr_m=-0.06))
        self.assertIsNone(rep.get('failure'))
        self.assertEqual(len(segs), 7)
        off = planner.milestone_grip_off
        self.assertEqual(np.shape(off), (7,))
        self.assertTrue(np.all(np.isfinite(off)))
        self.assertEqual(np.shape(q_hold), (50,))


def _imu(pitch_deg, roll_deg=0.):
    """IMU attitude (wxyz) with zero yaw, from roll and pitch (degrees)."""
    from scipy.spatial.transform import Rotation as R
    x, y, z, w = R.from_euler('ZYX', [0., pitch_deg, roll_deg], degrees=True).as_quat()
    return np.array([w, x, y, z])


class TiltGateRule(unittest.TestCase):
    """NOTES 39ae amendment: --milestone-tilt uses the tilt rule (settled attitude, |pitch| <= TILT_MAX_DEG, |roll| <= 2 deg)."""

    def _run(self, gate, pitch_fn, roll_deg=0.4, seconds=3.0, dt=0.02):
        from trimstack import transfer_place as tp
        out = ('wait', None)
        for k in range(int(seconds / dt) + 1):
            t = k * dt
            out = gate.update(t, _imu(pitch_fn(t), roll_deg))
            if out[0] != 'wait':
                return out, t
        return out, seconds

    def test_static_lean_inside_bound_is_ready(self):
        from trimstack import transfer_place as tp
        g = tp.LevelGate(0.0, tilt=True)
        (status, _), t = self._run(g, lambda t: -3.7)
        self.assertEqual(status, 'ready')
        self.assertGreaterEqual(t, tp.LEVEL_WINDOW_S * 0.9)     # settled over the window first

    def test_pitch_band_rule_refuses_the_same_lean(self):
        from trimstack import transfer_place as tp
        g = tp.LevelGate(0.0, tilt=False)
        (status, _), _ = self._run(g, lambda t: -3.7, seconds=3.0)
        self.assertEqual(status, 'wait')                          # the planner's band is -3..+1 deg

    def test_lean_beyond_bound_or_roll_is_not_ready(self):
        from trimstack import transfer_place as tp
        g = tp.LevelGate(0.0, tilt=True)
        (status, _), _ = self._run(g, lambda t: -9.0, seconds=3.0)
        self.assertEqual(status, 'wait')
        g = tp.LevelGate(0.0, tilt=True)
        (status, _), _ = self._run(g, lambda t: -3.7, roll_deg=3.0, seconds=3.0)
        self.assertEqual(status, 'wait')

    def test_unsettled_attitude_is_not_ready(self):
        from trimstack import transfer_place as tp
        g = tp.LevelGate(0.0, tilt=True)
        (status, _), _ = self._run(g, lambda t: -3.7 + 1.0 * np.sin(2 * np.pi * t), seconds=3.0)
        self.assertEqual(status, 'wait')                          # 2 deg swing > the 0.5 deg stability range

    def test_measured_base_carries_measured_pitch(self):
        from trimstack import transfer_place as tp
        from scipy.spatial.transform import Rotation as R
        base = tp.measured_base_estimate(ib.ROOT, _imu(-3.7, 0.4), np.zeros(43),
                                         0.45, 0.08, 0.0)
        q = np.asarray(base[3:7], float)
        pitch = R.from_quat([q[1], q[2], q[3], q[0]]).as_euler('ZYX', degrees=True)[1]
        self.assertAlmostEqual(pitch, -3.7, places=2)


class CommandedGripEffort(unittest.TestCase):
    """NOTES 39ae amendment 2: Bench.grip_effort against the un-offset planned posture reads about zero at the measured hold,
    while the commanded target (planned plus the grip-command offset) reads the finger PD effort (N m). Pure check."""

    class _Stub:
        pass

    def _bench(self, sensed_motor, kp):
        b, d = self._Stub(), self._Stub()
        d.qpos = np.zeros(50)
        d.qpos[7:50] = sensed_motor          # actuator order; the stub's order is the identity
        b.d = d
        b.order = np.arange(43)
        b.kp = np.full(43, float(kp))
        b.limit = np.full(43, 1e9)
        return b

    def test_offset_reference_reads_pd_effort_not_zero(self):
        kp = 10.
        hold = np.zeros(43)
        offset = np.zeros(43)
        offset[-7:] = [0.02, -0.06, -0.02, 0.03, 0.015, 0.012, 0.006]    # library closure minus measured hold (rad)
        b = self._bench(hold, kp)                             # fingers rest at the measured hold
        self.assertLess(ib.Bench.grip_effort(b, hold), 1e-12)                       # old reference: un-offset target
        # thumb group = first three finger motors (max 0.06 rad), other fingers max 0.03 rad; reading is the smaller group max
        self.assertAlmostEqual(ib.Bench.grip_effort(b, hold + offset), min(kp * 0.06, kp * 0.03), places=9)


class SlowRaiseFlag(unittest.TestCase):
    """NOTES 39ae amendment 3: --milestone-slow-raise is default off and sets the raise trim to MILESTONE_SLOW_RAISE_S."""

    def test_constant_is_the_measured_double_duration(self):
        self.assertEqual(ib.MILESTONE_SLOW_RAISE_S, 3.3)

    def test_flag_needs_milestone_and_excludes_raise_s(self):
        # the argument checks run before any model or sim is built
        with self.assertRaises(SystemExit) as c1:
            ib.main(['--milestone-slow-raise', '--out', '/nonexistent-ae3'])
        self.assertIn('needs --milestone', str(c1.exception))
        with self.assertRaises(SystemExit) as c2:
            ib.main(['--milestone', '--milestone-slow-raise', '--raise-s', '2', '--out', '/nonexistent-ae3'])
        self.assertIn('not both', str(c2.exception))


if __name__ == '__main__':
    unittest.main()
