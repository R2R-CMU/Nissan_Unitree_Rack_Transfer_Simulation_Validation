"""Chain tests (TRIM_INSERT_CONT with TRIM_TRANSIT_POST_LEG): take-over armed on the post-leg 'docked' result, minimum
0.3 s after it, the part monitor through the continuation, the one range constant, and the recorded run 1 replay.
Recorded data: TRIM_D0B_S9001 (post-leg executor, see test_sideways_block) and TRIM_RUN1 (the run 1 folder
transit-s7-insert-hold-r1). The run 1 replay uses identity attitude (the bus has no IMU attitude): it tests the
arming, the minimum time and the quiet rule on recorded joints, rates and gyro, not the foot-drift term.
Run: the launch environment of the transfer-chain worktree (see the joint-branch report)."""
import math
import os
import unittest
import numpy as np
from unittest import mock

from trimstack import insert_cont as IC
from trimstack import post_leg as P
from trimstack import navigation as nav
from trimstack.test_insert_cont import FakeModel, StubBal
import trimstack.test_sideways_block as SB
from trimstack.test_sideways_block import D0B_S9001, _Hook

RUN1 = os.environ.get('TRIM_RUN1')


class RangeConstants(unittest.TestCase):
    def test_one_constant_pair_drives_the_table_and_the_regain_target(self):
        self.assertEqual((P.RANGE_LIMIT_MIN_M, P.RANGE_LIMIT_MAX_M), (0.36, 0.52))
        self.assertEqual(P.RANGE_TARGET_M, 0.45)
        self.assertAlmostEqual(nav.CONT_REGAIN_TO, P.RANGE_TARGET_M)
        self.assertEqual((P.REACH['range_min_m'], P.REACH['range_max_m']), (P.RANGE_LIMIT_MIN_M, P.RANGE_LIMIT_MAX_M))

    def test_a_table_with_other_limits_is_refused(self):
        import json, tempfile
        with open(P.REACH_PATH) as f:
            d = json.load(f)
        d['range_max_m'] = 0.50
        with tempfile.NamedTemporaryFile('w', suffix='.json', delete=False) as f:
            json.dump(d, f)
        try:
            with self.assertRaises(ValueError):
                P.load_reach(f.name)
        finally:
            os.unlink(f.name)


class TargetRel(unittest.TestCase):
    INS = dict(x=-0.48, y=-0.10, height=0.76, roll=-6.0, pitch=0.0, yaw=0.0)

    def test_zero_heading_is_the_plain_difference(self):
        meas = dict(x=-0.46, y=-0.07, height=0.76, roll=-5.0, pitch=0.0, yaw=1.0)
        dx, dy, dz, dr, dp, dyaw = P.target_rel(self.INS, meas, 0.0)
        self.assertAlmostEqual(dx, -0.02)
        self.assertAlmostEqual(dy, -0.03)
        self.assertAlmostEqual(dz, 0.0)
        self.assertAlmostEqual(dr, np.radians(-1.0), delta=1e-4)   # small angles: the relative rotation is the difference
        self.assertAlmostEqual(dyaw, np.radians(-1.0), delta=1e-4)

    def test_attitude_is_the_relative_rotation_not_the_euler_difference(self):
        # large yaw with roll: the Euler difference and the relative rotation differ; the relative one must reproduce the target
        from scipy.spatial.transform import Rotation as R
        ins = dict(self.INS, roll=-6.0, pitch=0.0, yaw=0.0)
        meas = dict(x=-0.48, y=-0.10, height=0.76, roll=10.0, pitch=0.0, yaw=16.0)
        _, _, _, dr, dp, dyaw = P.target_rel(ins, meas, 0.0)
        r_meas = R.from_euler('zyx', [16.0, 0.0, 10.0], degrees=True)
        r_new = r_meas * R.from_euler('zyx', [dyaw, dp, dr])
        r_ins = R.from_euler('zyx', [0.0, 0.0, -6.0], degrees=True)
        self.assertLess(float(np.degrees((r_new * r_ins.inv()).magnitude())), 1e-6)

    def test_heading_rotates_the_planar_part_only(self):
        meas = dict(x=-0.46, y=-0.07, height=0.70, roll=-6.0, pitch=0.0, yaw=0.0)
        dx, dy, dz, _, _, _ = P.target_rel(self.INS, meas, np.pi / 2)
        self.assertAlmostEqual(dx, -0.03)     # the planar difference (-0.02, -0.03) rotated by -90 deg
        self.assertAlmostEqual(dy, 0.02)
        self.assertAlmostEqual(dz, 0.06)

    def test_missing_or_non_finite_input_is_refused(self):
        bad = dict(self.INS, x=float('nan'))
        with self.assertRaises(ValueError):
            P.target_rel(bad, self.INS, 0.0)
        with self.assertRaises(ValueError):
            P.target_rel(self.INS, dict(self.INS, height=None), 0.0)


class MinimumArm(unittest.TestCase):
    def _cont(self, min_arm_s):
        return IC.Continuation(None, FakeModel(), np.arange(12), lambda t, j, q: StubBal(), arm_gain=(np.ones(8), np.ones(8)),
                               arm_lim=np.full(8, 1e3), leg_lim=np.full(12, 1e3), feet=lambda j, q: np.zeros(3),
                               log=lambda *a: None, hold_s=0.5, min_arm_s=min_arm_s)

    def _first_take_over(self, min_arm_s):
        c = self._cont(min_arm_s)
        q = np.array([1., 0, 0, 0]); j = np.zeros(43); r = np.zeros(43); g = np.zeros(3)
        for k in range(1000):                              # 1 ms ticks
            if c.update(0.001 * k, j, r, g, q, True, np.zeros(12))[0] is not None:
                return round(0.001 * k, 3)
        return None

    def test_no_take_over_before_the_minimum_after_the_arm(self):
        first = self._first_take_over(0.3)
        self.assertIsNotNone(first, 'take-over never happened')
        self.assertGreaterEqual(first, 0.3 - 1e-9)

    def test_run_one_default_takes_over_from_the_quiet_window_alone(self):
        first = self._first_take_over(0.0)
        self.assertIsNotNone(first)
        self.assertLess(first, 0.3)                        # the quiet window alone (about 0.285 s) decides in run 1


class DockedHold(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.model = SB._model()

    def run_post(self, *a, **k):
        return SB.PostLegExecutor.run_post(self, *a, **k)

    def test_chain_with_the_shipped_box_refuses_the_dock(self):
        m = self.run_post(D0B_S9001, 28.1, hook=_Hook(), docked_hold=True)
        self.assertEqual(m.stage, 'failed')
        self.assertIn('not measured', m.fail_reason)

    def test_chain_docked_holds_standing_and_does_not_finish(self):
        import trimstack.post_leg as P
        box = dict(status='measured', x_min_m=-0.6, x_max_m=-0.2, y_min_m=-0.5, y_max_m=0.1, yaw_min_deg=-30.0,
                   yaw_max_deg=30.0, sha256='test')
        with mock.patch.object(P, 'load_box', lambda *a, **k: box):
            m = self.run_post(D0B_S9001, 28.1, hook=_Hook(), docked_hold=True)
        self.assertEqual(m.stage, 'docked', m.fail_reason)
        self.assertIsNotNone(m.post_result)
        self.assertEqual(m.post_result['side'], 'in')
        self.assertFalse(any(r.get('kind') == 'done' for r in m.results))


class Run1Replay(unittest.TestCase):
    """Run 1 recorded joints, rates and gyro, with the attitude integrated from identity by the gyro and the foot term
    stubbed to zero (the bus has no IMU attitude). Arm at 26.9 s (the recorded leg end is about 27.36 s, not used).
    Tests the arming, the minimum and the quiet rule on recorded data, not the foot-drift term."""

    def test_run1_recorded_sensors_arm_and_take_over_after_the_minimum(self):
        if not RUN1:
            raise KeyError('set TRIM_RUN1 (the transit-s7-insert-hold-r1 folder of run 1)')
        bus = np.load(os.path.join(RUN1, 'bus.npz'))['sensors']
        t_arm = 26.9                                   # arm at the recorded end of the last motion (before the take-over)
        c = IC.Continuation(None, FakeModel(), np.arange(12), lambda t, j, q: StubBal(), arm_gain=(np.ones(8), np.ones(8)),
                            arm_lim=np.full(8, 1e3), leg_lim=np.full(12, 1e3), feet=lambda j, q: np.zeros(3),
                            log=lambda *a: None, hold_s=0.5, min_arm_s=0.3)
        quat = np.array([1., 0, 0, 0])
        take = None
        for ms in range(int(t_arm * 1000), int(t_arm * 1000) + 4000):
            t = ms * 1e-3
            row = bus[ms]
            gyro = row[86:89]
            quat = _integrate(quat, gyro, 1e-3)
            out = c.update(t, row[:43], row[43:86], gyro, quat, True, np.zeros(12))
            if out[0] is not None and take is None:
                take = t
        self.assertIsNotNone(take, 'no take-over within 4 s of the arm')
        self.assertGreaterEqual(take - t_arm, 0.3)
        self.assertLessEqual(take - t_arm, IC.DEADLINE_S)
        print('\nrun1 replay: arm %.3f s, take-over %.3f s (recorded take-over 27.645 s)' % (t_arm, take))


def _integrate(q, w, dt):
    """Quaternion (w, x, y, z) from body rates: the test's attitude stand-in (no IMU in the bus)."""
    wx, wy, wz = w * dt
    dq = np.array([1.0, 0.5 * wx, 0.5 * wy, 0.5 * wz])
    out = np.array([q[0] * dq[0] - q[1] * dq[1] - q[2] * dq[2] - q[3] * dq[3],
                    q[0] * dq[1] + q[1] * dq[0] + q[2] * dq[3] - q[3] * dq[2],
                    q[0] * dq[2] - q[1] * dq[3] + q[2] * dq[0] + q[3] * dq[1],
                    q[0] * dq[3] + q[1] * dq[2] - q[2] * dq[1] + q[3] * dq[0]])
    return out / np.linalg.norm(out)


if __name__ == '__main__':
    unittest.main()


class DockingBox(unittest.TestCase):
    """The docking box is one hashed table file; x, y and yaw are checked together; refusals name the reason."""

    def _box(self, **over):
        b = dict(status='measured', x_min_m=-0.50, x_max_m=-0.40, y_min_m=-0.20, y_max_m=0.0, yaw_min_deg=-10.0,
                 yaw_max_deg=10.0, sha256='abc123')
        b.update(over)
        return b

    def test_the_shipped_box_is_not_measured_and_refuses(self):
        box = P.load_box()
        self.assertEqual(box['status'], 'not measured')
        self.assertIsNotNone(box['sha256'])
        self.assertIn('not measured', P.box_refusal(box, -0.45, -0.1, 0.0))

    def test_inside_the_box_passes_and_outside_names_the_axis(self):
        self.assertIsNone(P.box_refusal(self._box(), -0.45, -0.10, 0.0))
        self.assertIn('outside the docking box: yaw', P.box_refusal(self._box(), -0.45, -0.10, 12.0))
        self.assertIn('outside the docking box: x', P.box_refusal(self._box(), -0.30, -0.10, 0.0))

    def test_stage_docks_only_inside_the_box_and_logs_the_refusal(self):
        import trimstack.test_post_leg as TP
        s = TP.fresh(hook=TP._Attached(), box=self._box(x_min_m=-0.30, x_max_m=-0.10))
        act, why = TP.feed(s, 5, TP.IN_RNG, TP.IN_LAT)
        self.assertEqual(act, 'failed')
        self.assertIn('outside the docking box: x', why)
        self.assertIn('box_refusal', s.log[-1])
        s2 = TP.fresh(hook=TP._Attached(), box=self._box())
        self.assertEqual(TP.feed(s2, 5, TP.IN_RNG, TP.IN_LAT)[0], 'docked')
        self.assertEqual(s2.log[-1]['box'], 'abc123')


class MeasuredFromSensors(unittest.TestCase):
    def test_values_come_from_the_named_sensors(self):
        from trimstack.post_leg import measured_from_sensors
        m = measured_from_sensors(0.46, -0.11, math.radians(6.0), 0.785, [1.0, 0.0, 0.0, 0.0])
        self.assertAlmostEqual(m['x'], -0.46)
        self.assertAlmostEqual(m['y'], -0.11)
        self.assertAlmostEqual(m['height'], 0.785)
        self.assertAlmostEqual(m['yaw'], 6.0)
        self.assertAlmostEqual(m['roll'], 0.0, places=6)
        self.assertAlmostEqual(m['pitch'], 0.0, places=6)

    def test_roll_and_pitch_come_from_the_imu_quaternion(self):
        from scipy.spatial.transform import Rotation as R
        from trimstack.post_leg import measured_from_sensors
        q = R.from_euler('zyx', [0.0, 3.0, -4.0], degrees=True).as_quat()      # x, y, z, w
        m = measured_from_sensors(0.46, -0.11, 0.0, 0.785, [q[3], q[0], q[1], q[2]])
        self.assertAlmostEqual(m['roll'], -4.0, places=6)
        self.assertAlmostEqual(m['pitch'], 3.0, places=6)

    def test_non_finite_input_is_refused(self):
        from trimstack.post_leg import measured_from_sensors
        with self.assertRaises(ValueError):
            measured_from_sensors(float('nan'), -0.11, 0.0, 0.785, [1, 0, 0, 0])

    def test_leakage_the_builder_takes_sensor_arguments_only(self):
        """Pins the inputs (no simulator state or truth can reach the function) and scans the module source."""
        import inspect
        import trimstack.post_leg as P
        from trimstack.post_leg import measured_from_sensors
        self.assertEqual(list(inspect.signature(measured_from_sensors).parameters),
                         ['rack_range_m', 'rack_lateral_m', 'rack_yaw_rad', 'ankle_z_m', 'imu_quat_wxyz'])
        src = inspect.getsource(P.measured_from_sensors) + inspect.getsource(P.box_refusal) + inspect.getsource(P.load_box)
        for word in ('qpos', 'truth', 'data.', 'sim', 'mjData', 'model'):
            self.assertNotIn(word, src, 'forbidden name in the sensor-only path: ' + word)
