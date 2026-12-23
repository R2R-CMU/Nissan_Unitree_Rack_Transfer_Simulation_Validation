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


def _q(yaw, pitch, roll):
    """Quaternion (w, x, y, z) of the intrinsic ZYX Euler angles (deg), the repo's IMU convention."""
    from scipy.spatial.transform import Rotation as R
    x, y, z, w = R.from_euler('ZYX', [yaw, pitch, roll], degrees=True).as_quat()
    return (float(w), float(x), float(y), float(z))


class TargetRel(unittest.TestCase):
    """target_rel takes and returns quaternions (w, x, y, z). The attitude output is checked against an explicit
    rotation-matrix product, with yaw and roll together (15 and 5 deg), not against Euler differences."""

    def _pose(self, x, y, h, yaw, pitch, roll):
        return dict(x=x, y=y, height=h, q=_q(yaw, pitch, roll))

    def test_zero_heading_is_the_plain_difference(self):
        ins = self._pose(-0.48, -0.10, 0.76, 0.0, 0.0, 0.0)
        meas = self._pose(-0.46, -0.07, 0.76, 0.0, 0.0, 0.0)
        dx, dy, dz, qw, qx, qy, qz = P.target_rel(ins, meas, 0.0)
        self.assertAlmostEqual(dx, -0.02)
        self.assertAlmostEqual(dy, -0.03)
        self.assertAlmostEqual(dz, 0.0)
        self.assertAlmostEqual(abs(qw), 1.0, places=9)                 # no attitude change: identity

    def test_yaw_15_and_roll_5_together_match_the_matrix_product(self):
        from scipy.spatial.transform import Rotation as R
        ins = self._pose(-0.48, -0.10, 0.76, 15.0, 0.0, 5.0)           # insertion attitude
        meas = self._pose(-0.48, -0.10, 0.76, 0.0, 0.0, 0.0)           # measured attitude: level
        out = P.target_rel(ins, meas, 0.0)
        q_rel = np.array(out[3:])
        # the matrix product: R_rel = R_meas^T R_ins
        m_ins = R.from_euler('ZYX', [15.0, 0.0, 5.0], degrees=True).as_matrix()
        m_mea = R.from_euler('ZYX', [0.0, 0.0, 0.0], degrees=True).as_matrix()
        m_rel = m_mea.T @ m_ins
        q_expect = R.from_matrix(m_rel).as_quat()                       # (x, y, z, w)
        q_expect = np.array([q_expect[3], q_expect[0], q_expect[1], q_expect[2]])
        self.assertLess(1.0 - abs(float(np.dot(q_rel, q_expect))), 1e-12)
        # and it reproduces the target: R_meas * R_rel == R_ins
        rot_rel = R.from_quat([q_rel[1], q_rel[2], q_rel[3], q_rel[0]])
        r_back = R.from_euler('ZYX', [0.0, 0.0, 0.0], degrees=True) * rot_rel
        self.assertLess(float(np.degrees((r_back * R.from_euler('ZYX', [15.0, 0.0, 5.0], degrees=True).inv()).magnitude())), 1e-6)

    def test_heading_rotates_the_planar_part_only(self):
        ins = self._pose(-0.48, -0.10, 0.76, 0.0, 0.0, 0.0)
        meas = self._pose(-0.46, -0.07, 0.70, 0.0, 0.0, 0.0)
        dx, dy, dz, _, _, _, _ = P.target_rel(ins, meas, np.pi / 2)
        self.assertAlmostEqual(dx, -0.03)     # the planar difference (-0.02, -0.03) rotated by -90 deg
        self.assertAlmostEqual(dy, 0.02)
        self.assertAlmostEqual(dz, 0.06)

    def test_bad_input_is_refused(self):
        ins = self._pose(-0.48, -0.10, 0.76, 0.0, 0.0, 0.0)
        with self.assertRaises(ValueError):
            P.target_rel(dict(ins, x=float('nan')), ins, 0.0)
        with self.assertRaises(ValueError):
            P.target_rel(ins, dict(ins, height=None), 0.0)
        with self.assertRaises(ValueError):
            P.target_rel(ins, dict(ins, q=(2.0, 0.0, 0.0, 0.0)), 0.0)     # not a unit quaternion
        with self.assertRaises(ValueError):
            P.target_rel(ins, dict(ins, q=(1.0, 0.0, 0.0)), 0.0)           # not four values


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

    def test_chain_with_the_shipped_map_refuses_the_dock(self):
        m = self.run_post(D0B_S9001, 28.1, hook=_Hook(), docked_hold=True)
        self.assertEqual(m.stage, 'failed')
        self.assertIn('refused in a normal run', m.fail_reason)

    def test_chain_docked_holds_standing_and_does_not_finish(self):
        import trimstack.post_leg as P
        box = dict(status='measured', sha256='test', cells=[dict(x_min_m=-0.6, x_max_m=-0.2, y_min_m=-0.5, y_max_m=0.1,
                                                                 yaw_min_deg=-30.0, yaw_max_deg=30.0)])
        with mock.patch.object(P, 'load_box', lambda *a, **k: box):
            m = self.run_post(D0B_S9001, 28.1, hook=_Hook(), docked_hold=True)
        self.assertEqual(m.stage, 'docked', m.fail_reason)
        self.assertIsNotNone(m.post_result)
        self.assertEqual(m.post_result['side'], 'in')
        self.assertFalse(any(r.get('kind') == 'done' for r in m.results))


class Run1Replay(unittest.TestCase):
    """Run 1 replay with the policy's own IMU attitude: the nominal dock posture (motion.dock_qpos, as Controller does)
    integrated with the bus gyro by mju_quatIntegrate from t = 0 (no truth, no recorded attitude). The arm starts at the run's
    own request (insert_cont.json balance.request_t: leg_done became true there), min_arm_s = 0 as in run 1, and the foot
    term is the real one (feet_fn on the policy attitude). Take-over must be 27.645 +/- 0.05 s (the recorded take-over)."""

    def test_run1_policy_attitude_take_over_matches_the_recorded_take_over(self):
        import json
        import mujoco as mj
        from trimstack import motion
        if not RUN1 or not os.environ.get('TRIM_ROOT'):
            raise KeyError('set TRIM_RUN1 and TRIM_ROOT')
        log = json.load(open(os.path.join(RUN1, 'insert_cont.json')))
        t_arm = float(log['balance']['request_t'])
        self.assertAlmostEqual(t_arm, 27.36, places=3)
        bus = np.load(os.path.join(RUN1, 'bus.npz'))['sensors']
        q = motion.dock_qpos(os.environ['TRIM_ROOT'], 'S15')[3:7].copy()     # the policy's start attitude (wxyz)
        m = mj.MjModel.from_xml_path(os.path.join(os.environ['TRIM_ROOT'], 'approach.xml'))
        feet = IC.feet_fn(m)
        c = IC.Continuation(None, FakeModel(), np.arange(12), lambda t, j, q: StubBal(), arm_gain=(np.ones(8), np.ones(8)),
                            arm_lim=np.full(8, 1e3), leg_lim=np.full(12, 1e3), feet=feet,
                            log=lambda *a: None, hold_s=0.5, min_arm_s=0.0)
        take = None
        t_prev = 0.0
        for ms in range(0, int((t_arm + 2.0) * 1000)):
            t = ms * 1e-3
            row = bus[ms]
            if ms > 0:
                mj.mju_quatIntegrate(q, row[86:89], t - t_prev)     # the policy's own step
            t_prev = t
            if t < t_arm:
                continue
            out = c.update(t, row[:43], row[43:86], row[86:89], q, True, np.zeros(12))
            if out[0] is not None and take is None:
                take = t
        self.assertIsNotNone(take, 'no take-over within 2 s of the arm')
        self.assertLessEqual(abs(take - 27.645), 0.05, 'take-over %.3f s, recorded 27.645 s' % take)
        print('\nrun1 replay (policy attitude): arm %.3f s, take-over %.3f s (recorded 27.645 s)' % (t_arm, take))


def _integrate(q, w, dt):
    """Quaternion (w, x, y, z) from body rates: the test's attitude stand-in (no IMU in the bus)."""
    wx, wy, wz = w * dt
    dq = np.array([1.0, 0.5 * wx, 0.5 * wy, 0.5 * wz])
    out = np.array([q[0] * dq[0] - q[1] * dq[1] - q[2] * dq[2] - q[3] * dq[3],
                    q[0] * dq[1] + q[1] * dq[0] + q[2] * dq[3] - q[3] * dq[2],
                    q[0] * dq[2] - q[1] * dq[3] + q[2] * dq[0] + q[3] * dq[1],
                    q[0] * dq[3] + q[1] * dq[2] - q[2] * dq[1] + q[3] * dq[0]])
    return out / np.linalg.norm(out)




class DockingBox(unittest.TestCase):
    """The docking box is a list of allowed (x, y, yaw) cells in one hashed table file. A single box is the one-cell case.
    The map status is refused in a normal run and accepted only with TRIM_POST_LEG_BOX_DEV=1."""

    CELL = dict(x_min_m=-0.50, x_max_m=-0.40, y_min_m=-0.20, y_max_m=0.0, yaw_min_deg=-10.0, yaw_max_deg=10.0)

    def _box(self, status='measured', cells=None, **cell):
        c = dict(self.CELL, **cell)
        return dict(status=status, cells=[c] if cells is None else cells, sha256='abc123')

    def test_the_shipped_map_is_refused_in_a_normal_run(self):
        import os
        box = P.load_box()
        self.assertEqual(box['status'], 'map, not verified in simulation')
        self.assertIsNotNone(box['sha256'])
        with mock.patch.dict(os.environ, {}, clear=False):
            os.environ.pop('TRIM_POST_LEG_BOX_DEV', None)
            self.assertIn('refused in a normal run', P.box_refusal(box, -0.5, -0.1, 8.0))

    def test_the_shipped_map_has_no_cells_yet_so_it_refuses_even_in_dev(self):
        import os
        with mock.patch.dict(os.environ, {'TRIM_POST_LEG_BOX_DEV': '1'}):
            self.assertIn('no allowed docking cell', P.box_refusal(P.load_box(), -0.5, -0.1, 8.0))

    def test_map_status_is_accepted_only_with_the_dev_flag(self):
        import os
        box = self._box(status='map, not verified in simulation')
        with mock.patch.dict(os.environ, {}, clear=False):
            os.environ.pop('TRIM_POST_LEG_BOX_DEV', None)
            self.assertIn('refused in a normal run', P.box_refusal(box, -0.45, -0.10, 0.0))
        with mock.patch.dict(os.environ, {'TRIM_POST_LEG_BOX_DEV': '1'}):
            self.assertIsNone(P.box_refusal(box, -0.45, -0.10, 0.0))

    def test_unknown_status_is_refused(self):
        self.assertIn('not measured', P.box_refusal(self._box(status='guess'), -0.45, -0.10, 0.0))

    def test_inside_the_cell_passes_and_outside_names_the_axis(self):
        self.assertIsNone(P.box_refusal(self._box(), -0.45, -0.10, 0.0))
        self.assertIn('yaw 12.00 not in', P.box_refusal(self._box(), -0.45, -0.10, 12.0))
        self.assertIn('x -0.300 not in', P.box_refusal(self._box(), -0.30, -0.10, 0.0))

    def test_a_point_in_any_allowed_cell_passes_the_corner_case(self):
        a = dict(self.CELL, x_min_m=-0.52, x_max_m=-0.50, y_min_m=-0.12, y_max_m=-0.08, yaw_min_deg=8.0, yaw_max_deg=9.0)
        b = dict(self.CELL, x_min_m=-0.52, x_max_m=-0.48, y_min_m=-0.12, y_max_m=-0.08, yaw_min_deg=10.0, yaw_max_deg=16.0)
        box = self._box(cells=[a, b])
        self.assertIsNone(P.box_refusal(box, -0.49, -0.10, 14.0))
        self.assertIn('outside the docking cells', P.box_refusal(box, -0.48, -0.12, 8.0))

    def test_the_drift_margin_shrinks_the_cells_at_the_dock_decision(self):
        box = self._box(x_min_m=-0.50, x_max_m=-0.40)
        # just inside the cell but inside the 5 mm margin: refused at the dock decision, passes the raw cell
        self.assertIsNone(P.box_refusal(box, -0.4005, -0.10, 0.0))
        self.assertIsNotNone(P.box_refusal(P.shrink_box(box), -0.4005, -0.10, 0.0))
        self.assertIsNone(P.box_refusal(P.shrink_box(box), -0.45, -0.10, 0.0))
        self.assertEqual(P.DRIFT_MARGIN_XY_M, 0.005)
        self.assertEqual(P.DRIFT_MARGIN_YAW_DEG, 1.5)

    def test_load_validates_the_file(self):
        import json, tempfile
        bad = dict(status='measured', sha256='x', cells=[dict(self.CELL, x_min_m=-0.3, x_max_m=-0.5)])
        with tempfile.NamedTemporaryFile('w', suffix='.json', delete=False) as f:
            json.dump(bad, f)
        try:
            with self.assertRaises(ValueError):
                P.load_box(f.name)
        finally:
            os.unlink(f.name)

    def test_stage_docks_only_inside_the_cell_and_logs_the_refusal(self):
        import trimstack.test_post_leg as TP
        def run(box):
            st = TP.fresh(hook=TP._Attached(), box=box)
            out = None
            for k in range(5):
                t = 0.1 * k
                out = st.tick(t, fit_ok=True, rng=TP.IN_RNG, lat=TP.IN_LAT, yaw=0.0, frame_id=int(round(t * 1000)),
                              rack_yaw=0.0, **TP.REST)
                if out[0] != 'hold':
                    break
            return st, out
        s, out = run(self._box(x_min_m=-0.30, x_max_m=-0.10))
        self.assertEqual(out[0], 'failed')
        self.assertIn('outside the docking cells', out[1])
        self.assertIn('box_refusal', s.log[-1])
        s2, out2 = run(self._box())
        self.assertEqual(out2[0], 'docked')
        self.assertEqual(s2.log[-1]['box'], 'abc123')


class MeasuredFromSensors(unittest.TestCase):
    """Height sign: run 1's recorded state (tick_truth row 0) has the pelvis at z = 0.784 m with the floor at z = 0, so the
    pelvis height is positive upward from the floor. The IMU attitude is kept; only the yaw is replaced by the rack yaw as
    a rotation about the vertical world axis (error below 0.05 deg against an independent computation)."""

    def test_values_come_from_the_named_sensors(self):
        from trimstack.post_leg import measured_from_sensors
        m = measured_from_sensors(0.46, -0.11, math.radians(6.0), 0.785, [1.0, 0.0, 0.0, 0.0])
        self.assertAlmostEqual(m['x'], -0.46)
        self.assertAlmostEqual(m['y'], -0.11)
        self.assertAlmostEqual(m['height'], 0.785)
        self.assertAlmostEqual(m['yaw'], 6.0, places=9)
        self.assertAlmostEqual(m['roll'], 0.0, places=6)
        self.assertAlmostEqual(m['pitch'], 0.0, places=6)

    def test_roll_and_pitch_come_from_the_imu_quaternion(self):
        from scipy.spatial.transform import Rotation as R
        from trimstack.post_leg import measured_from_sensors
        q = R.from_euler('ZYX', [0.0, 3.0, -4.0], degrees=True).as_quat()      # x, y, z, w
        m = measured_from_sensors(0.46, -0.11, 0.0, 0.785, [q[3], q[0], q[1], q[2]])
        self.assertAlmostEqual(m['roll'], -4.0, places=6)
        self.assertAlmostEqual(m['pitch'], 3.0, places=6)

    def test_five_degree_yaw_offset_matches_the_vertical_axis_rotation_within_0p05_deg(self):
        from scipy.spatial.transform import Rotation as R
        from trimstack.post_leg import measured_from_sensors
        imu = R.from_euler('ZYX', [3.0, 2.0, -6.0], degrees=True)           # the IMU attitude: yaw 3, pitch 2, roll -6 (intrinsic ZYX)
        q = imu.as_quat()
        m = measured_from_sensors(0.46, -0.11, math.radians(8.0), 0.785, [q[3], q[0], q[1], q[2]])   # rack yaw 8: offset 5
        expected = R.from_euler('z', 5.0, degrees=True) * imu                # the independent computation
        got = R.from_euler('ZYX', [m['yaw'], m['pitch'], m['roll']], degrees=True)
        self.assertLess(float(np.degrees((got * expected.inv()).magnitude())), 0.05)
        self.assertAlmostEqual(m['yaw'], 8.0, places=6)

    def test_height_must_be_positive_upward(self):
        from trimstack.post_leg import measured_from_sensors
        with self.assertRaises(ValueError):
            measured_from_sensors(0.46, -0.11, 0.0, -0.785, [1, 0, 0, 0])
        with self.assertRaises(ValueError):
            measured_from_sensors(float('nan'), -0.11, 0.0, 0.785, [1, 0, 0, 0])

    def test_recorded_state_has_the_pelvis_above_the_floor(self):
        """The sign check on a recorded state (run 1 tick_truth row 0, pelvis z 0.784 m, floor at 0)."""
        if not RUN1:
            raise KeyError('set TRIM_RUN1 (the transit-s7-insert-hold-r1 folder of run 1)')
        rows = np.load(os.path.join(RUN1, 'tick_truth.npz'))['rows']
        self.assertGreater(float(rows[0, 3]), 0.5)

    def test_leakage_the_builder_takes_sensor_arguments_only(self):
        """Pins the inputs (no simulator state or truth can reach the function) and scans the module source."""
        import inspect
        import trimstack.post_leg as P
        from trimstack.post_leg import measured_from_sensors
        self.assertEqual(list(inspect.signature(measured_from_sensors).parameters),
                         ['rack_range_m', 'rack_lateral_m', 'rack_yaw_rad', 'pelvis_height_m', 'imu_quat_wxyz'])
        src = inspect.getsource(P.measured_from_sensors) + inspect.getsource(P.box_refusal) + inspect.getsource(P.load_box)
        for word in ('qpos', 'truth', 'data.', 'mjData', 'MjData', 'xquat', 'xpos', 'model.'):
            self.assertNotIn(word, src, 'forbidden name in the sensor-only path: ' + word)



class TestDockingBoxAlias:
    CELL = dict(x_min_m=-0.50, x_max_m=-0.40, y_min_m=-0.20, y_max_m=0.0, yaw_min_deg=-10.0, yaw_max_deg=10.0)


class BoxReview(unittest.TestCase):
    """Review fixes: the box yaw is the rack-tag yaw; cells narrower than the margin are refused; bounds; the nearest cell is
    named; the take-over gate runs on the switch tick; the take-over fit must be newer than the dock decision."""

    CELL = dict(x_min_m=-0.50, x_max_m=-0.40, y_min_m=-0.20, y_max_m=0.0, yaw_min_deg=-10.0, yaw_max_deg=10.0)

    def _stage(self, cells):
        from trimstack.test_post_leg import _Attached
        return P.PostLegStage(hook=_Attached(), box=dict(status='measured', cells=cells, sha256='rev'))

    def _run(self, stage, gyro_yaw, rack_yaw, n=5):
        out = None
        for k in range(n):
            t = 0.1 * k
            out = stage.tick(t, leg_mean=0.0, gyro_mean=0.0, cam_change=0.0, fit_ok=True, rng=0.43, lat=-0.10,
                             yaw=gyro_yaw, frame_id=int(round(t * 1000)), rack_yaw=rack_yaw)
            if out[0] != 'hold':
                return out
        return out

    def test_the_box_yaw_is_the_rack_tag_yaw_not_the_gyro_heading(self):
        ok = self._run(self._stage([dict(self.CELL)]), gyro_yaw=math.radians(12.0), rack_yaw=math.radians(2.0))
        self.assertEqual(ok[0], 'docked', ok)
        bad = self._run(self._stage([dict(self.CELL)]), gyro_yaw=0.0, rack_yaw=math.radians(12.0))
        self.assertEqual(bad[0], 'failed')
        self.assertIn('yaw 12.00', bad[1])

    def test_no_rack_yaw_in_the_fits_refuses_a_box_dock(self):
        out = self._run(self._stage([dict(self.CELL)]), gyro_yaw=0.0, rack_yaw=None)
        self.assertEqual(out[0], 'failed')
        self.assertIn('rack-front yaw', out[1])

    def test_a_cell_narrower_than_the_drift_margin_is_refused(self):
        narrow = dict(self.CELL, yaw_min_deg=8.0, yaw_max_deg=9.0)
        with self.assertRaises(ValueError):
            P.shrink_box(dict(status='measured', cells=[narrow], sha256='x'))

    def test_bounds_are_checked_on_load(self):
        import json, tempfile
        bad = dict(status='measured', sha256='x', cells=[dict(self.CELL, y_min_m=-0.9, y_max_m=0.0)])
        with tempfile.NamedTemporaryFile('w', suffix='.json', delete=False) as f:
            json.dump(bad, f)
        try:
            with self.assertRaises(ValueError):
                P.load_box(f.name)
        finally:
            os.unlink(f.name)

    def test_nearest_miss_names_the_cell_with_fewest_misses(self):
        two_miss = dict(self.CELL, x_min_m=-0.30, x_max_m=-0.20)        # x and yaw miss (2)
        one_miss = dict(self.CELL)                                       # yaw misses only (1)
        msg = P.box_refusal(dict(status='measured', cells=[two_miss, one_miss], sha256='x'), -0.45, -0.10, 20.0)
        self.assertIn('nearest misses: yaw 20.00 not in [-10.00, 10.00]', msg)

    def test_the_take_over_gate_runs_on_the_switch_tick_and_a_refusal_ends_the_continuation(self):
        calls = []

        def gate(t):
            calls.append(t)
            return 'at take-over: refused by the test gate'
        c = IC.Continuation(None, FakeModel(), np.arange(12), lambda t, j, q: StubBal(), arm_gain=(np.ones(8), np.ones(8)),
                            arm_lim=np.full(8, 1e3), leg_lim=np.full(12, 1e3), feet=lambda j, q: np.zeros(3),
                            log=lambda *a: None, hold_s=0.5, min_arm_s=0.0, gate=gate)
        take = None
        for ms in range(0, 1200):
            t = ms * 1e-3
            out = c.update(t, np.zeros(43), np.zeros(43), np.zeros(3), np.array([1.0, 0, 0, 0]), True, np.zeros(12))
            if out[0] is not None:
                take = t
        self.assertIsNone(take)
        self.assertEqual(len(calls), 1)
        self.assertGreaterEqual(calls[0], 0.95 * 0.3 - 1e-9)   # the switch tick: the first quiet tick (window 0.95 x 0.3 s)
        self.assertEqual(c.state, 'done')
        self.assertIn('refused by the test gate', c.reason)

    def test_take_over_fit_must_be_newer_than_the_dock_decision(self):
        class _Log:
            pass
        fake = mock.Mock()
        fake._pl = P.PostLegStage(hook=None, box=dict(status='measured', cells=[dict(TestDockingBoxAlias.CELL)], sha256='h'))
        fake._pl.log = [dict(t_handover=5.0)]
        fake.docked_fit = (5.0, 0.43, -0.10, 0.0)               # same tick as the decision: not newer
        refused = nav.Mission.takeover_refusal(fake, 5.1)
        self.assertIn('no rack fit newer', refused)
        fake.docked_fit = (5.05, 0.43, -0.10, 0.0)
        self.assertIsNone(nav.Mission.takeover_refusal(fake, 5.1))
        self.assertIn('no rack fit newer', nav.Mission.takeover_refusal(fake, 5.4))    # older than 0.2 s



class LaunchBox(unittest.TestCase):
    """The launch rule for the docking box (command-line check and Carry use the same function)."""

    def test_the_shipped_map_is_refused_at_launch_in_a_normal_run(self):
        with mock.patch.dict(os.environ, {}, clear=False):
            os.environ.pop('TRIM_POST_LEG_BOX_DEV', None)
            why = P.box_launch_refusal(P.load_box())
        self.assertIn('launch refused', why)
        self.assertIn('map, not verified in simulation', why)

    def test_a_map_with_no_cells_is_refused_even_in_dev(self):
        with mock.patch.dict(os.environ, {'TRIM_POST_LEG_BOX_DEV': '1'}):
            why = P.box_launch_refusal(P.load_box())
        self.assertIn('no allowed cell', why)

    def test_a_measured_box_with_cells_is_allowed(self):
        box = dict(status='measured', sha256='ok', cells=[dict(x_min_m=-0.5, x_max_m=-0.4, y_min_m=-0.2, y_max_m=0.0,
                                                               yaw_min_deg=-10.0, yaw_max_deg=10.0)])
        self.assertIsNone(P.box_launch_refusal(box))

    def test_the_command_line_check_reads_the_shipped_file(self):
        with mock.patch.dict(os.environ, {}, clear=False):
            os.environ.pop('TRIM_POST_LEG_BOX_DEV', None)
            self.assertIn('launch refused', P.launch_box_check())


class CarryGate(unittest.TestCase):
    """End to end on recorded sensors: a real Carry (construction with the chain flags, the arm model from arm_fk), the
    dock decision from a real PostLegStage (fits at rest), the continuation on run 1's recorded joints, rates and gyro with
    the attitude the policy integrates from t = 0, and the take-over gate on the switch tick. Accepted and refused cases."""

    CELL = dict(x_min_m=-0.50, x_max_m=-0.40, y_min_m=-0.20, y_max_m=0.0, yaw_min_deg=-10.0, yaw_max_deg=10.0)
    ENV = dict(TRIM_INSERT_CONT='hold', TRIM_TRANSIT_TEST='1', TRIM_TRANSIT_NOBACK='1', TRIM_LEFT_FOLD='1',
               TRIM_TRANSIT_POST_LEG='1')

    def _world(self):
        import types
        import mujoco as mj
        from trimstack import arm_fk, motion
        from trimstack import navigation as NAV
        root = os.environ['TRIM_ROOT']
        m = arm_fk.build_arm_model(root)
        nu = m.nu
        pick = types.SimpleNamespace(arm=types.SimpleNamespace(m=m, kp=np.full(nu, 50.0), kd=np.full(nu, 1.0),
                                                               limit=np.full(nu, 100.0)),
                                     root=root, target=np.zeros(nu), ff=np.zeros(nu), candidate=None)
        box = dict(status='measured', sha256='gate-test', cells=[dict(self.CELL)])
        nav = types.SimpleNamespace(docked_hold=True)
        nav.takeover_refusal = lambda t: NAV.Mission.takeover_refusal(nav, t)
        with mock.patch.dict(os.environ, self.ENV), mock.patch.object(P, 'load_box', return_value=box):
            from trimstack import carry as C
            c = C.Carry(nav, pick, np.array([1., 0, 0, 0]), root, 'S15', 0.0, order=dict(source='S15'),
                        hold_joints=np.zeros(43))
        return c, nav, box

    def _decide(self, nav, box, t0):
        """The real dock decision: fits at rest from t0, the stage returns 'docked' with its handover time."""
        from trimstack.test_post_leg import _Attached
        st = P.PostLegStage(hook=_Attached(), box=box)
        st.tick(t0 - 0.2, fit_ok=False, rng=None, lat=None, yaw=None, leg_mean=0.0, gyro_mean=0.0, cam_change=0.0)
        out = None
        for k in range(6):
            t = t0 + 0.1 * k
            out = st.tick(t, fit_ok=True, rng=0.43, lat=-0.10, yaw=0.0, frame_id=int(round(t * 1000)), rack_yaw=0.0,
                          leg_mean=0.0, gyro_mean=0.0, cam_change=0.0)
            if out[0] != 'hold':
                break
        self.assertEqual(out[0], 'docked', out)
        nav._pl = st
        nav.stage = 'docked'
        return out

    def _run_takeover(self, c, nav, fit_rack_yaw_rad, t_fit):
        import mujoco as mj
        from trimstack import motion
        bus = np.load(os.path.join(RUN1, 'bus.npz'))['sensors']
        q = motion.dock_qpos(os.environ['TRIM_ROOT'], 'S15')[3:7].copy()
        t_arm = float(__import__('json').load(open(os.path.join(RUN1, 'insert_cont.json')))['balance']['request_t'])
        t_prev = 0.0
        take = None
        for ms in range(0, int((t_arm + 1.5) * 1000)):
            t = ms * 1e-3
            row = bus[ms]
            if ms > 0:
                mj.mju_quatIntegrate(q, row[86:89], t - t_prev)
            t_prev = t
            if t < t_arm:
                continue
            if t >= t_fit and nav._pl.stage == 'docked':
                nav.docked_fit = (t_fit, 0.43, -0.10, fit_rack_yaw_rad)     # the newest rack fit, read by the gate
            out = c._cont.update(t, row[:43], row[43:86], row[86:89], q, True, np.zeros(12))
            if out[0] is not None and take is None:
                take = t
                break
        return take

    def test_accepted_box_lets_the_take_over_through_on_the_switch_tick(self):
        if not RUN1 or not os.environ.get('TRIM_ROOT'):
            raise KeyError('set TRIM_RUN1 and TRIM_ROOT')
        c, nav, box = self._world()
        self.assertIsNotNone(c._cont.gate)             # the chain sets the gate (not None in a real run)
        self._decide(nav, box, 27.0)
        take = self._run_takeover(c, nav, 0.0, t_fit=27.6)
        self.assertIsNotNone(take, 'no take-over with an accepted box')
        self.assertLessEqual(abs(take - 27.645), 0.05)
        self.assertEqual(c._cont.state, 'cont')

    def test_refused_box_ends_the_continuation_without_a_take_over(self):
        if not RUN1 or not os.environ.get('TRIM_ROOT'):
            raise KeyError('set TRIM_RUN1 and TRIM_ROOT')
        c, nav, box = self._world()
        self._decide(nav, box, 27.0)
        take = self._run_takeover(c, nav, math.radians(12.0), t_fit=27.6)     # rack yaw 12 deg: outside the cell
        self.assertIsNone(take)
        self.assertEqual(c._cont.state, 'done')
        self.assertIn('outside the docking cells', c._cont.reason)


if __name__ == '__main__':
    unittest.main()
