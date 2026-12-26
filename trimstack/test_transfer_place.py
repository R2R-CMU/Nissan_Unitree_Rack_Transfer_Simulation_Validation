"""Tests for the dock -> insert stage (TRIM_TRANSFER_PLACE, development only).

Run: python -m unittest trimstack.test_transfer_place -v
"""
import ast
import pathlib
import unittest

import numpy as np
from scipy.spatial.transform import Rotation

from trimstack import transfer_place as tp

ROOT = pathlib.Path(__file__).resolve().parent
FORBIDDEN = ('truth', 'trajectory', 'evaluation', 'place_eval', 'carry_eval', 'insert_bench', 'part_adr', 'contact',
             'tactile', 'part_s15', 'qpos[part')


def _carry_methods():
    src = (ROOT / 'carry.py').read_text()
    tree = ast.parse(src)
    out = {}
    for node in ast.walk(tree):
        if isinstance(node, ast.ClassDef) and node.name == 'Carry':
            for f in node.body:
                if isinstance(f, ast.FunctionDef) and f.name in ('_rack_heading', '_place_begin', '_place_reason', '_place_law'):
                    out[f.name] = ast.get_source_segment(src, f).lower()
    return out


class TestBaseEstimate(unittest.TestCase):
    def test_position_and_yaw(self):
        base = tp.base_estimate(0.4667, 0.0601, 0.02)
        self.assertAlmostEqual(base[0], -0.4667, places=9)
        self.assertAlmostEqual(base[1], 0.0601, places=9)
        self.assertAlmostEqual(base[2], tp.PLACE_BASE_Z, places=9)
        yaw = Rotation.from_quat([base[4], base[5], base[6], base[3]]).as_euler('ZYX')[0]
        self.assertAlmostEqual(yaw, 0.02, places=9)

    def test_zero_heading_is_identity_quaternion(self):
        base = tp.base_estimate(0.5, 0.0, 0.0)
        np.testing.assert_allclose(base[3:], [1., 0., 0., 0.], atol=1e-12)


class TestAttitude(unittest.TestCase):
    def test_level_quat_has_zero_yaw_and_given_roll_pitch(self):
        q = tp.level_quat(0.03, -0.05)
        yaw, pitch, roll = Rotation.from_quat([q[1], q[2], q[3], q[0]]).as_euler('ZYX')
        self.assertAlmostEqual(yaw, 0., places=12)
        self.assertAlmostEqual(pitch, -0.05, places=9)
        self.assertAlmostEqual(roll, 0.03, places=9)

    def test_imu_roll_pitch_ignores_yaw(self):
        q = Rotation.from_euler('ZYX', [0.7, 0.04, -0.02]).as_quat()
        roll, pitch = tp.imu_roll_pitch([q[3], q[0], q[1], q[2]])
        self.assertAlmostEqual(roll, -0.02, places=9)
        self.assertAlmostEqual(pitch, 0.04, places=9)


class TestSegmentTrack(unittest.TestCase):
    N = 43
    kp = np.full(43, 10.)
    kd = np.full(43, .1)
    limit = np.full(43, 1.4)
    order = np.arange(43)

    def _segs(self, name, n_ticks, angle=0., arm_lag=0.):
        seconds = n_ticks * tp.DT
        angles = np.zeros((4, self.N)); angles[:] = angle
        angles[:, tp.ARM] += arm_lag
        ff = np.zeros((4, self.N))
        return (name, seconds, angles, ff)

    def test_completes_and_reports_names(self):
        tr = tp.SegmentTrack([self._segs('lower', 5), self._segs('release', 5)], self.kp, self.kd, self.limit)
        for _ in range(12):
            tr.step(np.zeros(self.N), np.zeros(self.N), self.order)
        self.assertTrue(tr.done)
        self.assertEqual(tr.names, ['lower', 'release'])
        self.assertIsNone(tr.stall)

    def test_stall_aborts_after_sustained_arm_lag(self):
        # The plan moves the right arm by 0.5 rad over 1 s while the sensed arm stays put: the lag grows past the
        # baseline and sustains, so the detector trips well before the segment ends.
        angles = np.zeros((2, self.N)); angles[1, tp.ARM] = 0.5
        seg = ('insert', 1.0, angles, np.zeros((2, self.N)))
        tr = tp.SegmentTrack([seg], self.kp, self.kd, self.limit, stall_thresh=0.02, stall_ticks=20)
        ticks = 0
        for _ in range(1000):
            tr.step(np.zeros(self.N), np.zeros(self.N), self.order)
            ticks += 1
            if tr.done:
                break
        self.assertTrue(tr.done)
        self.assertIsNotNone(tr.stall)
        self.assertEqual(tr.stall['segment'], 'insert')
        self.assertLess(ticks, 1000)

    def test_no_stall_when_lag_stays_at_baseline(self):
        segs = self._segs('insert', 120, arm_lag=0.1)     # constant lag: it is the baseline, not a stall
        tr = tp.SegmentTrack([segs], self.kp, self.kd, self.limit, stall_thresh=0.02, stall_ticks=20)
        for _ in range(120):
            tr.step(np.zeros(self.N), np.zeros(self.N), self.order)
        self.assertIsNone(tr.stall)

    def test_leg_error_alone_does_not_stall(self):
        segs = self._segs('insert', 120)
        segs[2][:, 0] = 0.5                               # large leg error: legs are not driven by the plan
        tr = tp.SegmentTrack([segs], self.kp, self.kd, self.limit, stall_thresh=0.02, stall_ticks=20)
        for _ in range(120):
            tr.step(np.zeros(self.N), np.zeros(self.N), self.order)
        self.assertIsNone(tr.stall)

    def test_command_is_clipped_to_force_limit(self):
        segs = self._segs('lower', 50, angle=5.)
        tr = tp.SegmentTrack([segs], self.kp, self.kd, self.limit)
        cmd, _ = tr.step(np.zeros(self.N), np.zeros(self.N), self.order)
        self.assertTrue(np.all(np.abs(cmd) <= 1.4 + 1e-12))


class TestLeakGuard(unittest.TestCase):
    def test_placement_methods_read_no_truth_or_evaluator(self):
        methods = _carry_methods()
        self.assertEqual(set(methods), {'_rack_heading', '_place_begin', '_place_reason', '_place_law'})
        for name, src in methods.items():
            for word in FORBIDDEN:
                self.assertNotIn(word, src, name + ' mentions ' + word)

    def test_policy_module_imports_no_evaluator(self):
        tree = ast.parse((ROOT / 'transfer_place.py').read_text())
        mods = set()
        for node in ast.walk(tree):
            if isinstance(node, ast.ImportFrom):
                mods.add(node.module or '')
            elif isinstance(node, ast.Import):
                mods.update(a.name for a in node.names)
        for bad in ('place_eval', 'insert_bench', 'carry_eval', 'engine', 'evaluation'):
            self.assertFalse(any(bad in m for m in mods), 'transfer_place imports ' + bad)

    def test_flag_default_off(self):
        src = (ROOT / 'carry.py').read_text()
        self.assertIn("TRANSFER_PLACE = os.environ.get('TRIM_TRANSFER_PLACE', '0') == '1'", src)




class TestStallBackout(unittest.TestCase):
    N = 50

    def setUp(self):
        self.kp = np.full(self.N, 10.)
        self.kd = np.full(self.N, .1)
        self.limit = np.full(self.N, 5.)
        self.order = np.arange(self.N)

    def _run(self, insert_len_m, ticks=3000):
        # 11 knots: the planned arm ramps 0 -> 1 rad over 1 s; the sensed arm stays at 0, so the lag sustains and trips.
        angles = np.zeros((11, self.N)); angles[:, tp.ARM.start] = np.linspace(0., 1., 11)
        seg = ('insert', 1.0, angles, np.zeros((11, self.N)))
        tr = tp.SegmentTrack([seg], self.kp, self.kd, self.limit, stall_thresh=0.02, stall_ticks=20,
                             insert_len_m=insert_len_m)
        seen = []
        for _ in range(ticks):
            tr.step(np.zeros(self.N), np.zeros(self.N), self.order)
            seen.append(tr.names[-1] if tr.names else None)
            if tr.done:
                break
        return tr, seen

    def test_backout_undoes_planned_distance_then_completes(self):
        tr, seen = self._run(insert_len_m=0.1)
        self.assertTrue(tr.done)
        self.assertIsNotNone(tr.stall)
        self.assertIn('stall_hold', tr.names)
        self.assertIn('backout', tr.names)
        # the stall here comes within the first BACKOUT_M of the insert, so the backout is clamped at the segment start:
        # the reported distance must equal the knots actually undone (10 intervals over 0.1 m in this fixture)
        p0, p1 = tr.stall['backout_knots']
        self.assertAlmostEqual(tr.stall['backout_m'], round((p0 - p1) / 10 * 0.1, 5), places=5)
        self.assertLessEqual(tr.stall['backout_m'], tp.BACKOUT_M + 1e-9)
        # the backout runs back down the ramp: the arm ends below the stall posture
        self.assertLess(tr.stall['backout_knots'][1], tr.stall['backout_knots'][0])

    def test_stall_hold_keeps_the_stall_tick_feedforward(self):
        tr = tp.SegmentTrack([('insert', 1.0, np.zeros((11, self.N)), np.zeros((11, self.N)))], self.kp, self.kd,
                             self.limit, insert_len_m=0.1)
        tr.stall = dict(segment='insert')
        ff_now = np.full(self.N, 0.7)
        tr._backout(3, 0.2, np.zeros(self.N), np.zeros((11, self.N)), np.ones((11, self.N)), 1.0, ff_now)
        self.assertEqual(tr.segments[0][0], 'stall_hold')
        self.assertTrue(np.allclose(tr.segments[0][3], 0.7))

    def test_no_backout_without_planned_length_holds_only(self):
        tr, _ = self._run(insert_len_m=None)
        self.assertTrue(tr.done)
        self.assertIsNotNone(tr.stall)
        self.assertNotIn('backout', tr.names)
        self.assertEqual(tr.stall['backout_m'], 0.0)


class TestPlacementSetupAbort(unittest.TestCase):
    def test_setup_exception_rejects_with_clean_reason(self):
        from trimstack import carry as carry_mod

        class Obs:
            t = 1.0
            depth = np.zeros((4, 4))
            joints = np.zeros(50)

        class Nav:
            dest = type('D', (), dict(range=1.0, y=0.0, imu=None))()
            dest_slot = 'D01'

        class Arm:
            order = np.arange(7)

        c = carry_mod.Carry.__new__(carry_mod.Carry)
        c.inhand_est = dict(ok=True, T_wrist_part=np.eye(4))
        c.nav = Nav()
        c.order = dict(destination='D01', part='part1')
        c.place_wait = 0
        c.place_status = None
        c.events = []
        c.t_hold = 0.0
        c.root = ''
        c.pick = type('P', (), dict(candidate={}, arm=Arm()))()

        def boom(obs, dist):
            raise RuntimeError('synthetic fit failure')
        c._rack_heading = boom
        out = c._place_begin(Obs())
        self.assertIsNone(out)
        self.assertEqual(c.place_status['status'], 'not placed')
        self.assertTrue(c.place_status['reason'].startswith('placement setup: RuntimeError'))

    def test_destination_mismatch_rejects(self):
        from trimstack import carry as carry_mod

        class Obs:
            t = 1.0
            depth = np.zeros((4, 4))
            joints = np.zeros(50)

        c = carry_mod.Carry.__new__(carry_mod.Carry)
        c.inhand_est = dict(ok=True, T_wrist_part=np.eye(4))
        c.nav = type('N', (), dict(dest=type('D', (), dict(range=1.0, y=0.0, imu=None))(), dest_slot='D02'))()
        c.order = dict(destination='D01', part='part1')
        c.place_wait = 0
        c.place_status = None
        c.events = []
        c.t_hold = 0.0
        self.assertIsNone(c._place_begin(Obs()))
        self.assertIn('destination mismatch', c.place_status['reason'])


class TestInsertHeight(unittest.TestCase):
    def test_part1_d01_height_is_measured_value(self):
        # Measured window about 1.120-1.128 m (insert study NOTES); 1.17 placed 0/20 at L1, 1.1232 placed 18/20.
        self.assertEqual(tp.PLACE_ZC_PART1_D01, 1.1232)
        self.assertTrue(1.120 <= tp.PLACE_ZC_PART1_D01 <= 1.128)


if __name__ == '__main__':
    unittest.main()
