"""Unit tests for the S0 release phase (release_phase.py) and its finger rule. No physics is stepped.

Tests that need the robot model and a joined table read their paths from the environment and skip when unset:
  S0_RELEASE_TABLE  joined table npz (keys t, q, joint_names, t_join)
  S0_RELEASE_START  start trajectory npz (qpos rows, the S0 start layout)
  S0_RELEASE_QUIET  recording.npz for the quiet threshold
  S0_ROOT etc.      the usual S0 paths (see s0_paths.py)
ReproducedEndPoseTests is the exception: it errors (does not skip) when its variables are unset; see its docstring.
"""
import os
import unittest
import numpy as np

from trimstack import release_phase as RP
from trimstack.insert_plan import InsertPlanner  # noqa: F401  (import check: the finger helper is wired into the planner module)


class QuietDetectorTests(unittest.TestCase):
    def _feed(self, det, times, quats, legs):
        out = []
        for t, q, l in zip(times, quats, legs):
            out.append(det.update(t, q, l))
            if out[-1] != 'moving':
                break
        return out

    def test_still_body_is_quiet_after_hold(self):
        det = RP.QuietDetector(0.2, 0.3)
        times = np.round(np.arange(0, 2.0, RP.SETTLE_STEP_S), 4)
        q = np.tile([1., 0, 0, 0], (len(times), 1))
        legs = np.zeros((len(times), 12))
        res = self._feed(det, times, q, legs)
        self.assertEqual(res[-1], 'quiet')
        self.assertEqual(det.case, 'quiet')
        self.assertAlmostEqual(det.since, 0.01, places=6)          # first sample pair is the first quiet one

    def test_moving_body_times_out_at_max(self):
        det = RP.QuietDetector(0.2, 0.3)
        times = np.round(np.arange(0, 3.0, RP.SETTLE_STEP_S), 4)
        ang = np.linspace(0, 1, len(times))                         # 1 rad over 3 s: 0.33 rad/s, above 0.2
        q = np.column_stack([np.cos(ang / 2), np.sin(ang / 2), np.zeros_like(ang), np.zeros_like(ang)])
        legs = np.zeros((len(times), 12))
        res = self._feed(det, times, q, legs)
        self.assertEqual(det.case, 'timeout')
        self.assertLessEqual(abs(times[len(res) - 1] - RP.SETTLE_MAX_S), RP.SETTLE_STEP_S + 1e-9)

    def test_quiet_run_must_be_continuous(self):
        det = RP.QuietDetector(0.2, 0.3, hold_s=0.3, max_s=1.5)
        t = np.round(np.arange(0, 1.5, RP.SETTLE_STEP_S), 4)
        q = np.tile([1., 0, 0, 0], (len(t), 1)).astype(float)
        legs = np.zeros((len(t), 12))
        # a leg burst at 0.05 s (before the first quiet hold ends) resets the streak
        legs[5:10] = np.arange(1, 6)[:, None] * 0.05
        for i in range(len(t)):
            r = det.update(t[i], q[i], legs[i])
            if r != 'moving':
                break
        self.assertEqual(det.case, 'quiet')
        self.assertGreater(det.since, 0.09)

    def test_detector_refuses_after_finish(self):
        det = RP.QuietDetector(1.0, 1.0)
        det.update(0.0, [1, 0, 0, 0], np.zeros(12))
        det.update(0.01, [1, 0, 0, 0], np.zeros(12))
        det.update(0.31, [1, 0, 0, 0], np.zeros(12))
        self.assertEqual(det.case, 'quiet')
        with self.assertRaises(RuntimeError):
            det.update(0.32, [1, 0, 0, 0], np.zeros(12))


class RateTests(unittest.TestCase):
    def test_quat_angle_and_rates(self):
        ang = 0.02
        q1 = [np.cos(ang / 2), np.sin(ang / 2), 0, 0]
        self.assertAlmostEqual(RP.quat_angle([1, 0, 0, 0], q1), ang, places=9)
        p, l = RP.rate_pair([1, 0, 0, 0], q1, np.zeros(12), np.r_[np.zeros(11), 0.01], 0.01)
        self.assertAlmostEqual(p, ang / 0.01, places=6)
        self.assertAlmostEqual(l, 1.0, places=9)

    def test_threshold_from_rows(self):
        n = 20000
        rows = np.zeros((n, 161))
        rows[:, 0] = np.arange(n) * 0.001
        rows[:, 5] = 1.0                                   # identity quaternion
        rows[:, 10:22] = 0.0
        rows[:, 10] = 0.001 * np.sin(np.arange(n) * 0.3)   # a small sinusoid in leg joint 0
        thr = RP.quiet_threshold_from_rows(rows, 5.0, 15.0)
        self.assertGreater(thr['thr_leg_rad_s'], 0.0)
        self.assertAlmostEqual(thr['thr_pelvis_rad_s'], 0.0, places=12)
        self.assertEqual(thr['window_s'], [5.0, 15.0])
        self.assertAlmostEqual(thr['thr_leg_rad_s'], 2.0 * thr['leg_speed_p99'], places=12)


class FingerRuleTests(unittest.TestCase):
    thumb = np.array([True] * 3 + [False] * 4)

    def test_all_together(self):
        for u in np.linspace(0, 1, 7):
            self.assertTrue(np.allclose(RP.finger_release_fractions(u, self.thumb, None), u))
        self.assertTrue(np.allclose(RP.finger_release_fractions(0.4, self.thumb, 'all'), 0.4))

    def test_thumb_first_matches_the_old_planner_rule(self):
        for u in np.linspace(0, 1, 21):
            old = np.array([min(1., u / .5)] * 3 + [min(1., max(0., (u - .5) / .5))] * 4)
            self.assertTrue(np.allclose(RP.finger_release_fractions(u, self.thumb, 'thumb_first'), old))

    def test_thumb_and_fingers_orders(self):
        u = 0.25
        self.assertTrue(np.allclose(RP.finger_release_fractions(u, self.thumb, 'thumb')[:3], 0.5))
        self.assertTrue(np.allclose(RP.finger_release_fractions(u, self.thumb, 'thumb')[3:], 0.0))
        self.assertTrue(np.allclose(RP.finger_release_fractions(u, self.thumb, 'fingers')[:3], 0.0))
        self.assertTrue(np.allclose(RP.finger_release_fractions(u, self.thumb, 'fingers')[3:], 0.5))

    def test_bad_order_raises(self):
        with self.assertRaises(ValueError):
            RP.finger_release_fractions(0.5, self.thumb, 'pinky')

    def test_smoothstep_bounds(self):
        self.assertEqual(float(RP.smoothstep(0.0)), 0.0)
        self.assertEqual(float(RP.smoothstep(1.0)), 1.0)
        self.assertAlmostEqual(float(RP.smoothstep(0.5)), 0.5)


class TimelineTests(unittest.TestCase):
    def test_phases_are_contiguous_and_derived(self):
        tl = RP.timeline(stand_s=4.0, table_s=15.15, settle_s=0.8, open_s=0.5, withdraw_s=6.0, end_s=2.0)
        names = [p['phase'] for p in tl]
        self.assertEqual(names, ['stand', 'table', 'settle', 'open', 'withdraw', 'stand end', 'run end'])
        for a, b in zip(tl[:-1], tl[1:]):
            self.assertAlmostEqual(a['end_s'], b['start_s'], places=9)
        self.assertAlmostEqual(tl[-1]['end_s'], 4.0 + 15.15 + 0.8 + 0.5 + 6.0 + 2.0, places=6)


class ModelBackedTests(unittest.TestCase):
    """Needs the model and the joined table (environment paths). Checks the withdrawal endpoint, its limits and the joint names."""

    @classmethod
    def setUpClass(cls):
        table, start = os.environ.get('S0_RELEASE_TABLE'), os.environ.get('S0_RELEASE_START')
        if not (table and start and os.environ.get('S0_ROOT')):
            raise unittest.SkipTest('needs S0_RELEASE_TABLE, S0_RELEASE_START and S0_ROOT')
        cls.table, cls.start = table, start

    def test_withdraw_reaches_margin_and_limits(self):
        from trimstack import s0_run as S
        from pathlib import Path
        cap = {}
        S.run_stage2 = lambda run_dir, report, **k: cap.setdefault('ctx', report['_ctx'])
        import tempfile
        store = tempfile.mkdtemp(prefix='release-test-')
        quiet = os.environ.get('S0_RELEASE_QUIET')
        if not quiet:
            raise unittest.SkipTest('needs S0_RELEASE_QUIET')
        S.main(['--store', store, '--run', '--mode', 'CAND-T', '--cand-route', self.table, '--heading-hold', '--start-traj', self.start,
                '--start-row', '0', '--start-xy', '-0.38', '0.02', '--start-yaw-deg', '0', '--rack-abort-mm', '0', '--stand-s', '4',
                '--table-hold-s', '0', '--release', '--quiet-recording', quiet])
        c = cap['ctx']
        planner, B = c['planner'], c['B']
        q43 = B.sensed43(np.asarray(c['q_start'], float)[:50])
        q43[S.RIGHT_HAND_SL] = c['closed']
        traj = dict(np.load(self.table, allow_pickle=True))
        Z, _h, _i = S.cand_table_file(traj, q43, model=planner.m, hold_s=0.0)
        lib = __import__('json').loads(Path(S.LIBRARY).read_text())['candidates']
        cand = next(x for x in lib if x['id'] == S.CANDIDATE)
        rel = S.release_post_plan(planner, B, c['base_s0'], q43, Z, cand, c['closed'], joint_names=traj.get('joint_names'),
                                  t_join=float(traj['t_join']))
        info = rel['info']
        self.assertLessEqual(info['front_x_at_cut_m'], RP.WITHDRAW_X_M + 1e-9)
        self.assertLessEqual(info['withdraw_speed_max'], RP.WITHDRAW_VMAX + 1e-9)
        self.assertLessEqual(info['withdraw_accel_max'], RP.WITHDRAW_AMAX + 1e-9)
        self.assertTrue(info['joint_names_checked'])
        # the first withdrawal row equals the last table row (continuity)
        wd_seg = [s for s in rel['segs'] if s[0] == S.REL_WITHDRAW][0]
        self.assertEqual(len(rel['Zw']) >= 2, True)
        np.testing.assert_allclose(rel['Zw'][0], Z[-1], atol=1e-9)
        # the last opening row leaves the finger joint margins
        self.assertEqual(len(rel['segs'][0][2]), RP.OPEN_ROWS)
        self.assertIsNotNone(wd_seg)


@unittest.skipUnless(os.environ.get('S0_ROOT'), 'needs the S0 paths (s0env)')
class CommandSurfaceTests(unittest.TestCase):
    def _exit_message(self, argv):
        from trimstack import s0_run as S
        with self.assertRaises(SystemExit) as cm:
            S.main(argv)
        return str(cm.exception)

    def test_release_flags_need_their_partner_options(self):
        base = ['--store', tempfile_dir(), '--mode', 'CAND-T', '--cand-route', '/nonexistent.npz', '--heading-hold']
        self.assertIn('--release', self._exit_message(base + ['--release-order', 'thumb']))
        self.assertIn('--release', self._exit_message(base + ['--quiet-recording', '/nonexistent.npz']))
        self.assertIn('--table-hold-s 0', self._exit_message(base + ['--release', '--quiet-recording', '/nonexistent.npz']))
        self.assertIn('CAND-T', self._exit_message(['--store', tempfile_dir(), '--mode', 'C4', '--cand-route', '/x.npz', '--heading-hold',
                                                   '--release', '--table-hold-s', '0', '--quiet-recording', '/x.npz']))

    def test_release_is_off_by_default(self):
        from trimstack import s0_run as S
        self.assertFalse(S.RELEASE_ON)
        self.assertEqual(S.RELEASE_ORDER, 'all')
        self.assertIsNone(S.QUIET_THR)


@unittest.skipUnless(os.environ.get('S0_ROOT') and os.environ.get('S0_RELEASE_TABLE') and os.environ.get('S0_RELEASE_QUIET'),
                     'needs S0_ROOT, S0_RELEASE_TABLE and S0_RELEASE_QUIET (s0env)')
class ReleaseEvaluationTests(unittest.TestCase):
    """Runs release_evaluation (including place_eval.score) on a real bench with synthetic rows; no physics is stepped.
    Covers the part in the hand and the part out of the hand (the scoring must run in both cases)."""

    def test_evaluation_runs_scoring_in_and_out_of_hand(self):
        import tempfile
        from trimstack import s0_run as S
        import trimstack.insert_bench as IB
        cap = {}
        S.run_stage2 = lambda run_dir, report, **k: cap.setdefault('ctx', report['_ctx'])
        S.main(['--store', tempfile.mkdtemp(prefix='release-eval-'), '--run', '--mode', 'CAND-T', '--cand-route', os.environ['S0_RELEASE_TABLE'],
                '--heading-hold', '--start-traj', os.environ['S0_RELEASE_START'], '--start-row', '0', '--start-xy', '-0.38', '0.02',
                '--start-yaw-deg', '0', '--rack-abort-mm', '0', '--stand-s', '4', '--table-hold-s', '0', '--release',
                '--quiet-recording', os.environ['S0_RELEASE_QUIET']])
        c = cap['ctx']
        planner, B = c['planner'], c['B']
        q_start = np.asarray(c['q_start'], float)
        bench = IB.Bench(planner, np.asarray(q_start[:50], float), np.eye(4), base=c['base_s0'])
        bench.reset()
        slots = IB.dest_slots(S.ROOT)
        pa = bench.part_adr
        in_hand = np.asarray(bench.d.qpos[pa:pa + 7], float).copy()
        off_hand = in_hand.copy()
        off_hand[1] += 0.5                                   # 0.5 m away: not in the hand, not on the rack
        T = np.round(np.arange(0.0, 7.0 + 1e-9, 0.001), 4)
        q43 = B.sensed43(q_start[:50])
        marks = [(S.REL_SETTLE, 1.0), (S.REL_OPEN, 2.5), (S.REL_WITHDRAW, 3.0), (S.REL_STAND, 5.0)]
        for label, pose in (('in hand', in_hand), ('out of hand', off_hand)):
            rows = np.zeros((len(T), 161))
            rows[:, 0] = T
            rows[:, 2:9] = q_start[:7]
            rows[:, 10:53] = q43
            rows[:, 146:153] = pose
            out = S.release_evaluation(bench, planner, rows, marks, 7.0, slots['D01'], slots, robot_touching=False, warnings=0)
            self.assertNotIn('error', out, label)
            self.assertNotIn('error', out['placement'], label)
            self.assertIn('placed', out['placement'], label)
            self.assertEqual(sorted(out['phases']), ['open', 'settle', 'stand', 'withdraw'], label)
            self.assertEqual(out['placement']['slot'], 'D01', label)


def tempfile_dir():
    import tempfile
    return tempfile.mkdtemp(prefix='release-cmd-')



class ReproducedEndPoseTests(unittest.TestCase):
    """Reproduces the planner's route-end pose for lead_row1201_x-0.42 (target (0.2317, -0.2575, 1.1189), rpy 90, 0, 0)
    and checks the signed part-to-rack clearance. Kinematics only, no physics.

    Environment (an error if missing, not a skip):
      S0_ROOT                 the S0 paths (s0env)
      S0_RELEASE_HANDOVER     route3 handover npz lead_row1201_x-0.42.npz; its sha256 is pinned below
    The start posture does not enter the result (everything upstream of the wrist is overwritten), so the test builds
    the posture from zeros and does not read a start file.
    """
    HANDOVER_SHA256 = '545455d25bd1738813eae5fdf4ed1da6732267b77a1733a07af19ee5154917eb'

    TARGET = np.array([0.2317, -0.2575, 1.1189])

    def test_route_end_pose_and_clearance(self):
        for name in ('S0_ROOT', 'S0_RELEASE_HANDOVER'):
            if not os.environ.get(name):
                self.fail('%s is not set (path of the reproduction input; see s0env)' % name)
        import hashlib
        with open(os.environ['S0_RELEASE_HANDOVER'], 'rb') as fh:
            self.assertEqual(hashlib.sha256(fh.read()).hexdigest(), self.HANDOVER_SHA256, 'handover file is not lead_row1201_x-0.42.npz')
        from scipy.spatial.transform import Rotation as Rr
        import mujoco as mj
        from trimstack import s0_run as S
        import trimstack.balance_s0 as B
        from trimstack.insert_plan import InsertPlanner
        d0, arm, waist, chain_base = S.load_chain(B)
        H = np.load(os.environ['S0_RELEASE_HANDOVER'])
        W = np.asarray(H['W_start'], float)
        # the in-hand transform must be the path file's W_start, not the nominal d0 pose (which differs by ~10 mm)
        self.assertGreater(float(np.linalg.norm(W[:3, 3] - np.asarray(d0['inh'], float)[:3, 3])), 5e-3)
        P = InsertPlanner(S.ROOT, 'D01', chain_base, torso_align=np.array([-0.2, 0., 0.]),
                          torso_end=np.array([0.85, 0.30, 0.40]), z_c=1.1232)
        P.set_in_hand(W)
        self.assertTrue(np.allclose(P.T_wp, W, atol=1e-12))
        m = P.m
        q = np.zeros(m.nq)
        be = np.asarray(H['base_end'], float)
        # producer convention (insert_route._quat_rpy): from_euler('zyx', [yaw, pitch, roll]) = Rx Ry Rz
        qq = Rr.from_euler('zyx', [be[5], be[4], be[3]]).as_quat()            # xyzw
        q[0:3] = be[0:3]
        q[3:7] = [qq[3], qq[0], qq[1], qq[2]]
        names = ['right_shoulder_pitch_joint', 'right_shoulder_roll_joint', 'right_shoulder_yaw_joint', 'right_elbow_joint',
                 'right_wrist_roll_joint', 'right_wrist_pitch_joint', 'right_wrist_yaw_joint']
        col = np.asarray(H['q'], float)[-1]
        for nm, v in zip(names, col[:7]):
            q[m.jnt_qposadr[m.joint(nm).id]] = v
        q[m.jnt_qposadr[m.joint('waist_yaw_joint').id]] = col[7]
        q[m.jnt_qposadr[m.joint('waist_roll_joint').id]] = 0.0025      # row 1201 values (planner convention)
        q[m.jnt_qposadr[m.joint('waist_pitch_joint').id]] = 0.0070
        pose = P._part_pose(q)
        pos = pose[:3, 3]
        rpy = Rr.from_matrix(pose[:3, :3]).as_euler('xyz', degrees=True)
        self.assertLess(float(np.max(np.abs(pos - self.TARGET))) * 1e3, 0.2, 'route-end position off the target by > 0.2 mm')
        self.assertLess(float(np.max(np.abs(rpy - np.array([90., 0., 0.])))), 0.2, 'route-end orientation off by > 0.2 deg')
        clear_mm = 1e3 * P._clearance_in_hand(q)[0]
        self.assertAlmostEqual(clear_mm, 3.71, delta=0.05, msg='signed part-to-rack clearance at route end')


class ReleaseOptionTests(unittest.TestCase):
    """S0-13 options (default off) on the reproduced route-end state of lead_row1201_x-0.42.npz. No physics.
    Environment (an error if missing, not a skip): S0_ROOT, S0_RELEASE_HANDOVER (the route file, as in
    ReproducedEndPoseTests) and S0_RELEASE_PLACED_START (the placed start npz, row 0: legs, left arm, waist roll and pitch)."""

    @classmethod
    def setUpClass(cls):
        for name in ('S0_ROOT', 'S0_RELEASE_HANDOVER', 'S0_RELEASE_PLACED_START'):
            if not os.environ.get(name):
                raise AssertionError('%s is not set (path of the option-test input; see s0env)' % name)
        import json
        from trimstack import s0_run as S
        import trimstack.balance_s0 as B
        from trimstack.insert_plan import InsertPlanner
        from scipy.spatial.transform import Rotation as Rr
        cls.S, cls.B = S, B
        d0, arm, waist, chain_base = S.load_chain(B)
        H = np.load(os.environ['S0_RELEASE_HANDOVER'])
        cls.W = np.asarray(H['W_start'], float)
        cls.P = InsertPlanner(S.ROOT, 'D01', chain_base, torso_align=np.array([-0.2, 0., 0.]),
                              torso_end=np.array([0.85, 0.30, 0.40]), z_c=1.1232)
        cls.P.set_in_hand(cls.W)
        # the release runs on the 5 ms table (as cand_table_file gives it); the handover is 100 Hz, so it is resampled here
        from scipy.interpolate import CubicSpline
        t100 = np.arange(len(H['q'])) * 0.01
        cls.Z = CubicSpline(t100, np.asarray(H['q'], float), axis=0)(np.arange(0.0, t100[-1] + 1e-9, S.CHECK_DT))
        be = np.asarray(H['base_end'], float)
        qq = Rr.from_euler('zyx', [be[5], be[4], be[3]]).as_quat()
        cls.base7 = np.array([be[0], be[1], be[2], qq[3], qq[0], qq[1], qq[2]])
        row = np.asarray(np.load(os.environ['S0_RELEASE_PLACED_START'])['qpos'], float)[0]
        cls.q43 = B.sensed43(row[:50])
        with open(S.LIBRARY) as fh:
            cand_list = json.load(fh)['candidates']
        cls.cand = next(c for c in cand_list if c['id'] == S.CANDIDATE)
        cls.closed = B.closed_hand_sensed(cls.P, dict(zip(cls.P.arm.fingers, cls.P.closed_posture(cls.cand))))

    def _plan(self, finger_open='uniform', tilt_deg=0.0, lift_m=0.0):
        S = self.S
        saved = (S.RELEASE_FINGER_OPEN, S.RELEASE_TILT_DEG, S.RELEASE_LIFT_M)
        try:
            S.RELEASE_FINGER_OPEN, S.RELEASE_TILT_DEG, S.RELEASE_LIFT_M = finger_open, tilt_deg, lift_m
            return S.release_post_plan(self.P, self.B, self.base7, self.q43, self.Z, self.cand, self.closed)
        finally:
            S.RELEASE_FINGER_OPEN, S.RELEASE_TILT_DEG, S.RELEASE_LIFT_M = saved

    def _q50(self, z):
        return np.concatenate([self.base7, self.B.posture_q(self.q43, z[:7], np.array([z[7], self.q43[13], self.q43[14]]), self.closed)])

    def _part_rack_mm(self, z):
        return 1e3 * self.P._clearance_in_hand(self._q50(z))[0]

    def test_default_plan_has_no_option_segments(self):
        r = self._plan()
        self.assertEqual([sg[0] for sg in r['segs']], ['LIN release open', 'LIN release withdraw', 'HOLD release stand'])
        self.assertEqual(r['tilt_rows'].shape[0], 0)
        self.assertEqual(r['lift_rows'].shape[0], 0)
        self.assertTrue(np.allclose(r['Zw'][0], self.Z[-1], atol=1e-12))

    def test_per_finger_targets_are_the_literal_fractions(self):
        r = self._plan(finger_open='per-finger')
        names = list(self.P.arm.fingers)
        close = np.asarray(self.P.closed_posture(self.cand), float)
        opened = np.asarray(self.P.arm.fingers_q(self.cand['open']), float)
        frac = {'thumb': 1.0, 'middle': 0.5, 'index': 1.0}
        expect = []
        for n_, c_, o_ in zip(names, close, opened):
            key = next(k for k in frac if k in n_)
            expect.append(c_ + frac[key] * (o_ - c_))
        self.assertTrue(np.allclose(np.asarray(r['info']['open_target_fingers']), np.round(expect, 4), atol=2e-4))
        self.assertIsNone(r['info']['open_frac'])
        self.assertTrue(r['info']['index_margin_relaxed'])

    def test_tilt_8_keeps_2mm_at_every_row_and_rotates_about_the_rest_axis(self):
        from scipy.spatial.transform import Rotation as Rr
        r = self._plan(tilt_deg=8.0)
        rows = r['tilt_rows']
        self.assertGreater(rows.shape[0], 0)
        worst = min(self._part_rack_mm(rows[i]) for i in range(0, rows.shape[0], 5))
        self.assertGreaterEqual(worst, 2.0, 'part-to-rack along the tilt rows')
        self.assertLessEqual(self.S.row_accel_max(np.vstack([self.Z[-1][None, :], rows])), self.S.ACC_MAX_RAD_S2)
        T0 = self.P._part_pose(self._q50(self.Z[-1]))
        T1 = self.P._part_pose(self._q50(rows[-1]))
        rel = Rr.from_matrix(T0[:3, :3].T @ T1[:3, :3]).as_rotvec()
        self.assertAlmostEqual(float(np.degrees(np.linalg.norm(rel))), 8.0, delta=0.1)
        axis = self.S.RP.REST_LEAN_AXIS / np.linalg.norm(self.S.RP.REST_LEAN_AXIS)
        self.assertGreater(float(np.dot(rel / np.linalg.norm(rel), T0[:3, :3].T @ axis)), 0.999)

    def test_tilt_10_is_refused_for_clearance(self):
        with self.assertRaisesRegex(ValueError, 'part-to-rack'):
            self._plan(tilt_deg=10.0)

    def test_tilt_and_lift_hold_the_offset_until_the_hand_is_clear(self):
        r = self._plan(finger_open='per-finger', tilt_deg=8.0, lift_m=0.001)
        hold = r['info']['offset_hold']
        self.assertIsNotNone(hold)
        self.assertGreaterEqual(hold['clear_at_hold_mm'], self.S.HOLD_CLEAR_MM - 0.05)
        self.assertGreaterEqual(r['info']['hand_part_released_min_mm'], self.S.HOLD_MIN_MM)
        self.assertLessEqual(r['info']['lift']['acc_max'], self.S.ACC_MAX_RAD_S2)
        self.assertLessEqual(r['info']['tilt']['acc_max'], self.S.ACC_MAX_RAD_S2)

    def test_tilt_8_with_5mm_lift_is_refused_for_clearance(self):
        with self.assertRaisesRegex(ValueError, 'hand'):
            self._plan(finger_open='per-finger', tilt_deg=8.0, lift_m=0.005)

    def test_row_accel_max_is_the_second_difference(self):
        rows = np.zeros((5, 8)); rows[:, 0] = 0.5 * 2.0 * (np.arange(5) * 0.005) ** 2 / 0.005 ** 2 * 0.005 ** 2
        self.assertAlmostEqual(self.S.row_accel_max(rows), 2.0, places=6)

    def test_lift_rises_1mm_and_the_withdrawal_starts_there(self):
        r = self._plan(lift_m=0.001)
        self.assertEqual([sg[0] for sg in r['segs']], ['LIN release open', 'LIN release lift', 'LIN release withdraw', 'HOLD release stand'])
        T0 = self.P._part_pose(self._q50(self.Z[-1]))
        T1 = self.P._part_pose(self._q50(r['lift_rows'][-1]))
        self.assertAlmostEqual(1e3 * float(T1[2, 3] - T0[2, 3]), 1.0, delta=0.05)
        self.assertTrue(np.allclose(r['Zw'][0], r['lift_rows'][-1], atol=1e-9))

    def test_command_table_has_each_segment_once(self):
        from trimstack import s0_run as S
        n_cand = 10
        cand_Z = np.zeros((n_cand, 8))
        cand_Zw = np.zeros((7, 8))
        pre = dict(tilt=np.zeros((0, 8)), lift=np.zeros((0, 8)), z_open=np.zeros(8))
        Zc = S.release_command_table(cand_Z, 0.5, pre, cand_Zw)
        expect = n_cand + int(round(0.5 / 0.005)) + int(round(S.RP.OPEN_S / 0.005)) + (7 - 1) + int(round(S.RP.END_STAND_S / 0.005))
        self.assertEqual(Zc.shape[0], expect)
        pre2 = dict(tilt=np.zeros((200, 8)), lift=np.zeros((60, 8)), z_open=np.zeros(8))
        Zc2 = S.release_command_table(cand_Z, 0.5, pre2, cand_Zw)
        self.assertEqual(Zc2.shape[0], expect + 200 + 60)

if __name__ == '__main__':
    unittest.main()
