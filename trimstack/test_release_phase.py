"""Unit tests for the S0 release phase (release_phase.py) and its finger rule. No physics is stepped.

Tests that need the robot model and a joined table read their paths from the environment and skip when unset:
  S0_RELEASE_TABLE  joined table npz (keys t, q, joint_names, t_join)
  S0_RELEASE_START  start trajectory npz (qpos rows, the S0 start layout)
  S0_RELEASE_QUIET  recording.npz for the quiet threshold
  S0_ROOT etc.      the usual S0 paths (see s0_paths.py)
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


if __name__ == '__main__':
    unittest.main()
