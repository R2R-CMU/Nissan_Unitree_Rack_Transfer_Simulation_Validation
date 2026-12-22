"""ORACLE DIAGNOSTIC, NOT POLICY (NOTES 39bd). Tests for the bench-only --oracle-replan option.

What is checked: (1) the option is refused with every option it must not combine with; (2) the replan hook takes the
in-hand pose from the bench truth (and from nothing else), refuses without a plan base or on a planner refusal, and labels
its record; (3) every output wrapper carries the label, and is the identity with the option off; (4) no module on the engine,
station or policy path can reach the oracle (AST scan and import check). No simulation runs here; the planner and the bench
are stubbed.
"""
import ast
import contextlib
import io
import os
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest import mock

import numpy as np

from . import insert_bench as ib

TRIM_DIR = Path(__file__).resolve().parent
ENGINE_PATH_MODULES = ('engine.py', 'carry.py', 'station.py', 'policy.py', 'runner.py', 'transfer_place.py',
                       'insert_plan.py', 'reestimate.py', 'inhand.py')
ORACLE_NAMES = {'make_oracle_replan', 'oracle_output', 'ORACLE_LABEL', 'oracle_replan'}


def _pose(x=0.3, y=0.09, z=-0.09):
    T = np.eye(4)
    T[:3, 3] = [x, y, z]
    return T


class _FakeArm:
    def __init__(self):
        self.ik_restart = None


class _FakePlanner:
    """Records the plan call. `refuse` makes plan raise the bench's Unreachable."""
    calls = []
    refuse = False
    segments = None

    def __init__(self, root, dest, base, **kw):
        self.arm = _FakeArm()
        self.base = base

    def plan(self, q, T, cand, **kw):
        _FakePlanner.calls.append(dict(q=np.array(q, float), T=np.array(T, float), cand=cand, kw=kw))
        if _FakePlanner.refuse:
            raise ib.Unreachable('retract reversed: stub refusal')
        return list(_FakePlanner.segments)


def _seg(name, n=2):
    return (name, 0.5, np.zeros((n, 43)), np.zeros((n, 43)))


def _bench(T_truth):
    d = SimpleNamespace(time=3.25, qpos=np.zeros(60))
    d.qpos[:50] = np.linspace(0.0, 0.5, 50)
    bench = SimpleNamespace(d=d, order=np.arange(43), reest_prev_cmd=np.zeros(43))
    bench.in_hand = lambda: np.array(T_truth, float)
    return bench


class OracleArgumentRefusals(unittest.TestCase):
    BASE = ['--milestone', '--mode', 'insert', '--stand', 'gate', '--oracle-replan', '--out', 'x', '--label', 'oracle-test']

    def test_refused_combinations(self):
        extra = [
            ['--no-truth-plan'],
            ['--milestone-reestimate'],
            ['--milestone-reestimate', '--milestone-reestimate-fuse', '3'],
            ['--milestone-dense-assoc'],
            ['--err-mm', '1', '0', '0'],
            ['--replan'],
            ['--diag-rigid-base'],
            ['--static-holds'],
            ['--correct'],
            ['--waist-search'],
            ['--staged'],
            ['--push', 'replan'],
        ]
        for e in extra:
            argv = list(self.BASE) + e
            with self.subTest(extra=e):
                err = io.StringIO()
                with contextlib.redirect_stderr(err), self.assertRaises(SystemExit) as cm:
                    ib.main(argv)
                self.assertEqual(cm.exception.code, 2)
                self.assertIn('--oracle-replan', err.getvalue())

    def test_needs_milestone_insert_and_gate(self):
        bad = [
            ['--mode', 'insert', '--stand', 'gate', '--oracle-replan', '--out', 'x'],
            ['--milestone', '--mode', 'push', '--stand', 'gate', '--oracle-replan', '--out', 'x'],
            ['--milestone', '--mode', 'insert', '--stand', 'none', '--oracle-replan', '--out', 'x'],
        ]
        for argv in bad:
            with self.subTest(argv=argv):
                err = io.StringIO()
                with contextlib.redirect_stderr(err), self.assertRaises(SystemExit) as cm:
                    ib.main(argv)
                self.assertEqual(cm.exception.code, 2)
                self.assertIn('--oracle-replan', err.getvalue())

    def test_default_is_off(self):
        import inspect
        src = inspect.getsource(ib.main)
        self.assertIn("ap.add_argument('--oracle-replan', action='store_true'", src)
        self.assertNotIn('oracle_diagnostic', ib.oracle_output({'a': 1}, False))


class OracleLabel(unittest.TestCase):
    def test_dict_and_list_payloads_carry_the_label(self):
        out = ib.oracle_output({'placed': False}, True)
        self.assertEqual(out['oracle_diagnostic'], 'oracle diagnostic, not policy')
        self.assertFalse(out['placed'])
        out_list = ib.oracle_output([1, 2], True)
        self.assertEqual(out_list['oracle_diagnostic'], 'oracle diagnostic, not policy')
        self.assertEqual(out_list['payload'], [1, 2])

    def test_off_path_is_the_identity(self):
        payload = {'a': 1}
        self.assertIs(ib.oracle_output(payload, False), payload)
        lst = [1]
        self.assertIs(ib.oracle_output(lst, False), lst)


class OracleReplanHook(unittest.TestCase):
    def setUp(self):
        _FakePlanner.calls = []
        _FakePlanner.refuse = False
        _FakePlanner.segments = [_seg('raise trim'), _seg('align at mouth'), _seg('insert'), _seg('release')]
        self.T_truth = _pose(0.31, 0.087, -0.082)
        self.cand = {'id': 'part1-test', 'T_part_hand': np.eye(4).tolist()}
        self.q_hold = np.zeros(50)
        self.q_hold[43:50] = 0.2
        self.patch = mock.patch.object(ib, 'InsertPlanner', _FakePlanner)
        self.patch.start()

    def tearDown(self):
        self.patch.stop()

    def test_plans_from_bench_truth_and_labels_the_record(self):
        bench = _bench(self.T_truth)
        ctx = {'plan_base_used': np.array([0.1, 0.0, 0.8, 1, 0, 0, 0])}
        reest = ib.make_oracle_replan('/root', 'D01', self.cand, self.q_hold, ctx)
        pending = [_seg('old')]
        out = reest(bench, pending)
        self.assertEqual(len(_FakePlanner.calls), 1)
        np.testing.assert_allclose(_FakePlanner.calls[0]['T'], self.T_truth)
        self.assertEqual(bench.reest_record['oracle_diagnostic'], 'oracle diagnostic, not policy')
        self.assertEqual(bench.reest_record['action'], 'replanned from the oracle truth')
        self.assertEqual([s[0] for s in out], ['align at mouth', 'insert', 'release'])
        self.assertNotIn('raise trim', [s[0] for s in out])

    def test_no_sensor_or_estimator_is_reached(self):
        bench = _bench(self.T_truth)
        ctx = {'plan_base_used': np.zeros(7)}
        with mock.patch.object(ib, 'estimate_from_sample', side_effect=AssertionError('estimator called')), \
                mock.patch.object(ib, 'WristSensor', side_effect=AssertionError('sensor built')):
            reest = ib.make_oracle_replan('/root', 'D01', self.cand, self.q_hold, ctx)
            reest(bench, [])
        self.assertEqual(len(_FakePlanner.calls), 1)

    def test_refused_plan_returns_pending_and_records_the_reason(self):
        _FakePlanner.refuse = True
        bench = _bench(self.T_truth)
        ctx = {'plan_base_used': np.zeros(7)}
        pending = [_seg('old')]
        reest = ib.make_oracle_replan('/root', 'D01', self.cand, self.q_hold, ctx)
        out = reest(bench, pending)
        self.assertEqual([s[0] for s in out], ['replan refused hold'])      # stop and hold: no stale plan runs
        self.assertTrue(bench.reest_record['stopped'])
        self.assertIn('stop and hold', bench.reest_record['action'])
        self.assertIn('refused', bench.reest_record['refusal_detail'])
        self.assertIn('stub refusal', bench.reest_record['replan_reason'])
        self.assertEqual(bench.reest_record['oracle_diagnostic'], 'oracle diagnostic, not policy')

    def test_no_plan_base_refuses_without_planning(self):
        bench = _bench(self.T_truth)
        reest = ib.make_oracle_replan('/root', 'D01', self.cand, self.q_hold, {})
        pending = [_seg('old')]
        out = reest(bench, pending)
        self.assertEqual([s[0] for s in out], ['replan refused hold'])
        self.assertEqual(_FakePlanner.calls, [])
        self.assertIn('no gate plan base', bench.reest_record['reason'])


class SensorRefusalHolds(unittest.TestCase):
    """NOTES 39be part 3: the sensor replan (make_reestimate) also stops and holds on a refused plan. The sensor, calibration
    and estimator are stubbed; the planner is the fake from this module."""

    def test_sensor_planner_refusal_holds_and_runs_no_insert(self):
        import types
        _FakePlanner.calls = []
        _FakePlanner.refuse = True
        _FakePlanner.segments = [_seg('raise trim'), _seg('align at mouth'), _seg('insert')]
        bench = _bench(_pose())
        class _Sensor:
            def __init__(self, root):
                pass
            def sample(self, d, rng):
                return types.SimpleNamespace(t=1.0), 0.9
        est = {'ok': True, 'reason': 'registered', 'T_wrist_part': _pose(0.3, 0.09, -0.09), 'inliers': 4000,
               'inlier_fraction': 1.0, 'residual_mm': 0.5, 'sigma_t_mm': [1., 1., 1.], 'sigma_r_deg': [0.1, 0.1, 0.1],
               'points': 4000}
        cand = {'id': 'part1-test', 'T_part_hand': np.eye(4).tolist()}
        with mock.patch.object(ib, 'InsertPlanner', _FakePlanner), mock.patch.object(ib, 'WristSensor', _Sensor), mock.patch.object(ib, 'calibration_for', lambda *a: None), \
                mock.patch.object(ib, 'estimate_from_sample', lambda *a, **k: dict(est)), \
                mock.patch.object(ib, 'safe_registration_record', lambda *a, **k: {}):
            reest = ib.make_reestimate('/root', cand, 'D01', np.zeros(50), '/hold', 9312, {'plan_base_used': np.zeros(7)})
            pending = [_seg('insert'), _seg('set-down')]
            bench.reest_prev_cmd = np.zeros(43); bench.reest_prev_ff = np.zeros(43)
            out = reest(bench, pending)
        self.assertEqual([s[0] for s in out], ['replan refused hold'])
        self.assertTrue(bench.reest_record['stopped'])
        self.assertEqual(len(_FakePlanner.calls), 1)


class OracleUnreachableFromEngine(unittest.TestCase):
    def test_no_engine_or_policy_module_names_the_oracle(self):
        for path in sorted(TRIM_DIR.glob('*.py')):
            if path.name.startswith('test_') or path.name == 'insert_bench.py':
                continue
            tree = ast.parse(path.read_text())
            for node in ast.walk(tree):
                names = []
                if isinstance(node, ast.Name):
                    names = [node.id]
                elif isinstance(node, ast.Attribute):
                    names = [node.attr]
                elif isinstance(node, ast.alias):
                    names = [node.name, node.asname or '']
                elif isinstance(node, ast.arg):
                    names = [node.arg]
                for n in names:
                    with self.subTest(file=path.name, name=n):
                        self.assertNotIn(n, ORACLE_NAMES)
                        self.assertFalse('oracle' in n.lower() and 'replan' in n.lower(), n)

    def test_engine_path_modules_do_not_import_the_bench(self):
        for name in ENGINE_PATH_MODULES:
            path = TRIM_DIR / name
            if not path.exists():
                continue
            tree = ast.parse(path.read_text())
            for node in ast.walk(tree):
                mods = []
                if isinstance(node, ast.ImportFrom):
                    mods = [node.module or ''] + [a.name for a in node.names]
                elif isinstance(node, ast.Import):
                    mods = [a.name for a in node.names]
                for m in mods:
                    with self.subTest(file=name, module=m):
                        self.assertNotIn(m.split('.')[-1], ('insert_bench', 'insert_stand'))


class RefusedHoldGrip(unittest.TestCase):
    """NOTES 39be part 3: the grip command stays closed through a refused replan's hold (reviewer finding)."""

    def test_grip_offset_stays_on_during_the_refused_hold(self):
        self.assertEqual(ib.grip_command_weight('replan refused hold', 0.5), 1.0)
        self.assertEqual(ib.grip_command_weight('reestimate hold', 0.5), 1.0)


class PostureAndStoppedGrip(unittest.TestCase):
    """NOTES 39bf: the live replan posture is recorded (evaluation and replay only); the free settle after a refused replan
    keeps the closed grip; the flag-off weights are unchanged."""

    def test_replan_record_carries_the_posture_at_the_replan_instant(self):
        _FakePlanner.calls = []
        _FakePlanner.refuse = False
        _FakePlanner.segments = [_seg('raise trim'), _seg('align at mouth'), _seg('insert')]
        bench = _bench(_pose())
        bench.d.qpos[:50] = np.arange(50, dtype=float) * 0.01
        reest = ib.make_oracle_replan('/root', 'D01', {'id': 'part1-test', 'T_part_hand': np.eye(4).tolist()},
                                      np.zeros(50), {'plan_base_used': np.zeros(7)})
        with mock.patch.object(ib, 'InsertPlanner', _FakePlanner):
            reest(bench, [_seg('old')])
        post = bench.reest_record['posture_evaluation_only']
        self.assertEqual(len(post['qpos_0_49']), 50)
        np.testing.assert_allclose(post['qpos_0_49'], np.round(bench.d.qpos[:50], 6))
        self.assertIn('evaluation', post['labels'])

    def test_free_settle_keeps_the_grip_only_after_a_stop(self):
        self.assertEqual(ib.grip_weight_at('free settle', 0.5, stopped=True), 1.0)
        self.assertEqual(ib.grip_weight_at('free settle', 0.5, stopped=False), 0.0)
        self.assertEqual(ib.grip_weight_at('insert', 0.5, stopped=False), 1.0)
        self.assertAlmostEqual(ib.grip_weight_at('release', 0.1, stopped=True), 1. - 0.1 / ib.GRIP_RELEASE_RAMP_S)   # ramp unchanged

    def test_refusal_marks_the_bench_as_stopped(self):
        _FakePlanner.refuse = True
        _FakePlanner.calls = []
        bench = _bench(_pose())
        reest = ib.make_oracle_replan('/root', 'D01', {'id': 'part1-test', 'T_part_hand': np.eye(4).tolist()},
                                      np.zeros(50), {'plan_base_used': np.zeros(7)})
        with mock.patch.object(ib, 'InsertPlanner', _FakePlanner):
            reest(bench, [_seg('old')])
        self.assertTrue(bench.replan_stopped)


if __name__ == '__main__':
    unittest.main()
