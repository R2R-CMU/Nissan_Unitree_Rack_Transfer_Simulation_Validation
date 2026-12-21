"""Tests for the policy-side re-estimate (NOTES 39ae amendment 8). No simulation runs here except the optional
geometry test (skipped unless the hold run and workcell environment are set).

Leakage checks: the estimator entry point takes a policy Sample and policy-side objects only; the hook's planner
receives the estimate, never the simulator's pose; the truth error is written only after the estimate is fixed.
"""
import hashlib
import inspect
import json
import os
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace

import numpy as np
from scipy.spatial.transform import Rotation

from . import insert_bench as ib
from . import reestimate as re_
from .policy import Sample


def _sample(t=1.0, age=0.0):
    return Sample(t=float(t), joints=np.zeros(43), rates=np.zeros(43), gyro=np.zeros(3), accel=np.zeros(3),
                  tactile=None, wrist_depth=np.full((540, 960), 0.5, np.float32), wrist_frame_s=float(t - age))


def _pose(x=0., y=0., z=0., yaw_deg=0.):
    T = np.eye(4)
    T[:3, :3] = Rotation.from_euler('z', yaw_deg, degrees=True).as_matrix()
    T[:3, 3] = [x, y, z]
    return T


class Budget(unittest.TestCase):
    def test_budget_is_the_band_check_term(self):
        # NOTES 2030: in-hand translation 3.40 mm, rotation 1.00 deg
        self.assertEqual(re_.BUDGET_MM, 3.40)
        self.assertEqual(re_.BUDGET_DEG, 1.00)

    def test_error_convention(self):
        e = re_.error_vs_truth(_pose(0.003), _pose(0.))
        self.assertAlmostEqual(e['err_mm'], 3.0, places=3)
        self.assertAlmostEqual(e['err_deg'], 0.0, places=6)
        e = re_.error_vs_truth(_pose(yaw_deg=1.0), _pose())
        self.assertAlmostEqual(e['err_deg'], 1.0, places=3)

    def test_within_budget(self):
        self.assertTrue(re_.within_budget(dict(err_mm=3.3, err_deg=0.9)))
        self.assertFalse(re_.within_budget(dict(err_mm=3.5, err_deg=0.9)))
        self.assertFalse(re_.within_budget(dict(err_mm=1.0, err_deg=1.1)))


class Leakage(unittest.TestCase):
    def test_estimator_entry_point_takes_no_simulator_or_truth(self):
        params = list(inspect.signature(re_.estimate_from_sample).parameters)
        self.assertEqual(params, ['sample', 'vroot', 'prior', 'calibration'])
        src = inspect.getsource(re_.estimate_from_sample)
        import re as _re
        for pat in (r'\bin_hand\(', r'truth', r'MjData', r'\bbench\b', r'qpos', r'\bT_true\b'):
            self.assertIsNone(_re.search(pat, src), pat)

    def test_estimator_receives_sensor_inputs_only(self):
        calls = []

        def fake(root, cam, depth, joints, prior, path, age_s, calibration=None, **kw):
            calls.append(dict(root=root, cam=cam, depth=depth, joints=joints, prior=prior, path=path, age_s=age_s,
                              calibration=calibration, extra=sorted(kw)))
            return dict(ok=True, T_wrist_part=np.eye(4).tolist(), reason=None)

        s = _sample(t=2.0, age=0.05)
        prior = _pose(0.1, 0.2, 0.3)
        cal = dict(X=np.eye(4), cov=np.eye(6))
        old_est, old_cad = re_.estimate_in_hand, re_.cad_path
        try:
            re_.estimate_in_hand = fake
            re_.cad_path = lambda root, slot: 'CAD-PATH'
            out = re_.estimate_from_sample(s, Path('/unused-root'), prior, cal)
        finally:
            re_.estimate_in_hand, re_.cad_path = old_est, old_cad
        self.assertTrue(out['ok'])
        c = calls[0]
        self.assertEqual(c['cam'], 'wrist_cam')
        self.assertIs(c['depth'], s.wrist_depth)
        self.assertIs(c['joints'], s.joints)
        np.testing.assert_array_equal(c['prior'], prior)
        self.assertEqual(c['path'], 'CAD-PATH')
        self.assertAlmostEqual(c['age_s'], 0.05)
        self.assertIs(c['calibration'], cal)
        self.assertEqual(c['extra'], [])

    def test_no_wrist_frame_is_refused_without_estimating(self):
        called = []
        s = Sample(t=1.0, joints=np.zeros(43), rates=np.zeros(43), gyro=np.zeros(3), accel=np.zeros(3))
        old = re_.estimate_in_hand
        try:
            re_.estimate_in_hand = lambda *a, **k: called.append(1)
            out = re_.estimate_from_sample(s, Path('/unused-root'), _pose(), None)
        finally:
            re_.estimate_in_hand = old
        self.assertFalse(out['ok'])
        self.assertEqual(called, [])

    def test_stale_wrist_frame_is_rejected(self):
        with self.assertRaises(ValueError):
            re_.estimate_from_sample(_sample(t=1.0, age=0.2), Path('/unused-root'), _pose(), None)

    def test_calibration_must_match_the_wrist_model(self):
        with tempfile.TemporaryDirectory() as td:
            root = Path(td)
            (root / 'approach.xml').write_text('<mujoco/>')
            good = hashlib.sha256((root / 'approach.xml').read_bytes()).hexdigest()
            from .inhand_calibration import SCHEMA
            rec = dict(schema=SCHEMA, procedure='t', attempts_used=1, qa=dict(passed=True),
                       inflation=1.0, X=np.eye(4).tolist(), cov=np.eye(6).tolist(), wrist_approach_sha=good)
            cal = root / 'cal.json'
            cal.write_text(json.dumps(rec))
            self.assertEqual(re_.calibration_for(root, cal)['X'].shape, (4, 4))
            rec['wrist_approach_sha'] = '0' * 64
            cal.write_text(json.dumps(rec))
            with self.assertRaises(ValueError):
                re_.calibration_for(root, cal)


class HookRefusalsAndReplan(unittest.TestCase):
    """The hook with fake sensor, estimator and planner: the planner must receive the estimate, not the truth."""

    def setUp(self):
        self.cand = dict(id='part1-test', T_part_hand=np.eye(4).tolist())
        self.truth = _pose(0.010, 0.0, 0.0)     # the simulator's pose, 10 mm away from the estimate
        self.est = _pose(0.002, 0.0, 0.0)
        self.bench = SimpleNamespace(d=SimpleNamespace(time=1.0, qpos=np.zeros(50)), order=np.arange(43),
                                     in_hand=lambda: self.truth, reest_prev_cmd=np.zeros(43))
        self.pending = [('insert', 0.5, np.zeros((2, 43)), np.zeros((2, 43)))]
        self._saved = dict(WristSensor=ib.WristSensor, calibration_for=ib.calibration_for,
                           estimate_from_sample=ib.estimate_from_sample, InsertPlanner=ib.InsertPlanner)
        ib.WristSensor = lambda vroot: SimpleNamespace(sample=lambda d, rng: (_sample(t=1.0), 1.0))
        ib.calibration_for = lambda vroot, path: dict(X=np.eye(4), cov=np.eye(6))

    def tearDown(self):
        for k, v in self._saved.items():
            setattr(ib, k, v)

    def _hook(self, ctx):
        return ib.make_reestimate(Path('/unused-root'), self.cand, 'D01', np.zeros(50), Path('/unused-hold'), 9312, ctx)

    def test_no_gate_plan_base_refuses(self):
        out = self._hook({})(self.bench, self.pending)
        self.assertIs(out, self.pending)
        self.assertFalse(self.bench.reest_record['ok'])

    def test_estimator_refusal_runs_remaining_segments_and_reads_no_truth(self):
        def no_truth():
            raise AssertionError('truth read on a refused estimate')

        ib.estimate_from_sample = lambda *a, **k: dict(ok=False, T_wrist_part=None, reason='test refusal')
        bench = SimpleNamespace(d=self.bench.d, order=self.bench.order, in_hand=no_truth)
        out = self._hook(dict(plan_base_used=np.zeros(7)))(bench, self.pending)
        self.assertIs(out, self.pending)
        self.assertFalse(bench.reest_record['ok'])
        self.assertIsNone(bench.reest_record['truth_evaluation_only'])

    def test_replan_uses_the_estimate_not_the_truth(self):
        seen = {}

        class FakePlanner:
            def __init__(self, root, dest, base, **kw):
                seen['base'] = np.asarray(base, float)
                self.arm = SimpleNamespace(ik_restart=False)

            def plan(self, q, T, cand, **kw):
                seen['T'] = np.asarray(T, float)
                seen['kw'] = sorted(kw)
                return [('raise trim', 1.65, np.zeros((2, 43)), np.zeros((2, 43))),
                        ('align at mouth', 1.0, np.zeros((2, 43)), np.zeros((2, 43))),
                        ('insert', 0.5, np.zeros((2, 43)), np.zeros((2, 43)))]

        ib.estimate_from_sample = lambda *a, **k: dict(ok=True, T_wrist_part=self.est.tolist(), reason=None)
        ib.InsertPlanner = FakePlanner
        plan_base = np.array([-0.45, 0.07, 0.78, 1.0, 0.0, 0.0, 0.0])
        out = self._hook(dict(plan_base_used=plan_base))(self.bench, self.pending)
        np.testing.assert_allclose(seen['T'], self.est)           # the estimate reaches the planner
        self.assertFalse(np.allclose(seen['T'], self.truth))      # the truth does not
        np.testing.assert_allclose(seen['base'], plan_base)       # the gate's plan base, not the nominal dock base
        self.assertIn('closed_from_hold', seen['kw'])
        self.assertEqual([s[0] for s in out], ['align at mouth', 'insert'])   # amendment 8: the planned raise is dropped
        rec = self.bench.reest_record
        self.assertTrue(rec['ok'])
        self.assertAlmostEqual(rec['truth_evaluation_only']['err_mm'], 8.0, places=3)   # evaluation, after the plan
        self.assertFalse(rec['within_budget'])


class TruthIndependence(unittest.TestCase):
    """Pre-stated check (NOTES amendment 8 section 3a): with the sensor inputs frozen, changing the simulator's
    truth pose and the floating-base truth leaves the planner's inputs bit-identical."""

    def setUp(self):
        self._saved = dict(WristSensor=ib.WristSensor, calibration_for=ib.calibration_for,
                           estimate_from_sample=ib.estimate_from_sample, InsertPlanner=ib.InsertPlanner)
        ib.WristSensor = lambda vroot: SimpleNamespace(sample=lambda d, rng: (_sample(t=1.0), 1.0))
        ib.calibration_for = lambda vroot, path: dict(X=np.eye(4), cov=np.eye(6))
        ib.estimate_from_sample = lambda *a, **k: dict(ok=True, T_wrist_part=_pose(0.002).tolist(), reason=None)
        self.calls = []

        class Rec:
            def __init__(s, root, dest, base, **kw):
                s.arm = SimpleNamespace(ik_restart=False)

            def plan(s, q, T, cand, **kw):
                self.calls.append((np.array(q), np.array(T), sorted(kw)))
                return [('align at mouth', 1.0, np.zeros((2, 43)), np.zeros((2, 43)))]

        ib.InsertPlanner = Rec

    def tearDown(self):
        for k, v in self._saved.items():
            setattr(ib, k, v)

    def _run(self, truth_x, base_z):
        q = np.zeros(50)
        q[:7] = [9.0, 9.0, base_z, 1, 0, 0, 0]       # a floating-base truth that differs between the runs
        bench = SimpleNamespace(d=SimpleNamespace(time=1.0, qpos=q), order=np.arange(43),
                                in_hand=lambda: _pose(truth_x), reest_prev_cmd=np.zeros(43))
        cand = dict(id='part1-test', T_part_hand=np.eye(4).tolist())
        hook = ib.make_reestimate(Path('/unused-root'), cand, 'D01', np.zeros(50), Path('/unused-hold'), 9312,
                                  dict(plan_base_used=np.array([-0.45, 0.07, 0.78, 1, 0, 0, 0.])))
        hook(bench, [])

    def test_planner_inputs_do_not_depend_on_truth_or_base_truth(self):
        self._run(0.010, 0.5)
        self._run(-0.040, 0.9)
        (q1, T1, kw1), (q2, T2, kw2) = self.calls
        np.testing.assert_array_equal(T1, T2)
        np.testing.assert_array_equal(q1, q2)
        self.assertEqual(kw1, kw2)


class Wiring(unittest.TestCase):
    def test_grip_closed_through_the_hold(self):
        self.assertIn('reestimate hold', ib.GRIP_CMD_STAGES)
        self.assertEqual(ib.grip_command_weight('reestimate hold', 0.5), 1.0)

    def test_cli_refusals(self):
        bad = [
            ['--milestone-reestimate', '--out', 'x'],                                        # no milestone, no insert, no gate
            ['--milestone', '--milestone-reestimate', '--stand', 'gate', '--mode', 'insert', '--replan', '--out', 'x'],
            ['--milestone', '--milestone-reestimate', '--stand', 'gate', '--mode', 'insert', '--static-holds', '--out', 'x'],
            ['--milestone', '--milestone-reestimate', '--stand', 'gate', '--mode', 'insert', '--diag-rigid-base', '--out', 'x'],
            ['--milestone', '--milestone-reestimate', '--stand', 'gate', '--mode', 'push', '--out', 'x'],
            ['--milestone', '--milestone-reestimate', '--stand', 'gate', '--mode', 'insert', '--correct', '--out', 'x'],
        ]
        for argv in bad:
            with self.subTest(argv=argv):
                with self.assertRaises(SystemExit) as cm:
                    ib.main(argv)
                self.assertEqual(cm.exception.code, 2)


@unittest.skipUnless(os.environ.get('TRIM_HOLD_RUN') and os.environ.get('TRIM_ROOT') and os.environ.get('TRIM_MODELS'),
                     'needs TRIM_HOLD_RUN, TRIM_ROOT and TRIM_MODELS')
class SensorGeometry(unittest.TestCase):
    def test_wrist_sensor_scene_matches_the_bench_scene(self):
        import mujoco as mj
        from .engine import scene_for, model
        from .job import ROOT
        vroot = Path(os.environ['TRIM_HOLD_RUN']) / 'wrist_root'
        bm = model(scene_for('S15', 'standard', True, ROOT))
        bd = mj.MjData(bm)
        sensor = re_.WristSensor(vroot)
        try:
            self.assertEqual(sensor.m.nq, bm.nq)
            rng = np.random.default_rng(1)
            bd.qpos[:] = bm.qpos0 + rng.normal(0, 0.05, bm.nq)
            mj.mj_forward(bm, bd)
            sensor.d.qpos[:] = bd.qpos
            mj.mj_forward(sensor.m, sensor.d)
            for name in ('part_S15', 'right_wrist_yaw_link'):
                np.testing.assert_allclose(sensor.d.xpos[sensor.m.body(name).id], bd.xpos[bm.body(name).id], atol=1e-9)
        finally:
            sensor.close()


if __name__ == '__main__':
    unittest.main()
