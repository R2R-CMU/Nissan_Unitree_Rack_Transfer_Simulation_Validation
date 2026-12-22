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
        self.assertEqual(params, ['sample', 'vroot', 'prior', 'calibration', 'dense_assoc'])   # dense_assoc: default-off flag (amend. 12)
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
        self.assertEqual([s_[0] for s_ in out], ['replan refused hold'])      # NOTES 39be part 3: stop and hold
        self.assertFalse(self.bench.reest_record['ok'])

    def test_estimator_refusal_runs_remaining_segments_and_reads_no_truth(self):
        def no_truth():
            raise AssertionError('truth read on a refused estimate')

        ib.estimate_from_sample = lambda *a, **k: dict(ok=False, T_wrist_part=None, reason='test refusal')
        bench = SimpleNamespace(d=self.bench.d, order=self.bench.order, in_hand=no_truth,
                                reest_prev_cmd=np.zeros(43), reest_prev_ff=np.zeros(43))
        out = self._hook(dict(plan_base_used=np.zeros(7)))(bench, self.pending)
        self.assertEqual([s_[0] for s_ in out], ['replan refused hold'])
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


class FusedTransition(unittest.TestCase):
    """NOTES 39ae amendment 9 (step 2): the three-frame fusion at the hold end and the smooth transition.
    Fake sensor, estimator and planner, as in HookRefusalsAndReplan. Synthetic values only."""

    def setUp(self):
        self.cand = dict(id='part1-test', T_part_hand=np.eye(4).tolist())
        self.truth = _pose(0.010, 0.0, 0.0)
        self._saved = dict(WristSensor=ib.WristSensor, calibration_for=ib.calibration_for,
                           estimate_from_sample=ib.estimate_from_sample, InsertPlanner=ib.InsertPlanner)
        ib.WristSensor = lambda vroot: SimpleNamespace(sample=lambda d, rng: (_sample(t=d.time), d.time))
        ib.calibration_for = lambda vroot, path: dict(X=np.eye(4), cov=np.eye(6))

    def tearDown(self):
        for k, v in self._saved.items():
            setattr(ib, k, v)

    def _bench(self, t0=7.45):
        bench = SimpleNamespace(d=SimpleNamespace(time=t0, qpos=np.zeros(50)), order=np.arange(43),
                                in_hand=lambda: self.truth, reest_prev_cmd=np.zeros(43), reest_prev_ff=np.zeros(43),
                                reest_raise_rate=np.full(43, 2.0))
        return bench

    def _run_stages(self, hook, bench, n=10):
        pending = [('insert', 0.5, np.zeros((2, 43)), np.zeros((2, 43)))]
        for _ in range(n):
            bench.d.time = round(bench.d.time + 0.1, 6)
            pending = hook(bench, pending)
        return pending

    def _planner(self):
        ib.InsertPlanner = lambda *a, **k: SimpleNamespace(
            arm=SimpleNamespace(ik_restart=False),
            plan=lambda *x, **y: [('raise trim', 1.65, np.zeros((2, 43)), np.zeros((2, 43))),
                                  ('align at mouth', 0.6, np.zeros((2, 43)), np.zeros((2, 43))),
                                  ('insert', 0.5, np.zeros((2, 43)), np.zeros((2, 43)))])

    def _hook(self, ctx=None, fuse=3):
        return ib.make_reestimate_fused(Path('/unused-root'), self.cand, 'D01', np.zeros(50), Path('/unused-hold'), 9312,
                                        dict(plan_base_used=np.zeros(7)) if ctx is None else ctx, fuse=fuse)

    def test_registered_fuse_is_three_and_stage_count_is_ten(self):
        self.assertEqual(self._hook().stages, 10)
        with self.assertRaises(ValueError):
            self._hook(fuse=2)

    def test_three_frames_at_their_own_ticks_then_transition_and_replan(self):
        seen = []

        def est(sample, *a, **k):
            seen.append(round(sample.t, 6))
            return dict(ok=True, T_wrist_part=_pose(0.002).tolist(), reason='registered')

        ib.estimate_from_sample = est
        self._planner()
        bench = self._bench()
        out = self._run_stages(self._hook(), bench)
        np.testing.assert_allclose(seen, [8.25, 8.35, 8.45], atol=1e-6)     # three frames, 0.1 s apart, ending at hold end
        tr = bench.reest_record['transition']
        self.assertEqual(len(tr['step_rad']), 43)
        self.assertEqual(len(tr['rate_ref_rad_s']), 43)
        self.assertAlmostEqual(tr['seconds'], out[0][1], places=3)
        self.assertEqual(out[0][0], 'reestimate transition')
        self.assertEqual([s[0] for s in out[1:]], ['align at mouth', 'insert'])   # raise trim dropped, as in amendment 8
        self.assertTrue(bench.reest_record['ok'])
        self.assertEqual(bench.reest_record['accepted'], 3)

    def test_refusal_with_fewer_than_two_accepted_runs_remaining_segments(self):
        flags = iter([True, False, False])

        def est(sample, *a, **k):
            ok = next(flags)
            return dict(ok=ok, T_wrist_part=_pose(0.002).tolist() if ok else None,
                        reason='registered' if ok else 'low explanation')

        ib.estimate_from_sample = est
        bench = self._bench()
        out = self._run_stages(self._hook(), bench)
        self.assertEqual([s[0] for s in out], ['replan refused hold'])      # NOTES 39be part 3: no stale remainder
        self.assertFalse(bench.reest_record['ok'])
        self.assertEqual(bench.reest_record['reason'], 'fewer than 2 accepted frames')

    def test_truth_is_read_only_after_each_estimate(self):
        order = []

        def est(sample, *a, **k):
            order.append('estimate')
            return dict(ok=True, T_wrist_part=_pose(0.002).tolist(), reason='registered')

        ib.estimate_from_sample = est
        self._planner()
        bench = self._bench()
        bench.in_hand = lambda: (order.append('truth') or self.truth)
        self._run_stages(self._hook(), bench)
        self.assertGreater(order.count('truth'), 0)
        first_est = order.index('estimate')
        self.assertFalse('truth' in order[:first_est])                      # no truth read before an estimate exists
        self.assertEqual(order[:6], ['estimate', 'truth', 'estimate', 'truth', 'estimate', 'truth'])

    def test_transition_endpoints_rate_bound_and_minimum_duration(self):
        prev = np.zeros(43)
        first = np.zeros(43)
        first[5] = 0.341
        first[30] = -0.165
        rate = np.full(43, 0.8)
        D, stage, j, R, step = ib.transition_stage(prev, first, np.zeros(43), np.zeros(43), rate)
        name, secs, angles, ff = stage
        self.assertEqual(name, 'reestimate transition')
        self.assertGreaterEqual(D, ib.TRANSITION_MIN_S)
        self.assertAlmostEqual(secs, D)
        np.testing.assert_allclose(angles[0], prev)                         # starts at the hold command
        np.testing.assert_allclose(angles[-1], first)                       # ends at the replanned first command
        us = np.linspace(0., 1., 401)
        peak = np.max(np.abs(np.stack([ib.planned_rate(angles, u, secs) for u in us])), axis=0)
        self.assertTrue(np.all(peak <= rate + 1e-9))                        # never faster than the reference rate
        self.assertAlmostEqual(float(peak[5]), 0.8, places=3)               # the limiting joint runs at its reference rate
        self.assertEqual(j, 5)

    def test_constant_align_posture_does_not_stretch_the_transition(self):
        # insert_plan.py:752 builds the align stage as a constant posture: its planned rate is zero, so the reference must
        # come from the raise trim (passed in here) and the floor must bound the duration
        const = np.tile(np.linspace(0, 0.3, 43), (12, 1))
        zero_rate = ib.align_peak_rate(const, 0.6)
        self.assertTrue(np.allclose(zero_rate, 0.))
        first = np.zeros(43)
        first[5] = 0.341
        D, stage, j, R, step = ib.transition_stage(np.zeros(43), first, np.zeros(43), np.zeros(43),
                                                   np.zeros(43))            # zero raise rate on every joint
        self.assertTrue(np.allclose(R, ib.TRANSITION_RATE_FLOOR))
        self.assertAlmostEqual(D, 1.5 * 0.341 / ib.TRANSITION_RATE_FLOOR, places=6)
        self.assertLessEqual(D, ib.TRANSITION_MAX_S)

    def test_transition_longer_than_the_cap_is_refused(self):
        first = np.zeros(43)
        first[5] = 3.0
        with self.assertRaises(ValueError):
            ib.transition_stage(np.zeros(43), first, np.zeros(43), np.zeros(43), np.full(43, 0.5))

    def test_transition_is_zero_rate_at_both_ends(self):
        D, stage, _, _, _ = ib.transition_stage(np.zeros(43), np.full(43, 0.1), np.zeros(43), np.zeros(43), np.full(43, 1.0))
        _, _, angles, ff = stage
        self.assertTrue(np.allclose(ib.planned_rate(angles, 0.0, D), 0.0))
        self.assertTrue(np.allclose(ib.planned_rate(angles, 1.0, D), 0.0))

    def test_hook_refuses_an_overlong_transition_and_runs_the_remainder(self):
        ib.estimate_from_sample = lambda *a, **k: dict(ok=True, T_wrist_part=_pose(0.002).tolist(), reason='registered')
        big = np.zeros((2, 43))
        big[0, 5] = 3.0                                   # the first replanned command is far from the hold command
        ib.InsertPlanner = lambda *a, **k: SimpleNamespace(arm=SimpleNamespace(ik_restart=False), plan=lambda *x, **y: [
            ('align at mouth', 0.6, big, np.zeros((2, 43))), ('insert', 0.5, np.zeros((2, 43)), np.zeros((2, 43)))])
        bench = self._bench()
        bench.reest_raise_rate = np.full(43, 0.5)
        pending = [('insert', 0.5, np.zeros((2, 43)), np.zeros((2, 43)))]
        hook = self._hook()
        for _ in range(10):
            bench.d.time = round(bench.d.time + 0.1, 6)
            pending = hook(bench, pending)
        self.assertEqual([s_[0] for s_ in pending], ['replan refused hold'])
        self.assertIn('transition refused', bench.reest_record['refusal_detail'])

    def test_stage_entries_during_the_hold_keep_the_remaining_holds(self):
        ib.estimate_from_sample = lambda *a, **k: dict(ok=False, T_wrist_part=None, reason='low explanation')
        bench = self._bench()
        hook = self._hook()
        queue = [('reestimate hold', 0.1, np.zeros((2, 43)), np.zeros((2, 43))) for _ in range(10)]
        sizes = []
        while queue and queue[0][0] == 'reestimate hold':
            queue.pop(0)                                  # the run loop pops the stage, then calls the hook with the rest
            bench.d.time = round(bench.d.time + 0.1, 6)
            queue = hook(bench, queue)
            sizes.append(len(queue))
        self.assertEqual(sizes[:9], [9 - k for k in range(9)])   # intermediate stage ends keep the remaining holds
        self.assertEqual(sizes[-1], 1)                          # the refusal at the tenth stage leaves one still hold, no insert
        self.assertEqual(queue[0][0], 'replan refused hold')

    def test_only_the_raise_trim_sets_the_rate_reference(self):
        bench = SimpleNamespace()
        const = np.tile(np.linspace(0, 0.3, 43), (12, 1))
        fused = SimpleNamespace(stages=10)
        ib.capture_raise_rate(bench, 'align at mouth', const, 0.6, fused)
        self.assertFalse(hasattr(bench, 'reest_raise_rate'))              # constant align posture never sets it
        raise_ = np.zeros((40, 43))
        raise_[:, 3] = np.linspace(0., 0.6, 40)
        ib.capture_raise_rate(bench, 'raise trim', raise_, 1.65, fused)
        np.testing.assert_allclose(bench.reest_raise_rate, ib.align_peak_rate(raise_, 1.65))
        off = SimpleNamespace()
        ib.capture_raise_rate(off, 'raise trim', raise_, 1.65, None)
        ib.capture_raise_rate(off, 'raise trim', raise_, 1.65, SimpleNamespace())   # amendment-8 hook: no stages attribute
        self.assertFalse(hasattr(off, 'reest_raise_rate'))

    def test_align_peak_rate_of_a_known_smoothstep(self):
        A = np.zeros((12, 43))
        A[:, 3] = np.linspace(0., 0.6, 12)
        r = ib.align_peak_rate(A, 0.6)
        self.assertAlmostEqual(float(r[3]), 1.5, places=6)               # 0.6/11 per row, 11 rows, 6u(1-u) max 1.5, over 0.6 s
        self.assertTrue(np.all(r[np.arange(43) != 3] == 0.))

    def test_flag_needs_the_amendment_8_flag(self):
        with self.assertRaises(SystemExit) as cm:
            ib.main(['--milestone', '--milestone-reestimate-fuse', '3', '--stand', 'gate', '--mode', 'insert', '--out', 'x'])
        self.assertEqual(cm.exception.code, 2)

    def test_mean_pose_is_the_mean_of_the_accepted_estimates(self):
        from trimstack.reestimate import mean_pose
        a = _pose(0.001, 0., 0.)
        b = _pose(0.004, 0., 0.)
        np.testing.assert_allclose(mean_pose([a, b])[:3, 3], [0.0025, 0., 0.], atol=1e-12)
        np.testing.assert_allclose(mean_pose([a, a])[:3, :3], a[:3, :3], atol=1e-12)


if __name__ == '__main__':
    unittest.main()


class DenseAssocAndLogging(unittest.TestCase):
    """NOTES 39ae amendment 12: the dense association flag (default off) and the per-frame registration record.
    The record is logging only; the truth field is written by the evaluator and no policy function reads it."""

    def _estimate(self, **kw):
        calls = []

        def fake(root, cam, depth, joints, prior, path, age_s, calibration=None, **extra):
            calls.append(dict(extra))
            return dict(ok=True, T_wrist_part=np.eye(4).tolist(), reason='registered', inliers=900,
                        inlier_fraction=0.99, residual_mm=0.5, sigma_t_mm=[1., 1., 1.], sigma_r_deg=[.1, .1, .1])

        old_est, old_cad = re_.estimate_in_hand, re_.cad_path
        try:
            re_.estimate_in_hand = fake
            re_.cad_path = lambda root, slot: 'CAD-PATH'
            out = re_.estimate_from_sample(_sample(t=2.0, age=0.05), Path('/unused-root'), _pose(0.1, 0.2, 0.3),
                                           dict(X=np.eye(4), cov=np.eye(6)), **kw)
        finally:
            re_.estimate_in_hand, re_.cad_path = old_est, old_cad
        return calls[0], out

    def test_flag_off_is_the_unchanged_call(self):
        kw, _ = self._estimate()
        self.assertEqual(kw, {})        # no selection argument: the sparse association, exactly as before the flag
        kw, _ = self._estimate(dense_assoc=False)
        self.assertEqual(kw, {})

    def test_flag_on_uses_dense_association(self):
        kw, out = self._estimate(dense_assoc=True)
        self.assertEqual(kw, {'selection': '4l'})
        self.assertTrue(out['ok'])

    def test_bench_hooks_default_off(self):
        for fn in (ib.make_reestimate, ib.make_reestimate_fused, ib.grasp_time_estimate):
            self.assertIs(inspect.signature(fn).parameters['dense_assoc'].default, False)

    def test_registration_record_fields_and_frame_age(self):
        est = dict(ok=True, T_wrist_part=_pose(0.1, 0., 0.).tolist(), reason='registered', inliers=900, inlier_fraction=0.99,
                   residual_mm=0.5, sigma_t_mm=[1., 1., 1.], sigma_r_deg=[.1, .1, .1])
        rec = re_.registration_record(est, 0.0123456789)
        self.assertEqual(set(rec), {'ok', 'reason', 'inliers', 'inlier_fraction', 'residual_mm', 'sigma_t_mm', 'sigma_r_deg',
                                    'pose', 'cluster', 'frame_age_s'})
        self.assertEqual(rec['frame_age_s'], 0.012346)
        self.assertEqual(np.asarray(rec['pose']).shape, (4, 4))
        ref = re_.registration_record(dict(ok=False, reason='low explanation', inliers=500), 0.0)
        self.assertIsNone(ref['pose'])
        self.assertFalse(ref['ok'])

    def test_no_policy_code_reads_the_evaluation_truth_field(self):
        root = Path(re_.__file__).resolve().parent
        for name in ('inhand.py', 'carry.py', 'policy.py', 'reestimate.py'):
            text = (root / name).read_text()
            if name == 'reestimate.py':
                # the bench evaluation (make_reestimate) writes the field; the estimator and the record helper must not read it
                src = inspect.getsource(re_.estimate_from_sample) + inspect.getsource(re_.registration_record)
                self.assertNotIn('truth_evaluation_only', src)
                continue
            self.assertNotIn('truth_evaluation_only', text, name)
        self.assertNotIn('truth', inspect.getsource(re_.registration_record))

    def test_registration_record_is_strict_json_for_refused_frames(self):
        import json as _json
        rec = re_.registration_record(dict(ok=False, reason='weak CAD match', residual_mm=np.inf, sigma_t_mm=None), 0.1)
        _json.dumps(rec, allow_nan=False)
        self.assertIsNone(rec['residual_mm'])



class LoggingContainment(unittest.TestCase):
    """NOTES 39ae amendment 12b item 5: every always-on registration log call is contained; a logging error is recorded,
    never raised, and the decision inputs are unchanged."""

    def test_safe_wrapper_contains_a_logging_error(self):
        from unittest import mock
        est = dict(ok=True, T_wrist_part=np.eye(4).tolist(), reason='registered')
        with mock.patch.object(re_, 'registration_record', side_effect=RuntimeError('log broke')):
            rec = re_.safe_registration_record(est, 0.1)
        self.assertIn('log broke', rec['logging_error'])
        self.assertTrue(rec['ok'])
        self.assertNotIn('logging_error', re_.safe_registration_record(est, 0.1))

    def test_bench_call_sites_use_the_contained_wrapper(self):
        import ast
        src = Path(ib.__file__).read_text()
        direct = [n for n in ast.walk(ast.parse(src)) if isinstance(n, ast.Call)
                  and getattr(n.func, 'id', None) == 'registration_record']
        self.assertEqual(direct, [])
        self.assertGreaterEqual(src.count('safe_registration_record('), 3)


class PostureRecordSensorHook(unittest.TestCase):
    """NOTES 39bf: the sensor replan (make_reestimate) records the posture at the replan instant (evaluation and replay only)."""

    def test_sensor_hook_records_posture(self):
        bench = SimpleNamespace(d=SimpleNamespace(time=2.0, qpos=np.arange(60, dtype=float)), order=np.arange(43),
                                in_hand=lambda: np.eye(4), reest_prev_cmd=np.zeros(43), reest_prev_ff=np.zeros(43))
        saved = (ib.WristSensor, ib.calibration_for, ib.estimate_from_sample)
        try:
            class _S:
                def __init__(self, root):
                    pass
                def sample(self, d, rng):
                    return SimpleNamespace(t=1.0), 0.9
            ib.WristSensor = _S
            ib.calibration_for = lambda *a: None
            ib.estimate_from_sample = lambda *a, **k: dict(ok=False, T_wrist_part=None, reason='low explanation')
            hook = ib.make_reestimate(Path('/unused-root'), dict(id='part1-test', T_part_hand=np.eye(4).tolist()), 'D01',
                                      np.zeros(50), Path('/unused-hold'), 9312, {'plan_base_used': np.zeros(7)})
            hook(bench, [])
        finally:
            ib.WristSensor, ib.calibration_for, ib.estimate_from_sample = saved
        post = bench.reest_record['posture_evaluation_only']
        np.testing.assert_allclose(post['qpos_0_49'], np.arange(50, dtype=float))
