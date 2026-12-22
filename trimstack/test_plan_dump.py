"""Dev flag plan_dump (NOTES 55.19), default off. Run: python -m unittest trimstack.test_plan_dump
The identity test on the real planner runs only when TRIM_PLAN_RUN names a run folder with state.json,
trajectory.npz and regrasp_bank.json (not part of the repository)."""
import inspect
import json
import os
import tempfile
import unittest
from pathlib import Path
from unittest import mock

import numpy as np

from . import motion, plan_replay, shelf_regrasp as S


class FakePick:
    def __init__(self, candidate, rejected):
        self.candidate, self.rejected, self.arm = candidate, rejected, None


def bare(dump=None):
    """A ShelfRegrasp without its constructor: only the attributes the dump helpers read."""
    obj = object.__new__(S.ShelfRegrasp)
    obj.plan_dump, obj.slot, obj.state, obj.t = dump, 'S07', 'observe 3', 39.9
    obj._plan_calls, obj.support_recentred, obj.regrasp_recentre = 3, False, 'refused'
    obj.info, obj.pick = {}, None
    obj._clr_timer = dict(query=0., query_calls=0, hand=0., hand_calls=0, pregrasp=0., pregrasp_calls=0, sdf=0., sdf_builds=0)
    obj._dump_buf, obj._dump_seq, obj._dump_depth, obj._dump_failed = [], 0, 0, False
    return obj


def cands():
    return [dict(id='c%d' % i, T_part_hand=np.eye(4).tolist(), open={}, close={}) for i in range(3)]


class TestDefaultOff(unittest.TestCase):
    def test_pick_signature_has_timing_default_none(self):
        self.assertIsNone(inspect.signature(motion.Pick.__init__).parameters['timing'].default)

    def test_constructor_default_is_off(self):
        self.assertIsNone(inspect.signature(S.ShelfRegrasp.__init__).parameters['plan_dump'].default)

    def test_pick_call_without_dump_passes_no_timing(self):
        obj = bare(None)
        seen = {}

        def fake(*a, **k):
            seen.update(k)
            return FakePick(None, [])
        with mock.patch.object(S, 'Pick', fake):
            obj._pick('root', 'S07', np.eye(4), [], start=np.zeros(50))
        self.assertEqual(sorted(seen), ['start'])

    def test_arm_timers_off_return_the_same_value(self):
        arm = object.__new__(motion._Arm)
        arm.timing = None
        with mock.patch.object(motion._Arm, '_solve', lambda self, s, x, R: ('ik', s)):
            self.assertEqual(arm.solve(1, 2, 3), ('ik', 1))

    def test_path_timer_counts_per_candidate(self):
        arm = object.__new__(motion._Arm)
        arm.timing = dict(ik=0., ik_calls=0, path=0., path_calls=0, cand={})
        with mock.patch.object(motion._Arm, '_plan_path', lambda self, *a: 'plan'):
            self.assertEqual(arm.plan(0, 0, 0, 0, dict(id='c9'), 0.1, 0.2), 'plan')
        self.assertEqual(arm.timing['path_calls'], 1)
        self.assertIn('c9', arm.timing['cand'])


class TestDumpWritten(unittest.TestCase):
    def test_pick_and_tick_lines_pair_the_clearance_and_hide_no_truth(self):
        with tempfile.TemporaryDirectory() as d:
            path = Path(d) / 'dump.jsonl'
            obj = bare(path)
            obj.plan_dump.write_text('')
            cs = cands()
            fake = FakePick(cs[1], [dict(id='c0', reason='part clearance 9.2 mm: right_shoulder_roll_link in withdraw')])

            def fake_pick(*a, timing=None, **k):
                timing['ik'] += 0.5
                timing['ik_calls'] += 2
                timing['cand']['c1'] = 0.25
                return fake
            with mock.patch.object(S, 'Pick', fake_pick):
                obj._pick('/root', 'S07', np.eye(4), cs, start=np.arange(50.), index_clear=0.0, pull_m=0.365)
            obj._dump_mark(fake, 0.01071)
            obj.pick = fake
            obj.info.update(plan_variant='default', plan_clearance_m=0.0107)
            obj._dump_flush(0)
            recs = [json.loads(x) for x in path.read_text().splitlines()]
            self.assertEqual([r['kind'] for r in recs], ['pick', 'tick'])
            pk, tk = recs
            self.assertEqual(pk['chosen'], 'c1')
            self.assertEqual(pk['clearance_m'], 0.01071)          # unrounded, the value the policy checked
            self.assertEqual(tk['chosen_seq'], pk['seq'])
            self.assertEqual(pk['refusals'][0]['id'], 'c0')
            self.assertEqual(pk['timing']['cand'], {'c1': 0.25})
            self.assertEqual(len(pk['q']), 50)
            self.assertEqual(pk['options_sha'], plan_replay.options_digest(cs))
            _no_truth(self, recs)

    def test_failed_write_disables_dumping_without_raising(self):
        obj = bare(Path('/nonexistent-dir-for-test/dump.jsonl'))
        obj._dump_failed = False
        fake = FakePick(None, [])
        obj._dump_call((None, None, np.eye(4), cands()), dict(start=np.zeros(50)), {}, 0.1, fake, None)
        with mock.patch('sys.stderr'):
            obj._dump_flush(0)
        self.assertTrue(obj._dump_failed)
        self.assertEqual(obj._dump_buf, [])

    def test_digest_changes_with_planner_fields(self):
        a = cands()
        b = [dict(c) for c in a]
        b[0]['T_part_hand'] = np.eye(4).tolist()
        b[0]['T_part_hand'][0][3] = 0.001
        self.assertNotEqual(plan_replay.options_digest(a), plan_replay.options_digest(b))
        self.assertEqual(plan_replay.options_digest(a), plan_replay.options_digest(cands()))


def _no_truth(tc, obj):
    banned = ('truth', 'evaluator', 'plant', 'sim_', 'qpos_true', 'part_pose')

    def walk(x):
        if isinstance(x, dict):
            for k, v in x.items():
                tc.assertFalse(any(b in k.lower() for b in banned), 'truth-like key %s' % k)
                walk(v)
        elif isinstance(x, list):
            for v in x:
                walk(v)
    walk(obj)


class TestReplay(unittest.TestCase):
    def record(self, cs, chosen='c1', clearance=0.0107):
        return dict(kind='pick', seq=1, slot='S07', t=39.9, options=['c0', 'c1', 'c2'],
                    options_sha=plan_replay.options_digest(cs), estimate=np.eye(4).tolist(), q=np.zeros(50).tolist(),
                    settings=dict(index_clear=0.0, pull_m=0.365, entry_offset_m=None), chosen=chosen,
                    clearance_m=clearance, error=None,
                    refusals=[dict(id='c0', reason='part clearance 9.2 mm: right_shoulder_roll_link in withdraw')])

    def fake_pick(self, chosen='c1', error=None):
        def fn(root, slot, T, options, start, **kw):
            assert [c['id'] for c in options] == ['c0', 'c1', 'c2']
            assert kw['index_clear'] == 0.0 and kw.get('entry_offset_m') is None
            if error:
                raise ValueError(error)
            rej = [dict(id='c0', reason='part clearance 9.2 mm: right_shoulder_roll_link in withdraw')]
            return FakePick(None if chosen is None else dict(id=chosen), rej)
        return fn

    def test_synthetic_record_matches(self):
        cs = cands()
        out = plan_replay.replay(self.record(cs), cs, '/root', pick_fn=self.fake_pick())
        self.assertTrue(out['match'])

    def test_different_candidate_does_not_match(self):
        cs = cands()
        out = plan_replay.replay(self.record(cs), cs, '/root', pick_fn=self.fake_pick(chosen='c2'))
        self.assertFalse(out['match_candidate'])
        self.assertFalse(out['match'])

    def test_clearance_tolerance_is_0_1_mm(self):
        cs = cands()
        rec = self.record(cs)
        ok = plan_replay.replay(rec, cs, '/root', pick_fn=self.fake_pick(), clearance_fn=lambda p, T: 0.0107 + 0.00005)
        bad = plan_replay.replay(rec, cs, '/root', pick_fn=self.fake_pick(), clearance_fn=lambda p, T: 0.0107 + 0.00015)
        self.assertTrue(ok['match_clearance'])
        self.assertFalse(bad['match_clearance'])
        self.assertFalse(bad['match'])

    def test_clearance_not_comparable_is_reported(self):
        cs = cands()
        rec = self.record(cs, clearance=None)
        out = plan_replay.replay(rec, cs, '/root', pick_fn=self.fake_pick(), clearance_fn=lambda p, T: 0.0)
        self.assertFalse(out['clearance_compared'])

    def test_recorded_error_is_replayed(self):
        cs = cands()
        rec = self.record(cs)
        rec['error'] = 'withdraw_scale out of range'
        out = plan_replay.replay(rec, cs, '/root', pick_fn=self.fake_pick(error='withdraw_scale out of range'))
        self.assertTrue(out['match_error'])
        self.assertTrue(out['match'])

    def test_candidate_file_that_differs_is_refused(self):
        cs = cands()
        changed = [dict(c) for c in cs]
        changed[1]['T_part_hand'] = np.full((4, 4), 0.5).tolist()
        with self.assertRaises(ValueError):
            plan_replay.replay(self.record(cs), changed, '/root', pick_fn=self.fake_pick())


class TestReplayMain(unittest.TestCase):
    def test_exit_codes_without_running_the_planner(self):
        cs = cands()
        rec = TestReplay().record(cs)
        with tempfile.TemporaryDirectory() as d:
            recs = Path(d) / 'r.jsonl'
            recs.write_text(json.dumps(rec) + '\n')
            cfile = Path(d) / 'c.json'
            cfile.write_text(json.dumps(dict(candidates=cs)))
            self.assertEqual(plan_replay.main([str(recs), str(cfile), '/root', '--seq', '7']), 2)   # no such record
            changed = [dict(c) for c in cs]
            changed[0]['close'] = {'x': 1}
            cfile.write_text(json.dumps(dict(candidates=changed)))
            with mock.patch('sys.stderr'):
                self.assertEqual(plan_replay.main([str(recs), str(cfile), '/root', '--seq', '1']), 4)   # digest refused




class TestIdentityOnThePlanner(unittest.TestCase):
    """Same Pick with and without the timers: identical plan. Needs TRIM_PLAN_RUN (a run folder, see module doc)."""

    @unittest.skipUnless(os.environ.get('TRIM_PLAN_RUN'), 'needs TRIM_PLAN_RUN')
    def test_timed_and_plain_pick_give_the_same_plan(self):
        from .job import ROOT
        from .grasps import rank
        from .motion import dock_qpos
        run = Path(os.environ['TRIM_PLAN_RUN'])
        st = json.loads((run / 'state.json').read_text())
        bank = json.loads((run / 'regrasp_bank.json').read_text())
        T = np.array(st['estimated_pose'], float)
        z = np.load(run / 'trajectory.npz')
        q = dock_qpos(ROOT, 'S07').copy()
        q[7:] = z['qpos'][int(np.argmin(abs(z['time'] - 39.939)))][7:len(q)]
        options = rank(bank, T, limit=max(8, len(bank['candidates'])))
        kw = dict(pull_m=S.FINAL_PULL_M, grip_monitor=S.GRIP_MONITOR, support_margin_m=S.SUPPORT_MARGIN_M, squeeze_rad=0.04)
        plain = motion.Pick(ROOT, 'S07', T, options, start=q, index_clear=0.0, keep_left_arm=True, keep_base=True, **kw)
        tm = dict(ik=0., ik_calls=0, path=0., path_calls=0, cand={})
        timed = motion.Pick(ROOT, 'S07', T, options, start=q, index_clear=0.0, keep_left_arm=True, keep_base=True,
                            timing=tm, **kw)
        self.assertEqual(plain.candidate and plain.candidate['id'], timed.candidate and timed.candidate['id'])
        self.assertEqual(plain.rejected, timed.rejected)
        self.assertEqual(len(plain.path), len(timed.path))
        for a, b in zip(plain.path, timed.path):
            np.testing.assert_array_equal(np.asarray(a[2]), np.asarray(b[2]))
        self.assertGreater(tm['ik_calls'], 0)
        self.assertGreater(tm['path_calls'], 0)


if __name__ == '__main__':
    unittest.main()
