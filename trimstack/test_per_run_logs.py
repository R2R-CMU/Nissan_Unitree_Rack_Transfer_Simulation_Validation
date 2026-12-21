"""Scorers read the 39at per-run log names: '<store>/<id>.tick_log.json', '<store>/<id>.dest_log.json' and
'<store>/<id>.dest_log.json.retry.json' (store root), with the run folder '<store>/<id>/' for the truth and phase files."""
import importlib.util
import json
import os
import tempfile
import unittest

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
INS = os.path.join(HERE, '..', 'validation', 'insert_tail_study')


def _dump(obj, path):
    with open(path, 'w') as f:
        json.dump(obj, f)


def _load(name):
    spec = importlib.util.spec_from_file_location(name, os.path.join(INS, name + '.py'))
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


BRAKE_ROW = [41.0, 'dest_approach', 'SONIC brake and settle', False, None, None, None, dict(ex=.05, ey=.01, yaw=0., win=True)]


class DockScorerLogs(unittest.TestCase):
    def setUp(self):
        self.score = _load('dock_ramp_early_pair_score')
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.store = self.tmp.name
        self.rid = 'f2-s9601'
        d = os.path.join(self.store, self.rid)
        os.makedirs(d)
        with open(os.path.join(self.store, self.rid + '.env'), 'w') as f:
            f.write('X=1\n')
        _dump([dict(t=50.0, label='dock_ready')], os.path.join(d, 'phase_truth.json'))
        # the per-run logs sit in the store root (39at layout)
        _dump(dict(rows=[BRAKE_ROW]), os.path.join(self.store, self.rid + '.tick_log.json'))
        _dump(dict(retry=[dict(t=44.0, event='retry start', retry=1)]),
              os.path.join(self.store, self.rid + '.dest_log.json.retry.json'))

    def test_reads_per_run_tick_log_and_retry(self):
        rec = self.score.score_run(self.store, self.rid, need_sidecar=True)
        self.assertEqual(rec['brake_t_s'], 41.0)
        self.assertTrue(rec['dock_ready'])
        self.assertEqual(rec['retries'], 1)

    def test_store_root_tick_log_without_run_id_is_not_read(self):
        os.remove(os.path.join(self.store, self.rid + '.tick_log.json'))
        _dump(dict(rows=[BRAKE_ROW]), os.path.join(self.store, 'tick_log.json'))
        rec = self.score.score_run(self.store, self.rid, need_sidecar=True)
        self.assertIsNone(rec['brake_t_s'])


class CreepLogs(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.store = self.tmp.name
        self.run = os.path.join(self.store, 'b-s9602')
        os.makedirs(self.run)
        np.savez(os.path.join(self.run, 'tick_truth.npz'), rows=np.zeros((3, 3)))

    def test_run_logs_are_per_run_in_store_root(self):
        creep = _load('creep_truth_study')
        tl, dl, tt = creep.run_logs(self.run)
        self.assertEqual(tl, os.path.join(self.store, 'b-s9602.tick_log.json'))
        self.assertEqual(dl, os.path.join(self.store, 'b-s9602.dest_log.json'))
        self.assertEqual(tt, os.path.join(self.run, 'tick_truth.npz'))

    def test_load_finds_per_run_logs(self):
        creep = _load('creep_truth_study')
        _dump(dict(rows=[BRAKE_ROW]), os.path.join(self.store, 'b-s9602.tick_log.json'))
        _dump(dict(rows=[[40.0, 'a', 'b', False, None, None, None, {}]] * 6),
              os.path.join(self.store, 'b-s9602.dest_log.json'))
        got = creep.load(self.run)
        self.assertIsNotNone(got)
        L, D, T = got
        self.assertEqual(len(L), 1)
        self.assertEqual(len(D), 6)

    def test_run_folder_tick_log_is_ignored(self):
        creep = _load('creep_truth_study')
        _dump(dict(rows=[BRAKE_ROW]), os.path.join(self.run, 'tick_log.json'))
        _dump(dict(rows=[[40.0, 'a', 'b', False, None, None, None, {}]] * 6),
              os.path.join(self.store, 'b-s9602.dest_log.json'))
        self.assertIsNone(creep.load(self.run))

    def test_import_needs_no_env(self):
        old = os.environ.pop('VIS_RUNS_ROOT', None)
        try:
            _load('creep_truth_study')
        finally:
            if old is not None:
                os.environ['VIS_RUNS_ROOT'] = old


if __name__ == '__main__':
    unittest.main()
