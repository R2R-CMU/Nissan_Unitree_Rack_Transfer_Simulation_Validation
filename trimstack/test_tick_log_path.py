"""TRIM_TICK_LOG path is per run (carry.tick_log_path): keyed by the run's destination log, old name only without a run id."""
import os
import unittest

from . import carry


class TickLogPath(unittest.TestCase):
    def test_keyed_by_run_id(self):
        env = dict(TRIM_DEST_LOG='/store/b-s9601.dest_log.json')
        self.assertEqual(carry.tick_log_path(env), '/store/b-s9601.tick_log.json')

    def test_two_runs_in_one_store_differ(self):
        a = carry.tick_log_path(dict(TRIM_DEST_LOG='/store/b-s9601.dest_log.json'))
        b = carry.tick_log_path(dict(TRIM_DEST_LOG='/store/f-s9601.dest_log.json'))
        self.assertNotEqual(a, b)
        self.assertEqual(os.path.dirname(a), os.path.dirname(b))

    def test_explicit_override_wins(self):
        env = dict(TRIM_DEST_LOG='/store/b-s9601.dest_log.json', TRIM_TICK_LOG_PATH='/elsewhere/t.json')
        self.assertEqual(carry.tick_log_path(env), '/elsewhere/t.json')

    def test_no_run_id_keeps_old_name(self):
        env = dict(TRIM_DEST_LOG='/store/dest.json')
        self.assertEqual(carry.tick_log_path(env), os.path.join('/store', 'tick_log.json'))

    def test_bare_suffix_is_not_a_run_id(self):
        env = dict(TRIM_DEST_LOG='/store/.dest_log.json')
        self.assertEqual(carry.tick_log_path(env), os.path.join('/store', 'tick_log.json'))


if __name__ == '__main__':
    unittest.main()
