"""Run B start refusal (flag TRIM_RUN_B): with the flag off nothing is refused; with it on, a missing injected piece is
refused by name, and with everything injected the sequence is still refused (not wired). Run: python -B -m trimstack.test_run_b_start"""
import unittest
from unittest import mock

from . import run_b_flow as RB


class StartCases(unittest.TestCase):
    def setUp(self):
        self.saved = dict(RB.INJECTED)
        RB.INJECTED.clear()

    def tearDown(self):
        RB.INJECTED.clear(); RB.INJECTED.update(self.saved)

    def test_flag_off_no_refusal(self):
        with mock.patch.object(RB, 'FLAG', False):
            self.assertIsNone(RB.start_refusal())

    def test_flag_on_names_every_missing_piece(self):
        with mock.patch.object(RB, 'FLAG', True):
            why = RB.start_refusal()
        self.assertTrue(why.startswith('FAILED: run B refused at start'))
        for k in RB.NEEDED:
            self.assertIn(k, why)

    def test_flag_on_all_injected_still_refused_until_wired(self):
        for k in RB.NEEDED:
            RB.INJECTED[k] = object()
        with mock.patch.object(RB, 'FLAG', True):
            why = RB.start_refusal()
        self.assertIn('not wired', why)


if __name__ == '__main__':
    unittest.main()
