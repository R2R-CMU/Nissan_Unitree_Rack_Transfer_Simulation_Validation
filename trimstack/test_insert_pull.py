"""Dev flag insert_pull (default off): a longer shelf-supported pull on insert-mode slots only.
Run: python -m unittest trimstack.test_insert_pull"""
import unittest
import numpy as np
from .job import ROOT
from .motion import Pick, INSERT_PULL_MAX_M, INSERT_PULL_MIN_M
from .policy import settings_for


class TestInsertPullSettings(unittest.TestCase):
    def test_default_off_and_not_recorded(self):
        self.assertNotIn('insert_pull', settings_for({}))
        self.assertNotIn('insert_pull', settings_for({'insert_pull': None}))

    def test_recorded_when_set(self):
        self.assertEqual(settings_for({'insert_pull': .2})['insert_pull'], .2)


class TestInsertPullPick(unittest.TestCase):
    def test_out_of_range_refused(self):
        for bad in (INSERT_PULL_MIN_M - .01, INSERT_PULL_MAX_M + .01):
            with self.assertRaises(ValueError):
                Pick(ROOT, 'S01', None, [], insert_pull_m=bad)

    def test_insert_slot_only(self):
        self.assertTrue(Pick(ROOT, 'S01', None, [], insert_pull_m=.2).arm.fine_pull)   # part2, insert
        self.assertTrue(Pick(ROOT, 'S25', None, [], insert_pull_m=.2).arm.fine_pull)   # part3, insert
        self.assertFalse(Pick(ROOT, 'S13', None, [], insert_pull_m=.2).arm.fine_pull)  # part1, hang
        self.assertFalse(Pick(ROOT, 'S01', None, []).arm.fine_pull)

    def test_flag_off_withdraw_unchanged(self):
        """With the flag off, _tail keeps 12 withdraw waypoints over 0.95 s; with it on, waypoints are <= 10 mm apart."""
        def tail(fine, pull):
            arm = Pick(ROOT, 'S01', None, []).arm
            arm.fine_pull = fine
            arm.sling = False
            arm.pitch = 0.
            arm.dy = 0.
            seen = {}
            arm.solve = lambda q, p, R: q
            arm.bank = lambda track, masses=None, points=None: (np.asarray(track), np.zeros(1), points)
            path = arm._tail(np.zeros(50), np.zeros(50), np.zeros(3), np.eye(3), np.zeros(3),
                             {'mass_kg': .23}, {}, .004, pull)
            for name, seconds, _a, _b, *rest in path:
                seen[name] = (seconds, len(_a))
            return seen
        off = tail(False, .085)
        self.assertEqual(off['withdraw'], (.95, 12))
        self.assertEqual(tail(True, .085)['withdraw'], (.95, 12))
        on = tail(True, .25)
        self.assertGreaterEqual(on['withdraw'][1], 26)
        self.assertAlmostEqual(on['withdraw'][0], .25/.09)


if __name__ == '__main__':
    unittest.main()
