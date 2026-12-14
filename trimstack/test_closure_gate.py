"""Closure screen is gated on the hold being reached, and the dev-only forced candidate is refused on live,
archive and undeclared paths (Amendment 3). Run: python -m unittest trimstack.test_closure_gate"""
import json
import unittest
from pathlib import Path
from .engine import closure_outcome, check_forced_candidate

ARCHIVED_R12 = Path('/home/r2r/nissan-dev-IG5gdlOZ/r12-S16-s4-rel/audit.json')


class TestClosureGate(unittest.TestCase):
    def test_no_hold_means_no_screen(self):
        self.assertFalse(closure_outcome((0., 0.), (0., 0.), False)['closure_screen'])

    def test_hold_reached_applies_thresholds(self):
        self.assertTrue(closure_outcome((4., 2.), (4., 2.), True)['closure_screen'])
        self.assertFalse(closure_outcome((6., 1.), (6., 1.), True)['closure_screen'])
        self.assertFalse(closure_outcome((1., 3.5), (1., 3.5), True)['closure_screen'])

    def test_archived_r12_s16_s4_regression(self):
        if not ARCHIVED_R12.exists():
            self.skipTest('archived trial not present')
        audit = json.loads(ARCHIVED_R12.read_text())
        self.assertTrue(audit['closure_screen'])            # archived value, not rewritten
        self.assertNotIn('extended_hold', audit)             # the hold was never reached
        corrected = closure_outcome((audit['closure_end_mm'], audit['closure_end_deg']),
                                    (audit['closure_max_mm'], audit['closure_max_deg']), False)
        self.assertFalse(corrected['closure_screen'])
        self.assertFalse(corrected['closure_hold_reached'])


class TestForcedCandidateGate(unittest.TestCase):
    base = dict(slot='S13', stock=True, seed=0)
    store = Path('/home/r2r/nissan-dev-test-store')

    def test_default_off(self):
        check_forced_candidate(dict(self.base), False, self.store)

    def test_refused_without_marker(self):
        with self.assertRaises(ValueError):
            check_forced_candidate(dict(self.base, force_candidate='part1-83-66784-c80'), False, self.store)

    def test_refused_live(self):
        with self.assertRaises(ValueError):
            check_forced_candidate(dict(self.base, force_candidate='part1-83-66784-c80', dev_diagnostic='amendment-3'), True, self.store)

    def test_refused_archive_store(self):
        with self.assertRaises(ValueError):
            check_forced_candidate(dict(self.base, force_candidate='part1-83-66784-c80', dev_diagnostic='amendment-3'),
                                   False, Path('/home/r2r/nissan-dec-runs'))

    def test_accepts_declared_dev_run(self):
        check_forced_candidate(dict(self.base, force_candidate='part1-37-8290-c120', dev_diagnostic='amendment-3'), False, self.store)

    def test_rejects_bad_id(self):
        with self.assertRaises(ValueError):
            check_forced_candidate(dict(self.base, force_candidate='part1-83-66784-c80; rm', dev_diagnostic='amendment-3'), False, self.store)


if __name__ == '__main__':
    unittest.main()
