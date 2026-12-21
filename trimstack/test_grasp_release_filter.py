"""Pre-registered release filter in rank() (default off). Generic candidate ids only; no grasp is named."""
import unittest
import numpy as np
from trimstack.grasps import rank


def _bank():
    cand = []
    for i, cid in enumerate(['g0', 'g1', 'g2']):
        T = np.eye(4)
        T[0, 3] = 0.01 * i
        cand.append({'id': cid, 'T_part_hand': T.tolist(), 'cluster': [i, 0], 'quality': 1.0 + i,
                     'validated': False, 'sampled_rack_lower_mm': 5.0})
    return {'candidates': cand}


ESTIMATE = np.eye(4)


class ReleaseFilter(unittest.TestCase):
    def test_default_off_ignores_status(self):
        ids = [c['id'] for c in rank(_bank(), ESTIMATE, limit=5)]
        status = {'g0': 'refused', 'g1': 'refused', 'g2': 'refused'}
        self.assertEqual([c['id'] for c in rank(_bank(), ESTIMATE, limit=5, release_status=status)], ids)

    def test_required_keeps_only_pass(self):
        status = {'g0': 'pass', 'g1': 'refused', 'g2': 'pass'}
        got = [c['id'] for c in rank(_bank(), ESTIMATE, limit=5, release_status=status, release_required=True)]
        self.assertEqual(sorted(got), ['g0', 'g2'])

    def test_missing_status_is_excluded_when_required(self):
        got = [c['id'] for c in rank(_bank(), ESTIMATE, limit=5, release_status={'g1': 'pass'}, release_required=True)]
        self.assertEqual(got, ['g1'])

    def test_required_without_map_is_refused(self):
        with self.assertRaises(ValueError):
            rank(_bank(), ESTIMATE, limit=5, release_required=True)


if __name__ == '__main__':
    unittest.main()
