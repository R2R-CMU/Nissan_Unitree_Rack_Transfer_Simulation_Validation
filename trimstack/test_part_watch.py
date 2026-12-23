"""Mission.part_watch (TRIM_PART_MONITOR): arming, alarm stage and stop reason, flag-off no-op. No simulation."""
import unittest
from unittest import mock

import numpy as np

from trimstack import navigation as nav
from trimstack import part_monitor as pm


def _mission():
    m = nav.Mission.__new__(nav.Mission)
    m.events, m.ms, m.stage = [], 0, 'dest_approach'
    return m


def _tau(vals):
    t = np.zeros(43)
    t[list(pm.TORQUE_COLS)] = vals
    return t


def _joints(q):
    j = np.zeros(43)
    j[list(pm.ENCODER_COLS)] = q
    return j


class PartWatch(unittest.TestCase):
    def _run(self, enabled=True):
        m = _mission()
        with mock.patch.object(pm, 'enabled', lambda: enabled):
            grip = np.array([0.5, 0.5, 0.5, 0.5, 0.5, 0.5, 0.5])
            t = 0.0
            while t < 1.0:                             # reference window: gripping, fingers at rest
                m.part_watch(t, _joints(np.zeros(7)), _tau(grip))
                t += 0.001
            collapse_t = None
            while t < 1.5:                             # fingers closed past the grip, command collapses
                m.part_watch(t, _joints(np.full(7, 0.05)), _tau(np.zeros(7)))
                if m.stage == 'failed' and collapse_t is None:
                    collapse_t = t
                t += 0.001
        return m, collapse_t

    def test_flag_off_is_a_no_op(self):
        m, _ = self._run(enabled=False)
        self.assertEqual(m.stage, 'dest_approach')
        self.assertIsNone(m.part_reason)
        self.assertEqual(m.events, [])

    def test_alarm_fails_the_stage_with_time_and_reason(self):
        m, collapse_t = self._run(enabled=True)
        self.assertIsNotNone(collapse_t)
        self.assertEqual(m.stage, 'failed')
        self.assertIn('part lost at', m.part_reason)
        self.assertIn('part monitor', m.part_reason)
        self.assertTrue(any('part lost' in str(e[1]) for e in m.events))

    def test_no_action_outside_walk_stages(self):
        m = _mission()
        m.stage = 'placement'
        with mock.patch.object(pm, 'enabled', lambda: True):
            for k in range(1500):
                m.part_watch(k * 0.001, _joints(np.full(7, 0.05 if k > 1000 else 0.)), _tau(np.zeros(7) if k > 1000 else np.full(7, .5)))
        self.assertEqual(m.stage, 'placement')
        self.assertIsNone(m.part_reason)


class StopReason(unittest.TestCase):
    def test_failed_walk_stage_gives_the_part_reason(self):
        # carry.tick's stop line reads nav.part_reason for a failed stage (the reason is not in status)
        from trimstack import carry
        with open(carry.__file__) as fh:
            src = fh.read()
        self.assertIn("str(getattr(self.nav, 'part_reason', None) or status.get('reason', ''))", src)


if __name__ == '__main__':
    unittest.main()
