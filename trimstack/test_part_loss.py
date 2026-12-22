"""Tests for the bench part-loss evidence (NOTES 39bj). No simulator."""
import unittest

import numpy as np
from trimstack import part_loss as pl


def _row(t, stage='raise trim', fe=0.058, contact=False):
    return dict(t=t, stage=stage, fing_err=[fe, 0, 0, 0, 0, 0, 0], part_rack=([{'geoms': ['a']}] if contact else []))


class PartLossTests(unittest.TestCase):
    def test_first_contact_label(self):
        rows = [_row(0.001 * i) for i in range(10)] + [_row(0.01, contact=True), _row(0.011, contact=True)]
        self.assertEqual(pl.first_part_rack_contact(rows), (0.01, 'raise trim'))

    def test_no_contact_is_none(self):
        self.assertEqual(pl.first_part_rack_contact([_row(0.1)]), (None, None))

    def test_steady_grip_offset_no_alarm(self):
        rows = [_row(0.001 * i) for i in range(2000)]
        self.assertIsNone(pl.raise_loss_monitor(rows))

    def test_collapse_flags_after_hold(self):
        n_base = pl.BASE_TICKS
        rows = [_row(0.001 * i) for i in range(n_base)]
        rows += [_row(0.001 * (n_base + i), fe=0.0) for i in range(100)]
        m = pl.raise_loss_monitor(rows)
        self.assertIsNotNone(m)
        self.assertEqual(m['reason'], 'part lost or contact (finger error collapsed)')
        self.assertAlmostEqual(m['t_lost'], 0.001 * (n_base + pl.FE_HOLD_TICKS - 1), places=6)

    def test_short_dip_does_not_flag(self):
        n_base = pl.BASE_TICKS
        rows = [_row(0.001 * i) for i in range(n_base)]
        rows += [_row(0.001 * (n_base + i), fe=0.0 if i < pl.FE_HOLD_TICKS - 1 else 0.058) for i in range(60)]
        self.assertIsNone(pl.raise_loss_monitor(rows))

    def test_no_grip_offset_at_baseline_reports_reason(self):
        rows = [_row(0.001 * i, fe=0.0) for i in range(pl.BASE_TICKS + 5)]
        m = pl.raise_loss_monitor(rows)
        self.assertEqual(m['reason'], 'no grip offset at baseline')

    def test_old_rows_without_fields_are_tolerated(self):
        rows = [dict(t=0.001 * i, stage='raise trim') for i in range(pl.BASE_TICKS + 3)]
        self.assertIsNone(pl.raise_loss_monitor(rows))
        self.assertIsNone(pl.first_part_rack_contact(rows)[0])



class PartLostRecordTests(unittest.TestCase):
    def _evid(self, hand_pattern, stage='raise trim', rack=None):
        rack = rack or {}
        return [(0.001 * i, stage, h, int(rack.get(i, 0))) for i, h in enumerate(hand_pattern)]

    def test_hold_to_window_end_is_not_lost(self):
        ev = self._evid([1] * 300)
        r = pl.part_lost_record(ev)
        self.assertFalse(r['lost'])
        self.assertIsNone(r['t_lost'])

    def test_contact_lost_for_gap_is_lost_at_gap_start(self):
        ev = self._evid([1] * 100 + [0] * 120)
        r = pl.part_lost_record(ev)
        self.assertTrue(r['lost'])
        self.assertAlmostEqual(r['t_lost'], 0.001 * 100, places=6)

    def test_short_final_gap_not_lost(self):
        ev = self._evid([1] * 100 + [0] * 10)
        self.assertFalse(pl.part_lost_record(ev)['lost'])

    def test_first_rack_contact_is_reported(self):
        ev = self._evid([1] * 100 + [0] * 60, rack={50: 1})
        self.assertAlmostEqual(pl.part_lost_record(ev)['first_rack_contact'], 0.05, places=6)

    def test_no_evidence_is_none(self):
        self.assertIsNone(pl.part_lost_record([])['lost'])

    def test_no_hand_contact_in_window_is_none(self):
        self.assertIsNone(pl.part_lost_record(self._evid([0] * 200))['lost'])

    def test_insert_stage_ignored(self):
        ev = self._evid([1] * 100, stage='raise trim') + self._evid([0] * 200, stage='insert')
        self.assertFalse(pl.part_lost_record(ev)['lost'])

    def test_insert_loss_is_lost_in_release_window(self):
        # NOTES 39bk task 2: a drop during insertion is inside the window that runs to release
        ev = [(0.001 * i, 'insert', int(i < 100), 0) for i in range(220)]
        self.assertIsNone(pl.part_lost_record(ev)['lost'])                      # pre-insert record: empty window, no evidence
        r = pl.part_lost_record(ev, end_stages=pl.RELEASE_START_STAGES)
        self.assertTrue(r['lost'])
        self.assertAlmostEqual(r['t_lost'], 0.001 * 100, places=6)

    def test_release_start_ends_the_window(self):
        ev = self._evid([1] * 100, stage='insert') + self._evid([0] * 120, stage='release')
        r = pl.part_lost_record(ev, end_stages=pl.RELEASE_START_STAGES)
        self.assertFalse(r['lost'])                                             # the drop is the intended release

    def test_set_down_does_not_end_the_window(self):
        ev = self._evid([1] * 100, stage='insert') + self._evid([0] * 120, stage='set-down')
        self.assertTrue(pl.part_lost_record(ev, end_stages=pl.RELEASE_START_STAGES)['lost'])

    def test_no_window_before_release_is_none(self):
        self.assertIsNone(pl.part_lost_record(self._evid([1] * 50, stage='release'),
                                              end_stages=pl.RELEASE_START_STAGES)['lost'])


class InHandEventsTests(unittest.TestCase):
    def _rows(self, shifts_mm, stage='raise trim'):
        q = [1.0, 0.0, 0.0, 0.0]
        out = []
        for i, s in enumerate(shifts_mm):
            out.append(dict(t=0.001 * i, stage=stage, hand_pos_mm=[0, 0, 0], hand_quat=q,
                            part_pos_mm=[s, 0, 0], part_quat=q, part_rack=[]))
        return out

    def test_shifted_always_recorded_and_lost_only_past_150(self):
        ev = pl.in_hand_events(self._rows([0] * 10 + [75] * 10))
        self.assertAlmostEqual(ev['shifted_max_mm'], 75.0, places=3)
        self.assertFalse(ev['lost'])
        self.assertIsNone(ev['lost_t'])

    def test_lost_past_150(self):
        ev = pl.in_hand_events(self._rows([0] * 5 + [200] * 5))
        self.assertTrue(ev['lost'])
        self.assertAlmostEqual(ev['lost_t'], 0.005, places=6)

    def test_no_raise_stage(self):
        ev = pl.in_hand_events(self._rows([0] * 5, stage='stand'))
        self.assertIsNone(ev['lost'])


class ReviewFixTests(unittest.TestCase):
    def test_drop_in_hold_stage_is_lost(self):
        ev = [(0.001 * i, 'raise trim', 1, 0) for i in range(100)]
        ev += [(0.001 * (100 + i), 'reestimate hold', 0, 0) for i in range(120)]
        self.assertTrue(pl.part_lost_record(ev)['lost'])

    def test_brief_touch_after_long_gap_does_not_clear(self):
        ev = [(0.001 * i, 'raise trim', 1, 0) for i in range(100)]
        ev += [(0.001 * (100 + i), 'raise trim', 0, 0) for i in range(900)]
        ev += [(1.0, 'raise trim', 1, 0)]
        self.assertTrue(pl.part_lost_record(ev)['lost'])

    def test_max_rotation_tracked_separately(self):
        q0 = [1.0, 0.0, 0.0, 0.0]
        q40 = [float(np.cos(np.radians(20))), 0.0, 0.0, float(np.sin(np.radians(20)))]   # 40 deg about z
        rows = [dict(t=0.0, stage='raise trim', hand_pos_mm=[0, 0, 0], hand_quat=q0, part_pos_mm=[0, 0, 0], part_quat=q0, part_rack=[]),
                dict(t=0.001, stage='raise trim', hand_pos_mm=[0, 0, 0], hand_quat=q0, part_pos_mm=[10, 0, 0], part_quat=q0, part_rack=[]),
                dict(t=0.002, stage='raise trim', hand_pos_mm=[0, 0, 0], hand_quat=q0, part_pos_mm=[9, 0, 0], part_quat=q40, part_rack=[])]
        ev = pl.in_hand_events(rows)
        self.assertAlmostEqual(ev['shifted_max_deg'], 40.0, places=3)
        self.assertAlmostEqual(ev['shifted_deg_t'], 0.002, places=6)
        self.assertAlmostEqual(ev['shifted_t'], 0.001, places=6)

    def test_limp_ends_the_pre_release_range(self):
        q = [1.0, 0.0, 0.0, 0.0]
        rows = [dict(t=0.0, stage='raise trim', hand_pos_mm=[0, 0, 0], hand_quat=q, part_pos_mm=[0, 0, 0], part_quat=q, part_rack=[]),
                dict(t=0.001, stage='limp', hand_pos_mm=[0, 0, 0], hand_quat=q, part_pos_mm=[0, 0, 0], part_quat=q, part_rack=[]),
                dict(t=0.002, stage='hold', hand_pos_mm=[0, 0, 0], hand_quat=q, part_pos_mm=[300, 0, 0], part_quat=q, part_rack=[])]
        ev = pl.in_hand_events(rows)
        self.assertFalse(ev['lost'])
        self.assertAlmostEqual(ev['release_t'], 0.001, places=6)


if __name__ == '__main__':
    unittest.main()
