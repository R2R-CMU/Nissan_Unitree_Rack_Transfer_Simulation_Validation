"""Tests for the stand-off raise and step in (NOTES 39bl, insert_bench --standoff-raise). No simulator: the walk is driven by fakes."""
import unittest
from types import SimpleNamespace

import numpy as np

from trimstack import insert_bench as ib
from trimstack import part_loss as pl


class _Skill:
    """Fake of the stand's navigation skill: walk_hold starts a walk; the script sets the mode after n chunks (see _bench)."""
    def __init__(self):
        self.mode = 'idle'
        self.result = None
        self.p = np.zeros(2)
        self.yaw_u = 0.1
        self.prim = None
        self.walk_calls = []

    def walk_hold(self, distance, heading, speed=None):
        self.walk_calls.append((float(distance), float(heading), float(speed)))
        self.mode = 'moving'
        self.prim = dict(kind='walk_hold')


class _Legs:
    def __init__(self, skill):
        self.nav = SimpleNamespace(skill=skill, stage='stand_test')
        self.abort = None
        self.hold_tq = None
        self.holds = 0

    def switch_to_hold(self, d):
        self.holds += 1
        self.hold_tq = np.zeros(43)


def _bench(skill, chunk_hook):
    b = ib.Bench.__new__(ib.Bench)
    b.d = SimpleNamespace(time=1.0, qpos=np.zeros(50))
    b.stand = _Legs(skill)
    b.standoff = dict(walk=None)
    b.standoff_abort = None
    b.calls = []

    def fake_run(name, seconds, angles, ff, times, poses):
        b.calls.append(name)
        b.d.time += seconds
        chunk_hook(b, skill, len(b.calls))
    b.run = fake_run
    return b


ANG = np.zeros((4, 43))
FF = np.zeros((4, 43))


class WalkInTests(unittest.TestCase):
    def test_walk_is_nominal_plus_margin_heading_held_and_done(self):
        sk = _Skill()
        def hook(b, s, n):
            if n >= 3:
                s.mode = 'done'
        b = _bench(sk, hook)
        b.walk_in(0.075, ANG, FF, [], [])
        self.assertEqual(sk.walk_calls, [(0.075 + ib.STANDOFF_WALK_STOP_M, 0.1, 0.28)])
        self.assertAlmostEqual(ib.STANDOFF_WALK_SPEED, 0.28)
        self.assertEqual(b.standoff['walk']['status'], 'done')
        self.assertEqual(b.stand.holds, 0)
        self.assertTrue(all(c == 'step-in' for c in b.calls))

    def test_skill_failure_stops_with_zero_twist_and_no_static_hold(self):
        sk = _Skill()
        def hook(b, s, n):
            if n == 2:
                s.mode = 'failed'
        b = _bench(sk, hook)
        b.walk_in(0.075, ANG, FF, [], [])
        self.assertEqual(b.standoff['walk']['status'], 'failed')
        self.assertEqual(b.stand.holds, 0)
        self.assertEqual(sk.mode, 'done')
        self.assertIsNone(sk.prim)

    def test_navigation_stage_leaving_stand_is_failure(self):
        sk = _Skill()
        def hook(b, s, n):
            if n == 1:
                b.stand.nav.stage = 'failed'
        b = _bench(sk, hook)
        b.walk_in(0.075, ANG, FF, [], [])
        self.assertEqual(b.standoff['walk']['status'], 'failed')
        self.assertEqual(b.stand.holds, 0)

    def test_monitor_abort_stops_walk_with_zero_twist(self):
        sk = _Skill()
        def hook(b, s, n):
            if n == 2:
                b.standoff_abort = dict(kind='part loss monitor')
        b = _bench(sk, hook)
        b.walk_in(0.075, ANG, FF, [], [])
        self.assertEqual(b.standoff['walk']['status'], 'monitor abort')
        self.assertEqual(b.stand.holds, 0)
        self.assertEqual(sk.mode, 'done')
        self.assertEqual(len(b.calls), 2)

    def test_timeout_stops_with_zero_twist(self):
        sk = _Skill()
        b = _bench(sk, lambda b_, s, n: None)
        b.run = lambda name, seconds, a, f, t, p, _b=b: (setattr(_b.d, 'time', _b.d.time + seconds), _b.calls.append(name))
        b.walk_in(0.075, ANG, FF, [], [])
        self.assertEqual(b.standoff['walk']['status'], 'timeout')
        self.assertEqual(b.stand.holds, 0)
        self.assertEqual(sk.mode, 'done')

    def test_abort_before_the_step_does_not_walk(self):
        sk = _Skill()
        b = _bench(sk, lambda b_, s, n: None)
        b.standoff_abort = dict(kind='part loss monitor')
        b.walk_in(0.075, ANG, FF, [], [])
        self.assertEqual(sk.walk_calls, [])
        self.assertEqual(b.calls, [])
        self.assertEqual(b.stand.holds, 0)


class SegmentTests(unittest.TestCase):
    def test_cut_after_raise_then_step_then_hold(self):
        raise_seg = ('raise trim', 3.3, np.arange(40 * 43, dtype=float).reshape(40, 43), np.zeros((40, 43)))
        plan = [raise_seg, ('align at mouth', 1.0, ANG, FF), ('insert', 2.0, ANG, FF)]
        segs = ib.standoff_segments(SimpleNamespace(standoff=None), plan, 0.075)
        self.assertEqual([s[0] for s in segs], ['raise trim', 'walk-in', 'step hold'])
        self.assertEqual(segs[1][1], 0.075)
        np.testing.assert_allclose(segs[1][2], raise_seg[2][-1:])
        self.assertEqual(segs[2][1], ib.STANDOFF_HOLD_S)

    def test_plan_must_start_with_raise(self):
        with self.assertRaises(ValueError):
            ib.standoff_segments(SimpleNamespace(standoff=None), [('align at mouth', 1.0, ANG, FF)], 0.075)


class LiveMonitorTests(unittest.TestCase):
    def _seq(self, fe_list, stage='raise trim'):
        return [dict(t=0.001 * i, stage=stage, fing_err=[v, 0, 0, 0, 0, 0, 0]) for i, v in enumerate(fe_list)]

    def test_matches_replay_on_collapse(self):
        fe = [0.058] * pl.BASE_TICKS + [0.0] * 100
        rows = self._seq(fe)
        replay = pl.raise_loss_monitor(rows)
        mon = pl.LiveLossMonitor()
        trips = [i for i, v in enumerate(fe) if mon.update('raise trim', v, 0.001 * i)]
        self.assertIsNotNone(replay)
        self.assertEqual(len(trips), 1)
        self.assertEqual(trips[0], replay['idx'])

    def test_steady_offset_no_trip(self):
        mon = pl.LiveLossMonitor()
        self.assertFalse(any(mon.update('raise trim', 0.058, 0.001 * i) for i in range(2000)))
        self.assertTrue(mon.active)

    def test_no_grip_offset_inactive(self):
        mon = pl.LiveLossMonitor()
        self.assertFalse(any(mon.update('raise trim', 0.0, 0.001 * i) for i in range(1000)))
        self.assertFalse(mon.active)
        self.assertEqual(mon.inactive_reason, 'no grip offset at baseline')

    def test_trip_once_and_keeps_later_stages_out_of_baseline(self):
        mon = pl.LiveLossMonitor()
        for i in range(pl.BASE_TICKS):
            mon.update('raise trim', 0.058, 0.001 * i)
        trips = [mon.update('step-in', 0.0, 1.0 + 0.001 * i) for i in range(50)]
        self.assertEqual(sum(trips), 1)


class GripStageTests(unittest.TestCase):
    def test_default_stages_unchanged(self):
        self.assertEqual(ib.grip_command_weight('raise trim', 0.), 1.)
        self.assertEqual(ib.grip_command_weight('free settle', 0.), 0.)
        self.assertEqual(ib.grip_command_weight('settle', 0.), 0.)
        self.assertEqual(ib.grip_command_weight('release', 0.), 1.)

    def test_standoff_walk_keeps_the_closed_grip(self):
        for name in ib.STANDOFF_STAGES:
            self.assertEqual(ib.grip_command_weight(name, 0.5), 1.)


class SummaryTests(unittest.TestCase):
    def test_summary_on_synthetic_rows(self):
        rows = []
        for i in range(6):
            base = [-0.525 + 0.01 * i, 0.0725, 0.78, 1., 0., 0., 0.]
            stage = 'raise trim' if i < 2 else ('step-in' if i < 4 else 'step hold')
            rows.append(dict(t=0.01 * i, stage=stage, base=base, odo=[0.01 * i, 0., 0., 0.78, 0], q=[0.] * 43))
        bench = SimpleNamespace(standoff_log=rows, standoff=dict(M=0.075, walk=dict(status='done'),
                                                                 dmin_part_rack_mm=dict(mm=20., t=0.02, stage='raise trim')),
                                loss_mon=None, standoff_abort=None, rack_log=None, hp_evid=[])
        out = ib.standoff_summary(bench)
        self.assertEqual(out['walk']['status'], 'done')
        self.assertAlmostEqual(out['base_error_vs_present_stand_end']['dx_mm'], 1e3 * (-0.525 + 0.05 + 0.45), places=2)
        self.assertEqual(out['monitor']['t_lost'], None)


class ParserTests(unittest.TestCase):
    def test_standoff_needs_stop_after(self):
        with self.assertRaises(SystemExit):
            ib.main(['--standoff-raise', '0.075', '--out', 'scratch-out'])

    def test_stop_after_needs_standoff(self):
        with self.assertRaises(SystemExit):
            ib.main(['--stop-after', 'step-in', '--out', 'scratch-out'])

    def test_standoff_needs_milestone_gate(self):
        with self.assertRaises(SystemExit):
            ib.main(['--standoff-raise', '0.075', '--stop-after', 'step-in', '--mode', 'push', '--out', 'scratch-out'])

    def test_standoff_refuses_offsets(self):
        with self.assertRaises(SystemExit):
            ib.main(['--standoff-raise', '0.075', '--stop-after', 'step-in', '--milestone', '--mode', 'insert', '--stand', 'gate',
                     '--offset-range-m', '0.01', '--out', 'scratch-out'])


if __name__ == '__main__':
    unittest.main()
