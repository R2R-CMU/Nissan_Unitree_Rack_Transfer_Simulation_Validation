"""TRIM_ONE_CONTROLLER (default off): one SONIC instance from the leg-2 walk through the destination approach and the dock hold.

Closed-loop tests run the real networks (TRIM_MODELS must point at the SONIC weights; otherwise the closed-loop tests
are reported as skipped, i.e. NOT tested). No sensor or truth input is added: the plant feeds joints, rates, gyro and
specific force only."""
import json
import os
import subprocess
import sys
import unittest
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent.parent
HARNESS = str(HERE / 'trimstack' / 'one_controller_harness.py')
WEIGHTS = os.environ.get('TRIM_MODELS', '')


class FlagDefault(unittest.TestCase):
    def test_default_is_off(self):
        env = {k: v for k, v in os.environ.items() if k != 'TRIM_ONE_CONTROLLER'}
        code = 'import trimstack.navigation as n; print(n.ONE_CONTROLLER)'
        out = subprocess.run([sys.executable, '-B', '-c', code], cwd=str(HERE), env=env, capture_output=True, text=True)
        self.assertEqual(out.stdout.strip(), 'False', out.stderr[-400:])


class ShareOffIsFresh(unittest.TestCase):
    """Off path: construction without a shared job builds its own network (identical to the base code)."""

    @unittest.skipUnless(WEIGHTS and os.environ.get('TRIM_ROOT'), 'TRIM_MODELS and TRIM_ROOT not set: not tested')
    def test_fresh_job_owns_its_network(self):
        from trimstack.locomotion import LocoSkill
        sk = LocoSkill(os.environ['TRIM_ROOT'], WEIGHTS)
        self.assertIs(sk.job.network, sk.network)
        self.assertEqual(sk.job.data.qpos.shape, (50,))


@unittest.skipUnless(WEIGHTS and os.environ.get('TRIM_ROOT'), 'TRIM_MODELS and TRIM_ROOT not set: closed-loop tests not run')
class ClosedLoopHandover(unittest.TestCase):
    """Runs the offline handover harness (same plant and walker as the registered check) for one flag value."""

    def _run(self, flag, tag):
        out = Path(os.environ.get('TMPDIR', '/tmp')) / ('one_ctrl_%s_%d.json' % (tag, os.getpid()))
        env = dict(os.environ, TRIM_ONE_CONTROLLER=flag, PYTHONPATH=str(HERE), OMP_NUM_THREADS='2')
        subprocess.run([sys.executable, '-B', HARNESS, str(out)], env=env, check=True, timeout=900)
        return json.loads(out.read_text())

    def test_same_instance_through_the_handover(self):
        r = self._run('1', 'on')
        ident = r['ident']
        self.assertNotIn('fail_at_ms', ident, ident.get('fail_reason'))
        self.assertEqual(ident['dest_net'], ident['before']['net'])
        self.assertEqual(ident['dest_tracker'], ident['before']['id'])
        self.assertFalse(ident.get('docked_fail'), 'docked hold failed')
        self.assertGreater(ident['docked_min_leg_abs_max'], 0.0, 'docked hold returned zero leg torque')
        self.assertEqual(ident['after']['net'], ident['before']['net'])
        self.assertEqual(ident['dest_hist0'], ident['before']['hist'], 'tracker history reset at the handover')
        self.assertEqual(ident['dest_plans0'], ident['before']['plans'], 'reference plans reset at the handover')
        self.assertGreater(ident['after']['plans'], ident['before']['plans'])

    def test_no_one_tick_step_above_normal_walking(self):
        r = self._run('1', 'on')
        self.assertIsNotNone(r['handover_window_max'])
        self.assertLessEqual(r['handover_window_max'], r['walk_p999'],
                             'largest leg step in the 300 ms after the handover %.2f above the walking 99.9%% value %.2f N m'
                             % (r['handover_window_max'], r['walk_p999']))


@unittest.skipUnless(WEIGHTS and os.environ.get('TRIM_ROOT'), 'TRIM_MODELS and TRIM_ROOT not set: not tested')
class TransferPath(unittest.TestCase):
    """The carry's mission (TransferMission) with the flag on: start -> destination -> stand share one SONIC job."""

    def test_transfer_mission_shares_one_instance(self):
        from unittest import mock
        from trimstack import navigation as nav
        from trimstack.carry import TransferMission
        from trimstack.approach import start_qpos
        root = os.environ['TRIM_ROOT']
        with mock.patch.object(nav, 'ONE_CONTROLLER', True):
            m = TransferMission(root, WEIGHTS)
            q = start_qpos(root)
            m.start(np.array([1., 0., 0., 0.]), 1.45, 1.2725, 1.45, q[7:50].copy())
            job0 = m.skill.job
            net0 = m.skill.network
            for k in range(50):                      # commands before the handover: the reference and history now exist
                net0.command(np.zeros(3))
            ref0, plans0, hist0 = net0.reference, net0.plans, len(net0.tracker.history)
            self.assertIsNotNone(ref0)
            m._start_dest()
            self.assertIs(m.dest.network, net0)
            self.assertIs(m.dest.job, job0)
            self.assertIs(m.dest.network.reference, ref0, 'reference reset at the destination handover')
            self.assertEqual(len(m.dest.network.tracker.history), hist0)
            self.assertEqual(m.dest.network.plans, plans0)
            # a later stand (the carry's stand) reuses the instance and keeps the gyro attitude, not the estimate
            other = np.array([0.9, 0.1, 0.2, 0.3]); other /= np.linalg.norm(other)
            m._new_skill(other, -1.45, 1.2725, 1.45, 0.05, q[7:50].copy())
            self.assertIs(m.skill.network, net0)
            self.assertIs(m.skill.job, job0)
            self.assertIs(m.skill.network.reference, ref0)
            self.assertTrue(np.allclose(m.skill.quat, job0.data.qpos[3:7]))
            self.assertFalse(np.allclose(m.skill.quat, other))


class RestRuleSettles(unittest.TestCase):
    """TRIM_ONE_NEW B rule: a second settle (new brake) must not reuse the first rest, and a call gap restarts the rule."""

    def _dest(self):
        from trimstack.navigation import DestApproach
        d = object.__new__(DestApproach)
        d.retry_log, d.reason, d.t, d.halt = [], None, 0.0, 0.0
        return d

    def test_second_settle_needs_its_own_rest(self):
        d = self._dest()
        for k in range(0, 350):                       # first settle: quiet 3.5 s, rest declared
            d.t = k * 0.01
            d._rest_done(_Obs(0.0, 0.0), 0.0)
        self.assertIsNotNone(d._rest_ok_t)
        d.halt = 10.0                                 # new brake (retry): the old rest must not carry over
        d.t = 10.0
        self.assertFalse(d._rest_done(_Obs(0.0, 0.0), 0.0))
        self.assertIsNone(d._rest_ok_t)
        t_rest = None
        for k in range(0, 300):
            d.t = 10.0 + k * 0.01
            if d._rest_done(_Obs(0.0, 0.0), 0.0):
                t_rest = d.t
                break
        self.assertIsNotNone(t_rest)
        self.assertGreaterEqual(t_rest - 10.0, 2.9)    # its own 3 s heading coverage

    def test_call_gap_restarts_the_rule(self):
        d = self._dest()
        for k in range(0, 350):
            d.t = k * 0.01
            d._rest_done(_Obs(0.0, 0.0), 0.0)
        d.t = 3.5 + 0.5                               # 0.5 s with no calls (another phase owned the ticks)
        self.assertFalse(d._rest_done(_Obs(0.0, 0.0), 0.0))
        self.assertIsNone(d._rest_ok_t)


@unittest.skipUnless(WEIGHTS and os.environ.get('TRIM_ROOT'), 'TRIM_MODELS and TRIM_ROOT not set: not tested')
class StandPath(unittest.TestCase):
    """A (TRIM_ONE_CONTROLLER): approach, level-gate stand and placement stand use one controller object with its history."""

    def test_level_gate_and_placement_stands_share_the_controller(self):
        from unittest import mock
        from trimstack import navigation as nav
        from trimstack.carry import TransferMission
        from trimstack.approach import start_qpos
        root = os.environ['TRIM_ROOT']
        with mock.patch.object(nav, 'ONE_CONTROLLER', True):
            m = TransferMission(root, WEIGHTS)
            q = start_qpos(root)
            m.start(np.array([1., 0., 0., 0.]), 1.45, 1.2725, 1.45, q[7:50].copy())
            job0, net0 = m.skill.job, m.skill.network
            for k in range(50):
                net0.command(np.zeros(3))
            m._start_dest()
            hist0 = len(m.dest.network.tracker.history)
            # level-gate stand (carry.py level-gate path) and placement stand (_start_stand) both call nav._new_skill
            for _ in range(2):
                m._new_skill(np.array([0.9, 0.1, 0.2, 0.3]) / np.linalg.norm([0.9, 0.1, 0.2, 0.3]), -1.45, 1.2725, 1.45, 0.0,
                             q[7:50].copy())
                self.assertIs(m.skill.job, job0)
                self.assertIs(m.skill.network, net0)
                self.assertEqual(len(m.skill.network.tracker.history), hist0)


class _Obs:
    def __init__(self, rate, gyro):
        self.rates = np.full(43, rate, float)
        self.gyro = np.array([gyro, 0., 0.], float)


class RestRule(unittest.TestCase):
    """TRIM_ONE_NEW B rule, unit level: rest for 1 s (rates and gyro quiet, heading within 0.3 deg over 3 s), 10 s limit."""

    def _dest(self):
        from trimstack.navigation import DestApproach
        d = object.__new__(DestApproach)
        d.retry_log, d.reason, d.t, d.halt = [], None, 0.0, 0.0
        return d

    def test_rest_reached_after_one_second_quiet_and_steady_heading(self):
        from trimstack import navigation as nav
        self.assertFalse(nav.ONE_NEW)                       # default off
        d = self._dest()
        done = []
        for k in range(0, 1200):                            # 12 s at 100 Hz, quiet, heading steady
            d.t = k * 0.01
            done.append(d._rest_done(_Obs(0.0, 0.0), 0.05))
        first = done.index(True)
        self.assertTrue(2.9 <= first * 0.01 <= 3.1, first * 0.01)   # heading history covers 3 s
        self.assertIsNone(d.reason)
        self.assertTrue(any(e.get('event') == 'rest reached' for e in d.retry_log))

    def test_heading_drift_blocks_rest(self):
        d = self._dest()
        out = None
        for k in range(0, 600):                             # 6 s quiet, heading drifting 0.2 deg per second
            d.t = k * 0.01
            out = d._rest_done(_Obs(0.0, 0.0), np.radians(0.2 * d.t))
        self.assertFalse(out)
        self.assertIsNone(d.reason)

    def test_no_rest_sets_no_reason_the_settle_timeout_decides(self):
        # TRIM_ONE_NEW (a): the rest timer never ends the approach; the settle timeout (2.5 s after the brake) does.
        d = self._dest()
        for k in range(0, 1100):                            # 11 s moving
            d.t = k * 0.01
            r = d._rest_done(_Obs(0.5, 0.0), 0.0)
        self.assertFalse(r)
        self.assertIsNone(d.reason)


if __name__ == '__main__':
    unittest.main()
