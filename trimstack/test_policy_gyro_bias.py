"""Mission-level tests of the leg-chain gyro bias hook, with stubs (no simulator, no order or library).
Mission is built with __new__ and the attributes the hook and tick read are set by hand."""
import types
import unittest
from unittest import mock

import numpy as np

from . import policy as P


class _Pick:
    def __init__(self):
        self.imu = np.array([1.0, 0.0, 0.0, 0.0])
        self.root = None
        self.info = {}
        self.calls = 0

    def tick(self, obs):
        self.calls += 1
        return ('cmd', 'phase', 0.0, '', None)


class _Est:
    """scripted estimator: results is a list of dicts returned by estimate() in order"""
    def __init__(self, results):
        self.results = list(results); self.pushed = 0; self.estimates = 0

    def push(self, joints, gyro):
        self.pushed += 1

    def estimate(self):
        self.estimates += 1
        return self.results.pop(0) if self.results else dict(ok=False, reason='window not full', bias=None)


def _mission(glb=None):
    m = P.Mission.__new__(P.Mission)
    m.last_tick = None; m.last_image = None; m.last_tick = None
    m.carry = None; m.transfer = None; m.approach = None
    m.pick = _Pick()
    m._glb = glb; m._glb_bias = None; m._glb_n = 0; m._glb_frozen = False; m.glb_events = []
    m._glb_last_ok = None; m._glb_q0 = None; m._glb_raw = []
    m._glb_wins = []; m._glb_status = None; m._glb_dropped = []; m._glb_state = None
    return m


def _obs(t, gyro=(0.0, 0.0, 0.0)):
    return types.SimpleNamespace(t=t, joints=np.zeros(43), gyro=np.asarray(gyro, float), frame_s=None, rgb=None, depth=None)


class FlagOffTests(unittest.TestCase):
    def test_flag_off_never_calls_the_bias_module(self):
        m = _mission(glb=None)
        with mock.patch.object(P.Mission, '_glb_step', side_effect=AssertionError('called with the flag off')), \
             mock.patch.object(P, 'validate', lambda *a, **k: None):
            out = m.tick(_obs(0.1))
        self.assertEqual(out[0], 'cmd')
        self.assertEqual(m.pick.calls, 1)

    def test_flag_off_seed_is_the_pick_attitude_object(self):
        m = _mission(glb=None)
        self.assertIs(m._glb_seed(), m.pick.imu)


class _Carry:
    """stub Carry: records its creation, returns an empty packet"""
    made = []

    def __init__(self, nav, pick, imu, root, source, t, **kw):
        self.imu = np.array(imu, float); self.t_hold = float(t) - 1.0; self.events = []
        self.dock_pending = None; self.wrist_out = False; self.phase = 'posture'; _Carry.made.append(self)

    def tick(self, obs):
        self.received_gyro = np.array(obs.gyro, float)
        return ('carry_cmd', 'carry', 0.0, '', None)


class _Done:
    done = True


class TransferTests(unittest.TestCase):
    """flag on: the Mission.tick path through Carry creation (stub Carry, stub pick), with nonzero gyro over two samples"""

    def test_carry_creation_freezes_seeds_routes_events_and_feeds_the_carry(self):
        bias = np.array([0.0, 0.0, 0.01])
        m = _mission(_Est([dict(ok=True, reason='', bias=bias, se=np.full(3, 1e-4))]))
        m.transfer = True
        m.pick.pick = _Done()
        m.pick.tick = lambda obs: ('cmd', 'hold', 0.0, P.HOLD_REASON_TRANSFER, None)
        m.source = 'S'; m.order_public = None; m.dock_inhand = None; m.nav = None
        _Carry.made = []
        g = (0.0, 0.0, 0.2)
        with mock.patch.object(P, 'validate', lambda *a, **k: None), mock.patch('trimstack.carry.Carry', _Carry):
            m._glb_n = 99                                   # the first sample runs the estimate: window valid at t=1.0
            m._glb_step(_obs(1.0, gyro=g))                  # pre-carry sample, bias applied
            m._glb_n = 0
            out = m.tick(_obs(2.0, gyro=g))                 # the carry starts here
        self.assertEqual(len(_Carry.made), 1)
        carry = _Carry.made[0]
        self.assertTrue(m._glb_frozen)
        # the carry tick sends the events under the 'carry' key (engine routes it to the carry log)
        packet = out[4]
        self.assertIn('carry', packet)
        sent = packet['carry']['gyro_bias_events']
        self.assertTrue(any('SINGLE WINDOW' in e[1] for e in sent))
        self.assertTrue(any('frozen at carry start' in e[1] for e in sent))
        # Carry events are re-based to its hold time (t_hold = 1.0 here)
        self.assertTrue(any(e[0] == 0.0 and 'SINGLE WINDOW' in e[1] for e in carry.events))
        # the seed: the pick attitude integrated from raw samples over 1 s with (gyro - frozen bias), one source
        expected_rate = 0.2 - 0.01
        # the gyro the Carry receives on its first tick is the corrected one (the hook runs before the carry)
        np.testing.assert_allclose(carry.received_gyro, [0.0, 0.0, expected_rate], atol=1e-12)
        np.testing.assert_allclose(2 * np.arctan2(carry.imu[3], carry.imu[0]), expected_rate * 1.0, atol=1e-9)


class FlagOnTests(unittest.TestCase):
    def test_valid_window_is_applied_and_named(self):
        bias = np.array([0.001, -0.002, 0.0005])
        m = _mission(_Est([dict(ok=True, reason='', bias=bias, se=np.full(3, 1e-4))]))
        m._glb_n = 99                                   # the next push makes the estimate tick
        out = m._glb_step(_obs(2.0, gyro=(0.1, 0.1, 0.1)))
        np.testing.assert_allclose(out.gyro, np.array([0.1, 0.1, 0.1]) - bias)
        self.assertTrue(any('SINGLE WINDOW' in e[1] for e in m.glb_events))

    def test_refusal_is_named_and_raw_gyro_passes(self):
        m = _mission(_Est([dict(ok=False, reason='leg joints moving (slope 0.1 deg/s)', bias=None)]))
        m._glb_n = 99
        g = np.array([0.1, 0.0, 0.0])
        out = m._glb_step(_obs(3.0, gyro=g))
        np.testing.assert_array_equal(out.gyro, g)
        self.assertTrue(any(e[1] == 'gyro bias window refused: leg joints moving (slope 0.1 deg/s)' for e in m.glb_events))

    def test_no_valid_window_at_carry_start_is_named_and_not_corrected(self):
        m = _mission(_Est([]))
        m._glb_freeze(18.0)
        self.assertTrue(m._glb_frozen)
        self.assertTrue(any('NO VALID WINDOW' in e[1] for e in m.glb_events))
        self.assertIs(m._glb_seed(), m.pick.imu)
        g = np.array([0.2, 0.0, 0.0])
        out = m._glb_step(_obs(18.5, gyro=g))
        np.testing.assert_array_equal(out.gyro, g)

    def test_freeze_stops_estimation_and_fixes_the_single_source(self):
        bias = np.array([0.002, 0.0, 0.0])
        est = _Est([dict(ok=True, reason='', bias=bias, se=np.full(3, 1e-4)), dict(ok=True, reason='', bias=bias * 9, se=np.full(3, 1e-4))])
        m = _mission(est)
        m._glb_n = 99
        m._glb_step(_obs(2.0))                          # first valid window: bias
        m._glb_freeze(18.0)
        before = est.estimates
        m._glb_n = 99
        out = m._glb_step(_obs(18.1, gyro=(0.1, 0.0, 0.0)))
        self.assertEqual(est.estimates, before)         # no estimate after the freeze
        np.testing.assert_allclose(out.gyro, np.array([0.1, 0.0, 0.0]) - bias)   # the frozen bias, not the later one

    def test_seed_uses_the_frozen_bias(self):
        bias = np.array([0.0, 0.0, 0.05])
        m = _mission(_Est([]))
        m._glb_bias = bias; m._glb_frozen = True
        m._glb_q0 = np.array([1.0, 0.0, 0.0, 0.0])
        m._glb_raw = [(0.0, np.zeros(3)), (0.001, np.array([0.0, 0.0, 0.2])), (0.002, np.array([0.0, 0.0, 0.2]))]
        q = m._glb_seed()
        self.assertFalse(np.allclose(q, m._glb_q0))
        # integrating (gyro - bias) with the same dt: the z rotation rate is 0.15 rad/s, not 0.2
        self.assertAlmostEqual(2 * np.arctan2(q[3], q[0]), 2 * 0.15 * 0.001, places=9)


if __name__ == '__main__':
    unittest.main()


class RouteTests(unittest.TestCase):
    """decide() routes through the policy: the filter when no window passes its own limit, the single window as soon as one does."""
    def _step(self, m, t, est_results):
        m._glb_n = 99
        return m._glb_step(_obs(t))

    def test_filter_route_when_no_window_passes_and_freeze_names_it(self):
        big = np.full(3, np.radians(0.021))                       # above SE_MAX: no window passes alone
        res = [dict(ok=True, reason='', bias=np.radians([0.10, 0.10, 0.10]), se=big) for _ in range(3)]
        m = _mission(_Est(res))
        for t in (2.0, 4.0, 6.0):
            self._step(m, t, None)
        self.assertEqual(m._glb_state['route'], 'filter')
        m._glb_freeze(18.0)
        txt = [e[1] for e in m.glb_events if 'frozen at carry start' in e[1]]
        self.assertEqual(len(txt), 1)
        self.assertIn('FILTER', txt[0])
        self.assertIn('expected heading error', txt[0])
        self.assertIn('windows used', txt[0])
        self.assertIn('[2.0, 4.0, 6.0]', txt[0])

    def test_switch_to_single_window_as_soon_as_one_passes(self):
        big = np.full(3, np.radians(0.021)); small = np.full(3, 1e-4)
        ok_bias = np.radians([0.05, 0.05, 0.05])
        res = [dict(ok=True, reason='', bias=np.radians([0.10, 0.10, 0.10]), se=big),
               dict(ok=True, reason='', bias=np.radians([0.10, 0.10, 0.10]), se=big),
               dict(ok=True, reason='', bias=ok_bias, se=small)]
        m = _mission(_Est(res))
        for t in (2.0, 4.0, 6.0):
            self._step(m, t, None)
        self.assertEqual(m._glb_state['route'], 'single')
        self.assertTrue(np.allclose(m._glb_bias, ok_bias))
        self.assertTrue(any('SINGLE WINDOW' in e[1] for e in m.glb_events))
        m._glb_freeze(18.0)
        self.assertTrue(any('frozen at carry start: SINGLE WINDOW' in e[1] for e in m.glb_events))
