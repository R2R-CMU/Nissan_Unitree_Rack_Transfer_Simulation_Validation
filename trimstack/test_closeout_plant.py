"""TRIM_ONE_CLOSEOUT: the real DestApproach._co_tick and co_fit_accept driven by a small kinematic plant.
Policy-side inputs only (fits, rates, gyro, joints). The plant: walking moves the range by vx*dt; a brake stops the
base after a drop (metres); quiet rates when the base is still. Stub object, no simulator."""
import types
import unittest
from unittest import mock

import numpy as np

from trimstack import closeout as C
from trimstack import navigation as nav

DT = 0.1


class Stub:
    """The attributes _co_tick, co_fit_accept and co_record_command read and write."""

    def __init__(self):
        self.goal = np.array([-0.38, 0.02])
        self.CREEP_VX = 0.28
        self.reason = ''              # Approach.__init__ sets '' (not None): the close-out must treat it as no reason
        self.halt = None
        self.stage = 'approach'
        self.brake_hold_set = False
        self.dock_rest = False
        self.began = False
        self.t = 0.5
        self.range = 1.0
        self.y = 0.02
        self.network = types.SimpleNamespace(heading_hold=None)
        self._co_hist, self._co_last_t, self._co_yaw = [], None, 0.0

    def _one_approach_twist(self, yaw):
        return np.array([self.CREEP_VX, 0.0, 0.0])

    def _one_hold_value(self):
        return 0.0

    def _begin_transition(self):
        self.began = True
        self.stage = 'transition'


def obs(moving, waist=(0.0, 0.0, 0.0), frame_s=0.0):
    joints = np.zeros(43)
    joints[12:15] = waist
    rates = np.full(43, 1.0 if moving else 0.0)
    return types.SimpleNamespace(rates=rates, gyro=np.zeros(3), joints=joints, frame_s=frame_s)


def run(stop_drops, start=0.80, ticks=400, waist=(0.0, 0.0, 0.0), no_fit=False, lat=0.02):
    """Walk from start, brake at each brake, stop after the next drop from the list (last value repeats).
    Returns (stub, actions)."""
    s = Stub()
    s.range = start
    drops = list(stop_drops)
    d_left, prev_halt, moving_after_brake = 0.0, None, False
    actions = []
    walk_v = 0.0
    for k in range(ticks):
        s.t = 0.5 + k * DT
        if s.reason or s.began:              # '' is no reason
            break
        # plant: the walk moves at the last commanded speed; a brake (halt set) moves the base by the drop, then stops
        if s.halt is not None and prev_halt is None:
            d_left = drops.pop(0) if len(drops) > 1 else drops[0]
        prev_halt = s.halt
        if s.halt is not None and d_left > 0:
            step = min(d_left, 0.28 * DT)
            s.range -= step
            d_left -= step
            moving = True
        elif s.halt is None and walk_v > 0:
            s.range -= walk_v * DT
            moving = True
        else:
            moving = False
        o = obs(moving, waist=waist, frame_s=s.t)     # frame at the current time: age correction is a no-op here
        if not no_fit:
            nav.co_fit_accept(s, o, s.range, lat, bias=0.0, edge=-0.17)   # stationary edge in the pelvis frame
        else:
            s._co_fit_now = False
        twist = nav.DestApproach._co_tick(s, o, 0.0)
        nav.co_record_command(s, twist)
        walk_v = float(twist[0])
        actions.append((round(s.t, 2), round(s.range, 3), tuple(np.round(twist, 3)), s.stage, s.reason))
        if s.halt is None:
            prev_halt = None
    return s, actions


class CloseoutPlant(unittest.TestCase):
    def setUp(self):
        p = mock.patch.object(C, 'PULSE_TABLE', [(0.28, 1.0, 0.30, 0.03)])     # a measured row (test only)
        p.start()
        self.addCleanup(p.stop)

    def test_short_stop_without_a_measured_pulse_holds_step_too_small(self):
        with mock.patch.object(C, 'PULSE_TABLE', []):
            s, _ = run([0.0, 0.0])                 # rest 0.49 (above the band at lateral 0.02): a step is needed
        self.assertFalse(s.began)
        self.assertEqual(s.reason, 'Close-out hold: step_too_small')

    def test_short_stop_one_step_in_then_window(self):
        s, _ = run([0.0, 0.0, 0.0])         # brake near 0.51, rest 0.49 (above the band), one step-in into the band
        self.assertTrue(s.began, s.reason)
        self.assertFalse(s.reason)
        # the first-stop aim is the band centre at the lateral (0.43 at 0.02, 2026-12-23): the same stop may need a second
        # step-in; the budget (MAX_STEP_INS) allows two
        self.assertIn(s._co_st.step_ins, (1, 2))
        self.assertAlmostEqual(s._co_st.goal_range, 0.38)

    def test_short_stop_step_in_brakes_only_after_travel_and_lands_in_window(self):
        s, _ = run([0.0, 0.0, 0.0])         # rest 0.49, step-ins; each walk brakes after 0.02 m of travel
        self.assertTrue(s.began, s.reason)
        self.assertIn(s._co_st.step_ins, (1, 2))

    def test_no_measurement_holds(self):
        s, _ = run([0.02], no_fit=True, ticks=200)
        self.assertFalse(s.began)
        self.assertEqual(s.reason, 'Close-out hold: no_fit')

    def test_waist_not_nominal_holds_on_first_valid_fit(self):
        s, _ = run([0.02], waist=(0.0, 0.2, 0.0), ticks=50)
        self.assertFalse(s.began)
        self.assertEqual(s.reason, 'Close-out hold: waist_not_nominal')

    def test_too_close_holds_overshoot(self):
        s, _ = run([0.20], start=0.80)      # brake at 0.51, stops at 0.31: inside the rack, closer than the window
        self.assertFalse(s.began)
        self.assertEqual(s.reason, 'Close-out hold: overshoot')

    def test_nominal_waist_fit_is_taken(self):
        s = Stub()
        o = obs(False, waist=(0.001, -0.002, 0.005))
        nav.co_fit_accept(s, o, 0.5, 0.02)
        self.assertTrue(s._co_fit_now)
        self.assertEqual(len(s._co_fit['waist']), 3)
        self.assertAlmostEqual(s._co_fit['waist'][0], 0.001)


if __name__ == '__main__':
    unittest.main()
