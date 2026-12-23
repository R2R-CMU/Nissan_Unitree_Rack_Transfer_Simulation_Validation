"""Final stance (coordinator 2026-12-22): rest confirmed by the rest consistency and the accepted fit (10 mm, 1 deg);
a walking fit with a heading jump of 5 deg or more is not brake-usable unless the rest consistency confirms it."""
import math
import types
import unittest
from unittest import mock

import numpy as np

from trimstack import closeout as C
from trimstack import navigation as nav


class RestRule(unittest.TestCase):
    def test_five_agreeing_fits_confirm(self):
        cons = C.RestConsistency()
        for k in range(4):
            cons.push(0.44, -0.150, 0.0)
        self.assertFalse(cons.ok())
        cons.push(0.44, -0.150, 0.0)
        self.assertTrue(cons.ok())
        self.assertTrue(C.stance_confirmed(0.445, 0.0, cons))

    def test_edge_spread_above_5mm_breaks_consistency(self):
        cons = C.RestConsistency()
        for k in range(5):
            cons.push(0.44, -0.150 + 0.002 * k, 0.0)        # 8 mm edge spread
        self.assertFalse(cons.ok())

    def test_range_and_heading_must_match_the_accepted_fit(self):
        cons = C.RestConsistency()
        for k in range(5):
            cons.push(0.44, -0.15, 0.0)
        self.assertFalse(C.stance_confirmed(0.455, 0.0, cons))            # 15 mm off
        self.assertFalse(C.stance_confirmed(0.44, math.radians(1.5), cons))  # 1.5 deg off

    def test_not_confirmed_holds_after_two_seconds_at_rest(self):
        st = C.CloseoutState(aim=0.42)
        st.stage = 'rest'
        st.rest_t0 = 0.0
        act = C.decide(st, 0.5, 0.44, 0.02, 0.0, 0.0, True, True, frame_id=1, confirmed=False)
        self.assertEqual(act, ('stand', None))
        act = C.decide(st, 2.5, 0.44, 0.02, 0.0, 0.0, True, True, frame_id=2, confirmed=False)
        self.assertEqual(act, ('hold', 'stance_not_confirmed'))


def app_stub():
    return types.SimpleNamespace(
        m=None, d=None, noise_spec=None, reacquire=False, debug=None, bias=0.0,
        edge_y=-0.15, goal=np.array([-0.38, 0.02]), acquired=False, range=0.44, _fit_seed=0.44,
        y=0.02, last_seen=-1.0, info={}, t=0.0, _co_hist=[], _co_last_t=None, _co_yaw=0.0,
        _co_speed=0.28)


class WalkingHeadingJump(unittest.TestCase):
    def test_walking_heading_jump_of_8_deg_is_not_brake_usable(self):
        app = app_stub()
        obs = types.SimpleNamespace(joints=np.zeros(43), frame_s=0.0)
        with mock.patch.object(nav, 'ONE_CLOSEOUT', True):
            for k in range(1, 5):                              # lock with consistent fits at heading 0
                app.t = 0.1 * k
                obs.frame_s = app.t
                nav.co_fit_accept(app, obs, 0.60, -0.17, bias=0.0, edge=-0.17)
            self.assertTrue(app._co_fit['ok'])
            app.t = 0.5
            obs.frame_s = app.t
            nav.co_fit_accept(app, obs, 0.60, -0.17, bias=math.radians(8.0), edge=-0.17)
        self.assertFalse(app._co_fit['ok'])


if __name__ == '__main__':
    unittest.main()
