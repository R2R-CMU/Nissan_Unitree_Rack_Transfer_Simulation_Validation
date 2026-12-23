"""TRIM_ONE_CLOSEOUT: the rack-fit seed is separate from the gated navigation range.
Seed 0.80 m, rack at 1.15 m (the case that froze the seed before). The fake rack fit returns a hit only within 0.23 m of
the seed, as the real rack_front_gap does, and the same distance every frame (no motion)."""
import types
import unittest
from unittest import mock

import numpy as np

from trimstack import navigation as nav


def fake_gap(m, d, depth, last_range, bias, **kw):
    if abs(float(last_range) - 1.15) <= 0.23:
        return (1.15, 0.0, -0.17, 50, {})          # distance, heading, edge (pelvis), n, info
    return None


def app_stub(seed=0.80):
    return types.SimpleNamespace(
        m=None, d=None, noise_spec=None, reacquire=False, debug=None, bias=0.0,
        edge_y=-0.15, goal=np.array([-0.38, 0.02]), acquired=False, range=seed, _fit_seed=seed,
        y=0.02, last_seen=-1.0, info={}, t=0.0,
        _co_hist=[], _co_last_t=None, _co_yaw=0.0, _co_speed=0.0)


def frame(k):
    return types.SimpleNamespace(depth=None, frame_s=0.1 * k, joints=np.zeros(43))


class SeedSeparation(unittest.TestCase):
    def test_seed_moves_to_the_rack_and_acquisition_follows_the_gate(self):
        app = app_stub(0.80)
        with mock.patch.object(nav, 'ONE_CLOSEOUT', True), mock.patch.object(nav, 'rack_front_gap', fake_gap):
            for k in range(1, 8):
                app.t = 0.1 * k
                nav.DestApproach._visual(app, frame(k))
        self.assertAlmostEqual(app._fit_seed, 1.15, places=6)     # the seed reached the rack
        self.assertTrue(app.acquired)                              # the gate locked after 3 consistent fits
        self.assertAlmostEqual(app.range, 1.15, places=6)

    def test_first_fit_rejected_by_the_gate_does_not_acquire_but_moves_the_seed(self):
        app = app_stub(0.80)
        with mock.patch.object(nav, 'ONE_CLOSEOUT', True), mock.patch.object(nav, 'rack_front_gap', fake_gap):
            app.t = 0.1
            nav.DestApproach._visual(app, frame(1))
        self.assertFalse(app.acquired)
        self.assertAlmostEqual(app._fit_seed, 1.15, places=6)

    def test_seed_is_dead_reckoned_between_fits(self):
        app = app_stub(0.80)
        app._fit_seed, app._fit_seed_t, app._co_speed = 1.00, 0.0, 0.28
        app.reason = 'not empty: returns before the policy runs'
        app.t = 0.5
        app.stage = 'approach'
        obs = types.SimpleNamespace(rates=np.zeros(43), gyro=np.zeros(3), joints=np.zeros(43), frame_s=0.5)
        nav.DestApproach._co_tick(app, obs, 0.0)
        self.assertAlmostEqual(app._fit_seed, 1.00 - 0.28 * 0.5, places=6)


if __name__ == '__main__':
    unittest.main()


class SeedAfterLock(unittest.TestCase):
    def test_rejected_fit_after_lock_does_not_move_the_seed(self):
        app = app_stub(0.80)
        seq = {1: 1.15, 2: 1.15, 3: 1.15, 4: 0.66}          # locks at 1.15, then a wrong edge at 0.66

        def gap(m, d, depth, last_range, bias, **kw):
            k = int(round(app.t * 10))
            if k in seq:
                return (seq[k], 0.0, -0.17, 50, {})
            return fake_gap(m, d, depth, last_range, bias, **kw)

        with mock.patch.object(nav, 'ONE_CLOSEOUT', True), mock.patch.object(nav, 'rack_front_gap', gap):
            for k in range(1, 5):
                app.t = 0.1 * k
                nav.DestApproach._visual(app, frame(k))
        self.assertTrue(app.acquired)
        self.assertAlmostEqual(app._fit_seed, 1.15, places=6)
