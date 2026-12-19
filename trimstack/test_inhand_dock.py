"""Leakage and gating tests for the opt-in dock wrist estimate (flag inhand_dock). Default off, transfer only."""
import unittest

import numpy as np

from . import engine
from .carry import dock_wrist_allowed
from .policy import Sample


class DockWristGate(unittest.TestCase):
    def test_refused_before_dock_state(self):
        # The wrist frame must not be used while the navigation is still approaching or settling.
        for stage in ('approach', 'vis_back', 'turn', 'walk_to_y', 'settle', 'retry servo', 'brake hold'):
            self.assertFalse(dock_wrist_allowed(stage, True), stage)

    def test_allowed_only_at_dock_with_frame(self):
        self.assertTrue(dock_wrist_allowed('docked', True))
        self.assertFalse(dock_wrist_allowed('docked', False))

    def test_default_sample_carries_no_wrist_frame(self):
        s = Sample(0.0, np.zeros(43), np.zeros(43), np.zeros(3), np.zeros(3))
        self.assertIsNone(s.wrist_depth)
        self.assertIsNone(s.wrist_frame_s)


class DockFlagValidation(unittest.TestCase):
    base = dict(stock=True, depth=True)

    def test_off_is_always_allowed(self):
        engine.check_dock_flag(dict(self.base), transfer=None, wrist=False)

    def test_refused_without_transfer(self):
        with self.assertRaises(ValueError):
            engine.check_dock_flag(dict(self.base, inhand_dock=True), transfer=None, wrist=False)

    def test_refused_with_hold_frames_or_wrist_option(self):
        with self.assertRaises(ValueError):
            engine.check_dock_flag(dict(self.base, inhand_dock=True, in_hand_cam='wrist_cam'), transfer='D01', wrist=False)
        with self.assertRaises(ValueError):
            engine.check_dock_flag(dict(self.base, inhand_dock=True, inhand_wrist=True), transfer='D01', wrist=True)

    def test_allowed_on_transfer_only(self):
        engine.check_dock_flag(dict(self.base, inhand_dock=True), transfer='D01', wrist=False)


if __name__ == '__main__':
    unittest.main()
