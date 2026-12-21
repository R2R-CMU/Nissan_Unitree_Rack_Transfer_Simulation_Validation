"""Unit tests for the DEVELOPMENT source-pick restart flag (pick_ik_restart, default off). No simulator needed.

Run: python -m unittest trimstack.test_pick_ik_restart
"""
import inspect
import os
import tempfile
import unittest

from trimstack import motion
from trimstack import engine
from trimstack.policy import settings_for


class Settings(unittest.TestCase):
    def test_default_off(self):
        self.assertFalse(settings_for({})['pick_ik_restart'])

    def test_on_when_configured(self):
        self.assertTrue(settings_for({'pick_ik_restart': True})['pick_ik_restart'])


class Signature(unittest.TestCase):
    def test_pick_argument_default_off(self):
        par = inspect.signature(motion.Pick.__init__).parameters['ik_restart']
        self.assertIs(par.default, False)


@unittest.skipUnless(os.environ.get('TRIM_ROOT'), 'needs TRIM_ROOT')
class ArmFlag(unittest.TestCase):
    def test_flag_reaches_arm(self):
        root = os.environ['TRIM_ROOT']
        self.assertTrue(motion.Pick(root, 'S15', None, [], ik_restart=True).arm.ik_restart)
        self.assertFalse(motion.Pick(root, 'S15', None, []).arm.ik_restart)


class Gate(unittest.TestCase):
    def test_needs_force_candidate(self):
        with tempfile.TemporaryDirectory() as d:
            with self.assertRaises(ValueError):
                engine.check_forced_candidate({'pick_ik_restart': True, 'dev_diagnostic': 'amendment-3'}, False, d)

    def test_needs_diagnostic_marker(self):
        with tempfile.TemporaryDirectory() as d:
            with self.assertRaises(ValueError):
                engine.check_forced_candidate({'pick_ik_restart': True, 'force_candidate': 'part1-1-2-c3'}, False, d)

    def test_refused_on_live_path(self):
        with tempfile.TemporaryDirectory() as d:
            with self.assertRaises(ValueError):
                engine.check_forced_candidate({'pick_ik_restart': True, 'force_candidate': 'part1-1-2-c3',
                                               'dev_diagnostic': 'amendment-3'}, True, d)

    def test_accepted_with_force_and_marker(self):
        with tempfile.TemporaryDirectory() as d:
            engine.check_forced_candidate({'pick_ik_restart': True, 'force_candidate': 'part1-1-2-c3',
                                           'dev_diagnostic': 'amendment-3'}, False, d)

    def test_off_flag_is_not_gated(self):
        with tempfile.TemporaryDirectory() as d:
            engine.check_forced_candidate({}, False, d)


if __name__ == '__main__':
    unittest.main()
