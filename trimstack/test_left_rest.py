import os
import unittest
from unittest import mock

import mujoco as mj
import numpy as np

from trimstack import left_rest as LR


class EnvAndLaw(unittest.TestCase):
    def test_default_is_on_at_040(self):
        self.assertEqual(LR.from_env({}), 0.40)
        self.assertEqual(LR.from_env({LR.ENV: ''}), 0.40)

    def test_off_and_values(self):
        self.assertIsNone(LR.from_env({LR.ENV: 'off'}))
        self.assertIsNone(LR.from_env({LR.ENV: 'OFF'}))
        self.assertEqual(LR.from_env({LR.ENV: '0.35'}), 0.35)

    def test_range_refused(self):
        for bad in ('0.29', '0.51', 'nan', 'abc'):
            with self.assertRaises(ValueError):
                LR.from_env({LR.ENV: bad})

    def test_torque_law(self):
        self.assertAlmostEqual(LR.torque(0.38, 0.0, 0.0, 0.40, -25, 25), 255 * 0.02)
        self.assertAlmostEqual(LR.torque(0.40, 1.0, 0.0, 0.40, -25, 25), -9.0)
        self.assertEqual(LR.torque(0.0, 0.0, 0.0, 0.40, -25, 25), 25.0)


class Model(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        from trimstack import engine as E
        from trimstack.job import ROOT
        xml = E.scene_for('S15', 'standard', True, ROOT)
        cls.m = E.model(xml)
        cls.scratch = E.model(xml)

    def hold(self):
        return LR.SensedRoll(self.m, self.scratch, 0.40)

    def pose(self):
        d = mj.MjData(self.m)
        d.qpos[:] = self.m.qpos0
        mj.mj_forward(self.m, d)
        return d

    def test_actuator_is_the_roll_torque_motor(self):
        h = self.hold()
        self.assertEqual(self.m.joint(int(self.m.actuator_trnid[h.act, 0])).name, LR.LEFT_ROLL_JOINT)

    def test_leakage_base_truth_does_not_change_the_command(self):
        """The sensed law must not depend on base pose or base velocity (simulator truth)."""
        h = self.hold()
        rng = np.random.default_rng(1)
        joints = rng.uniform(-0.3, 0.3, 43); rates = rng.uniform(-0.5, 0.5, 43)
        accel = np.array([0.2, -0.1, 9.7])
        c = np.zeros(self.m.nu)
        out = []
        for base_q, base_v in ((np.array([0, 0, .8, 1, 0, 0, 0.]), np.zeros(6)),
                               (np.array([0.3, -0.2, .9, .7, .1, .2, .3]), rng.normal(size=6))):
            h.sd.qpos[:7] = base_q                       # the scratch data is overwritten inside bias_sensed anyway
            h.sd.qvel[:6] = base_v
            out.append(h.cmd(c, joints, rates, accel))
        self.assertTrue(np.array_equal(out[0], out[1]))

    def test_gravity_comes_from_the_accelerometer(self):
        h = self.hold()
        j = np.zeros(43); r = np.zeros(43)
        b1 = h.bias_sensed(j, r, np.array([0.0, 0.0, 9.81]))
        b2 = h.bias_sensed(j, r, np.array([9.81, 0.0, 0.0]))
        self.assertNotAlmostEqual(b1, b2, places=6)

    def test_command_changes_only_the_roll_entry(self):
        h = self.hold()
        c = np.linspace(-0.2, 0.2, self.m.nu)
        out = h.cmd(c, np.zeros(43), np.zeros(43), np.array([0.0, 0.0, 9.81]))
        self.assertEqual(list(np.flatnonzero(out != c)), [h.act])
        self.assertNotEqual(c[h.act], out[h.act])

    def test_start_check_refuses_a_close_posture(self):
        d = self.pose()
        with mock.patch.object(LR, 'start_clearance_mm', return_value=3.0):
            with self.assertRaises(ValueError):
                LR.maybe_hold(self.m, lambda: self.scratch, d, target=0.40)

    def test_off_builds_nothing(self):
        d = self.pose()
        def boom():
            raise AssertionError('scratch model must not be built when off')
        self.assertIsNone(LR.maybe_hold(self.m, boom, d, target=None))

    def test_gravity_sign_matches_real_model_at_identity_base(self):
        """Accel (0,0,+9.81) at rest = gravity (0,0,-9.81) in the pelvis frame: the sensed bias must equal the true bias."""
        h = self.hold()
        rng = np.random.default_rng(3)
        joints = rng.uniform(-0.3, 0.3, 43)
        sensed = h.bias_sensed(joints, np.zeros(43), np.array([0.0, 0.0, 9.81]))
        d = mj.MjData(self.m)
        d.qpos[:] = 0.0
        d.qpos[3:7] = [1.0, 0.0, 0.0, 0.0]
        d.qpos[7:50] = joints
        saved = self.m.opt.disableflags
        self.m.opt.disableflags |= mj.mjtDisableBit.mjDSBL_CONTACT   # bias only; avoids the contact arena
        try:
            mj.mj_forward(self.m, d)
        finally:
            self.m.opt.disableflags = saved
        self.assertAlmostEqual(sensed, float(d.qfrc_bias[h.dof]), places=6)

    def test_settings_default_to_off_for_old_configs(self):
        from trimstack.policy import settings_for
        self.assertIsNone(settings_for({})['left_rest'])
        self.assertIsNone(settings_for({'left_rest': None})['left_rest'])
        self.assertEqual(settings_for({'left_rest': 0.4})['left_rest'], 0.4)

    def test_neighbour_rule_finds_the_housing_pair_at_neutral_pose(self):
        d = mj.MjData(self.m)
        pairs = LR.neighbour_pairs(self.m, d, mj)
        self.assertIn(('left_shoulder_roll_link', 'torso_link'), pairs)


class RunRecordsSetting(unittest.TestCase):
    """engine.run must record the resolved setting (no duplicate keyword, env read only when the key is absent)."""
    def record(self, config, env):
        import json, tempfile
        from pathlib import Path
        from unittest import mock
        from trimstack import engine as E
        captured = {}
        def fake_simulate(folder, cfg, live=False):
            captured['cfg'] = cfg
        with tempfile.TemporaryDirectory() as tmp, \
             mock.patch.dict(os.environ, env, clear=False), \
             mock.patch.object(E, 'simulate', fake_simulate), \
             mock.patch.object(E, 'revision', return_value='test'):
            if env.get(LR.ENV) is None:
                os.environ.pop(LR.ENV, None)
            folder = Path(tmp)/'run'
            folder.mkdir()
            E.run(folder, config)
        return captured['cfg']['left_rest']

    def test_cases(self):
        self.assertEqual(self.record({'slot': 'S13'}, {}), 0.40)
        self.assertIsNone(self.record({'slot': 'S13'}, {LR.ENV: 'off'}))
        self.assertIsNone(self.record({'slot': 'S13', 'left_rest': None}, {}))
        self.assertEqual(self.record({'slot': 'S13', 'left_rest': 0.35}, {}), 0.35)


class FeedFromSensedPacket(unittest.TestCase):
    """The hold must be fed from the sensed packet the policy receives (not from simulator slices of other channels)."""
    def test_engine_and_navigation_use_the_sensed_channels(self):
        import pathlib
        root = pathlib.Path(LR.__file__).parent
        eng = (root / 'engine.py').read_text()
        nav = (root / 'navigation.py').read_text()
        self.assertIn('roll_hold.cmd(cmd,sample.joints,sample.rates,sample.accel)', eng)
        self.assertIn('tau = roll_hold.cmd(tau, joints, rates, accel)', nav)
        self.assertNotIn('roll_hold.cmd(cmd,d)', eng)


if __name__ == '__main__':
    unittest.main()
