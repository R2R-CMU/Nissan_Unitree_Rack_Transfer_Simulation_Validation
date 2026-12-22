import unittest

import mujoco as mj
import numpy as np

from trimstack import left_rest as LR


class EnvAndRange(unittest.TestCase):
    def test_off_when_unset_or_empty(self):
        self.assertIsNone(LR.from_env({}))
        self.assertIsNone(LR.from_env({LR.ENV: '  '}))

    def test_on_reads_value(self):
        self.assertEqual(LR.from_env({LR.ENV: '0.40'}), 0.40)

    def test_range_inclusive_and_refused_outside(self):
        for bad in ('0.29', '0.51', 'nan', 'inf', 'abc'):
            with self.assertRaises(ValueError):
                LR.from_env({LR.ENV: bad})
        self.assertEqual(LR.checked_roll(0.30), 0.30)
        self.assertEqual(LR.checked_roll(0.50), 0.50)

    def test_default(self):
        self.assertEqual(LR.DEFAULT_ROLL_RAD, 0.40)


class TorqueLaw(unittest.TestCase):
    def test_sign_and_gains(self):
        # below target: positive PD part; above target: negative; damping opposes the velocity
        self.assertAlmostEqual(LR.torque(0.38, 0.0, 0.0, 0.40, -25, 25), 255 * 0.02)
        self.assertAlmostEqual(LR.torque(0.42, 0.0, 0.0, 0.40, -25, 25), -255 * 0.02)
        self.assertAlmostEqual(LR.torque(0.40, 1.0, 0.0, 0.40, -25, 25), -9.0)

    def test_gravity_term_and_clip(self):
        self.assertAlmostEqual(LR.torque(0.40, 0.0, 3.0, 0.40, -25, 25), 3.0)   # holds against gravity at target
        self.assertEqual(LR.torque(0.0, 0.0, 0.0, 0.40, -25, 25), 25.0)           # clipped to the force range
        self.assertEqual(LR.torque(5.0, 0.0, 0.0, 0.40, -25, 25), -25.0)


class OnModel(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        from trimstack import engine as E
        from trimstack.job import ROOT
        cls.m = E.model(E.scene_for('S15', 'standard', True, ROOT))

    def test_actuator_is_the_left_roll_torque_motor(self):
        h = LR.RollHold(self.m, 0.40)
        self.assertEqual(self.m.joint(int(self.m.actuator_trnid[h.act, 0])).name, LR.LEFT_ROLL_JOINT)
        self.assertEqual(self.m.actuator_gainprm[h.act][0], 1.0)

    def test_start_sets_roll_and_cmd_replaces_only_its_entry(self):
        h = LR.RollHold(self.m, 0.40)
        d = mj.MjData(self.m)
        mj.mj_forward(self.m, d)
        before = d.qpos.copy()
        h.start(d)
        self.assertEqual(list(np.flatnonzero(d.qpos != before)), [h.adr])
        self.assertAlmostEqual(float(d.qpos[h.adr]), 0.40)
        c = np.linspace(-0.2, 0.2, self.m.nu)
        out = h.cmd(c, d)
        self.assertEqual(list(np.flatnonzero(out != c)), [h.act])
        self.assertEqual(out[h.act], LR.torque(d.qpos[h.adr], 0.0, d.qfrc_bias[h.dof], 0.40, h.lo, h.hi))
        self.assertNotEqual(c[h.act], out[h.act])     # input not modified

    def test_off_changes_nothing(self):
        d = mj.MjData(self.m)
        mj.mj_forward(self.m, d)
        before = d.qpos.copy()
        self.assertIsNone(LR.maybe_hold(self.m, d, env={}))
        self.assertTrue(np.array_equal(d.qpos, before))


if __name__ == '__main__':
    unittest.main()
