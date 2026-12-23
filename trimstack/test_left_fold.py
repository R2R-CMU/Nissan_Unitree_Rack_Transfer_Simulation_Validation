"""TRIM_LEFT_FOLD (option A): targets, ramp, command pass-through and clipping (real scene model, no simulation run)."""
import os
import unittest
from pathlib import Path

import numpy as np

os.environ.pop('TRIM_LEFT_FOLD_THUMB1', None)   # the default-value tests need the unset environment
from trimstack import left_fold as LF   # noqa: E402

SCENE = os.environ.get('TRIM_TEST_SCENE')          # a run folder's scene.xml; tests that need it are skipped when unset
NEED_SCENE = unittest.skipUnless(SCENE, 'set TRIM_TEST_SCENE to a run folder scene.xml')


def _engine_model(path):
    from trimstack.engine import model
    return model(Path(path).read_text())


class Targets(unittest.TestCase):
    def test_thumb1_default_bit_identical(self):
        os.environ.pop('TRIM_LEFT_FOLD_THUMB1', None)
        self.assertEqual(LF.THUMB1_DEFAULT, 1.047)
        self.assertEqual(LF._thumb1({}), 1.047)
        self.assertEqual(LF._thumb1({'TRIM_LEFT_FOLD_THUMB1': ''}), 1.047)
        self.assertEqual(LF.FOLD_THUMB['left_hand_thumb_1_joint'], 1.047)

    def test_thumb1_parameter(self):
        os.environ.pop('TRIM_LEFT_FOLD_THUMB1', None)
        self.assertEqual(LF._thumb1({'TRIM_LEFT_FOLD_THUMB1': '0.62'}), 0.62)
        self.assertEqual(LF._thumb1({'TRIM_LEFT_FOLD_THUMB1': '2.0'}), 1.047)   # fold off: ignored
        with self.assertRaises(ValueError):
            LF._thumb1({'TRIM_LEFT_FOLD_THUMB1': '2.0', 'TRIM_LEFT_FOLD': '1'})

    def test_default_off(self):
        self.assertFalse(LF.fold_on({}))
        self.assertFalse(LF.fold_on({LF.ENV: '0'}))
        self.assertTrue(LF.fold_on({LF.ENV: '1'}))

    def test_home_left_arm_matches_sonic(self):
        from sim_kitting.fullstack import sonic
        names = list(sonic.NAMES)
        home = np.asarray(sonic.HOME, float)
        for name, value in LF.HOME_LEFT_ARM.items():
            self.assertAlmostEqual(home[names.index(name)], value, places=9, msg=name)

    def test_thumb_fold_values(self):
        self.assertEqual(LF.FOLD_THUMB['left_hand_thumb_1_joint'], 1.047)
        self.assertEqual(LF.FOLD_THUMB['left_hand_thumb_2_joint'], 1.745)
        self.assertTrue(all(k.startswith('left_hand_') for k in LF.FOLD_THUMB))


@NEED_SCENE
class ControllerOnModel(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.m = _engine_model(SCENE)
        import mujoco as mj
        cls.mj = mj
        cls.scratch = _engine_model(SCENE)

    def make(self, **kw):
        return LF.LeftFold(self.m, _engine_model(SCENE), **kw)

    def test_construction_checks_all_targets(self):
        h = self.make()
        self.assertEqual(len(h.joints), len(LF.TARGETS))
        for name, k, dof, a, lo, hi, tgt in h.joints:
            self.assertTrue(lo < hi, name)

    def test_only_left_entries_change(self):
        h = self.make()
        rng = np.random.default_rng(1)
        joints = rng.uniform(-0.2, 0.2, 43)
        rates = np.zeros(43)
        accel = np.array([0.0, 0.0, 9.81])
        c = rng.uniform(-1, 1, self.m.nu)
        out = h.cmd(c, joints, rates, accel)
        changed = {i for i in range(self.m.nu) if out[i] != c[i]}
        left_acts = {a for (_, _, _, a, _, _, _) in h.joints}
        self.assertTrue(changed <= left_acts)
        self.assertGreater(len(changed), 0)

    def test_clipped_to_force_range(self):
        h = self.make()
        joints = np.zeros(43)
        out = h.cmd(np.zeros(self.m.nu), joints, np.zeros(43), np.array([0.0, 0.0, 9.81]))
        for name, k, dof, a, lo, hi, tgt in h.joints:
            self.assertGreaterEqual(out[a], lo)
            self.assertLessEqual(out[a], hi)

    def test_ramp_from_sensed_start_to_target(self):
        h = self.make(ramp_s=10.0)
        joints = np.zeros(43)
        joints[16] = 0.38                      # sensed left shoulder roll at the start (k = 16)
        h.cmd(np.zeros(self.m.nu), joints, np.zeros(43), np.array([0.0, 0.0, 9.81]))
        i = [n for (n, *_r) in h.joints].index('left_shoulder_roll_joint')
        self.assertAlmostEqual(h.target_at(i, 0.0), 0.38, places=9)
        self.assertAlmostEqual(h.target_at(i, 5.0), 0.29, places=9)
        self.assertAlmostEqual(h.target_at(i, 10.0), 0.2, places=9)
        self.assertAlmostEqual(h.target_at(i, 60.0), 0.2, places=9)      # held after the ramp

    def test_fold_targets_inside_joint_range(self):
        h = self.make()
        for name, k, dof, a, lo, hi, tgt in h.joints:
            j = self.m.joint(name)
            self.assertGreaterEqual(tgt, self.m.jnt_range[j.id][0] - 1e-9, name)
            self.assertLessEqual(tgt, self.m.jnt_range[j.id][1] + 1e-9, name)


@NEED_SCENE
class Record(unittest.TestCase):
    def test_off_writes_nothing(self):
        import tempfile
        with tempfile.TemporaryDirectory() as d:
            os.environ.pop(LF.ENV, None)
            self.assertIsNone(LF.maybe_fold(_engine_model(SCENE), lambda: _engine_model(SCENE), None, folder=d))
            self.assertFalse(os.path.exists(os.path.join(d, LF.RECORD)))


@NEED_SCENE
class GainsAndDynamics(unittest.TestCase):
    def test_hand_and_wrist_gains_from_table(self):
        h = LF.LeftFold(_engine_model(SCENE), _engine_model(SCENE))
        for name, kp, kd in [('left_hand_thumb_1_joint', 10.0, 0.12), ('left_wrist_roll_joint', 120.0, 2.5), ('left_elbow_joint', 255.0, 9.0)]:
            self.assertEqual(h.gains[name], (kp, kd), name)

    def test_large_error_saturates_both_ways(self):
        for sign, want in ((-1.0, 'hi'), (1.0, 'lo')):
            h = LF.LeftFold(_engine_model(SCENE), _engine_model(SCENE), ramp_s=0.01)
            i = [n for (n, *_r) in h.joints].index('left_elbow_joint')
            name, k, dof, a, lo, hi, tgt = h.joints[i]
            j = np.zeros(43); j[k] = tgt + sign * 3.0          # start 3 rad away on one side; the ramp reaches the target and the joint stays
            out = None
            for _ in range(20):
                out = h.cmd(np.zeros(h.m.nu), j, np.zeros(43), np.array([0.0, 0.0, 9.81]))
            self.assertEqual(out[a], hi if want == 'hi' else lo)

    def test_damping_opposes_velocity(self):
        h = LF.LeftFold(_engine_model(SCENE), _engine_model(SCENE))
        i = [n for (n, *_r) in h.joints].index('left_hand_thumb_1_joint')
        name, k, dof, a, lo, hi, tgt = h.joints[i]
        q = np.full(43, tgt)                            # at target: only bias and damping act
        base = h.cmd(np.zeros(h.m.nu), q, np.zeros(43), np.array([0.0, 0.0, 9.81]))[a]
        r = np.zeros(43); r[k] = 0.5
        moving = h.cmd(np.zeros(h.m.nu), q, r, np.array([0.0, 0.0, 9.81]))[a]
        self.assertLess(moving, base)                   # positive rate gives a negative damping torque

    def test_ramp_advances_with_calls(self):
        h = LF.LeftFold(_engine_model(SCENE), _engine_model(SCENE), ramp_s=0.01)   # 10 steps
        j = np.zeros(43); j[16] = 0.38
        i = [n for (n, *_r) in h.joints].index('left_shoulder_roll_joint')
        h.cmd(np.zeros(h.m.nu), j, np.zeros(43), np.array([0.0, 0.0, 9.81]))
        for _ in range(10):
            h.cmd(np.zeros(h.m.nu), j, np.zeros(43), np.array([0.0, 0.0, 9.81]))
        self.assertAlmostEqual(h.target_at(i, h.n * LF.DT), 0.2, places=9)

    def test_engine_refuses_roll_hold_on(self):
        with self.assertRaises(ValueError):
            LF.check_config(0.40, {LF.ENV: '1'})
        LF.check_config(None, {LF.ENV: '1'})          # roll hold off: allowed
        LF.check_config(0.40, {LF.ENV: '0'})          # fold off: never refused


if __name__ == '__main__':
    unittest.main()
