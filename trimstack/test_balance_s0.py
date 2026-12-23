"""Tests for trimstack/balance_s0.py. Pure tests run anywhere; scene tests need TRIM_TEST_SCENE (a workcell root with
the scene) and run only when it is set."""
import os
import unittest
import numpy as np
import mujoco as mj
from trimstack import balance_s0 as B


class HeadingLaw(unittest.TestCase):
    def test_positive_error_uses_minus_5p5(self):
        ref = B.offset_hold_reference(np.radians(21.0), np.radians(20.0))
        self.assertAlmostEqual(ref, np.radians(20.0 - 5.5), places=12)

    def test_negative_error_uses_plus_1(self):
        ref = B.offset_hold_reference(np.radians(19.0), np.radians(20.0))
        self.assertAlmostEqual(ref, np.radians(21.0), places=12)

    def test_wrap_across_pi(self):
        ref = B.offset_hold_reference(np.radians(-179.0), np.radians(179.0))   # error +358 deg wrapped = +2 deg > 0
        self.assertAlmostEqual(ref, np.radians(179.0 - 5.5), places=9)

    def test_latched_reference_does_not_jump(self):
        h = B.OffsetHold(np.radians(20.0))
        w1 = h.update(np.radians(21.0)); ref = h.ref
        w2 = h.update(np.radians(19.0))            # error crosses zero: the reference stays latched
        self.assertEqual(h.ref, ref)
        self.assertLess(w1, 0.0)

    def test_wz_sign_and_clip(self):
        self.assertLess(B.offset_hold_wz(np.radians(10), 0.0), 0.0)
        self.assertGreater(B.offset_hold_wz(np.radians(-10), 0.0), 0.0)
        self.assertAlmostEqual(B.offset_hold_wz(np.radians(90), 0.0), -B.YAW_CLIP)


class Chain(unittest.TestCase):
    def test_ramp_endpoints(self):
        w = B.waist_ramp(4.9, 4.9)
        np.testing.assert_allclose(w, [0.15, -0.20, -0.08], atol=1e-12)
        w0 = B.waist_ramp(0.0, 4.9)
        np.testing.assert_allclose(w0, [-0.28, -0.06, -0.08], atol=1e-12)

    def test_dz_profile(self):
        self.assertEqual(B.dz_of(8), 0.0)
        self.assertAlmostEqual(B.dz_of(48), B.DZ)
        self.assertEqual(B.dz_of(64), 0.0)

    def test_sensed43_accepts_only_43_or_50(self):
        with self.assertRaises(AssertionError):
            B.sensed43(np.zeros(44))
        self.assertEqual(B.sensed43(np.zeros(50)).size, 43)
        self.assertEqual(B.sensed43(np.zeros(43)).size, 43)


SCENE = os.environ.get('TRIM_TEST_SCENE')


@unittest.skipUnless(SCENE, 'needs TRIM_TEST_SCENE')
class Scene(unittest.TestCase):
    def setUp(self):
        from trimstack.engine import model, scene_for
        self.m = model(scene_for('S15', 'standard', True, SCENE))

    def pose0(self):
        # robot at its rest pose; the 30 part bodies are placed far apart (no part-part contact pile at the origin)
        m = self.m
        q = np.zeros(m.nq); q[2] = 0.78
        for k in range(30):
            a = 50 + 7 * k
            if a + 7 <= m.nq:
                q[a:a + 3] = [5.0 + k, 5.0, 0.5]; q[a + 3] = 1.0
        return q

    def test_finger_name_maps_to_its_own_sensed_index(self):
        # by name: the sensed index of a joint is its qpos address minus the 7 base entries
        for name, idx in (('right_hand_index_1_joint', 42), ('right_hand_thumb_0_joint', 36), ('left_hand_middle_1_joint', 26)):
            j = self.m.joint(name).id
            self.assertEqual(int(self.m.jnt_qposadr[j]) - 7, idx, name)

    def test_one_finger_command_moves_only_that_finger(self):
        m = self.m
        q0 = self.pose0()
        base = mj.MjData(m); base.qpos[:] = q0; mj.mj_forward(m, base)
        cmd = mj.MjData(m); cmd.qpos[:] = q0; mj.mj_forward(m, cmd)
        a = next(i for i in range(m.nu) if m.joint(m.actuator_trnid[i, 0]).name == 'right_hand_index_1_joint')
        cmd.ctrl[:] = 0.; cmd.ctrl[a] = 0.5
        for _ in range(300):
            mj.mj_step(m, base); mj.mj_step(m, cmd)
        moved = {}
        for j in range(1, m.njnt):
            name = m.joint(j).name
            if not name.startswith(('right_hand', 'left_hand')): continue
            ad = m.jnt_qposadr[j]
            dq = abs(cmd.qpos[ad] - base.qpos[ad])
            if dq > 1e-3: moved[name] = dq
        self.assertIn('right_hand_index_1_joint', moved)
        target = moved['right_hand_index_1_joint']
        self.assertGreater(target, 0.5)                      # the commanded finger really moves
        others = {k: v for k, v in moved.items() if k != 'right_hand_index_1_joint'}
        # coupled joints (the same hand's linkage) may follow a few percent; nothing else moves like the target
        self.assertTrue(all(v < 0.05 * target for v in others.values()), others)

    def test_recorder_is_read_only(self):
        m = self.m
        q0 = self.pose0()
        def run(with_rec):
            d = mj.MjData(m); d.qpos[:] = q0; d.ctrl[:] = 0.; mj.mj_forward(m, d)
            rec = None
            if with_rec:
                import types
                rec = B.Recorder()
                rec.bind(types.SimpleNamespace(m=m, d=d, last_planned=None, order=np.arange(43)))
            mj.set_mjcb_control(rec if with_rec else None)
            try:
                for _ in range(200): mj.mj_step(m, d)
            finally:
                mj.set_mjcb_control(None)
            return d.qpos.copy(), d.qvel.copy(), d.time, rec
        qa, va, ta, _ = run(False)
        qb, vb, tb, rec = run(True)
        self.assertTrue(np.array_equal(qa, qb)); self.assertTrue(np.array_equal(va, vb)); self.assertEqual(ta, tb)
        self.assertGreater(len(rec.rows), 100)
        # H3: a forward pass on another MjData of the same model is not recorded
        other = mj.MjData(m); other.qpos[:] = q0; mj.mj_forward(m, other)
        mj.set_mjcb_control(rec)
        try:
            n0 = len(rec.rows); mj.mj_forward(m, other)
        finally:
            mj.set_mjcb_control(None)
        self.assertEqual(len(rec.rows), n0)


if __name__ == '__main__':
    unittest.main()
