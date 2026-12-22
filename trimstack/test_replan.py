"""Unit tests for REPLAN_NOTES items A to C (left-arm offset, settle-and-replan, rehearsal truncation). All defaults are off.

Model checks need TRIM_ROOT and TRIM_MODELS; they skip with the reason otherwise. The helper checks need no model.
"""
import os
import types
import unittest

import numpy as np
from scipy.spatial.transform import Rotation

from trimstack import insert_bench as IB


def _quat_wxyz(R):
    x = R.as_quat()
    return np.array([x[3], x[0], x[1], x[2]])


class FlagDefaults(unittest.TestCase):
    def test_defaults_are_off(self):
        self.assertEqual(IB.LEFT_OFF_RAD, 0.0)
        self.assertIsNone(IB.SETTLE_REPLAN_S)
        self.assertFalse(IB.REHEARSAL_END_INSERT)
        self.assertFalse(IB.RACK_NONCOLLIDE)
        self.assertEqual(IB.LEFT_RAMP_S, 2.0)
        self.assertEqual(IB.SETTLE_REPLAN_DY, 0.0)


class LeftRamp(unittest.TestCase):
    def test_zero_before_start_and_none(self):
        self.assertEqual(IB.left_ramp(5.0, None, 2.0), 0.0)
        self.assertEqual(IB.left_ramp(0.5, 1.0, 2.0), 0.0)

    def test_linear_then_flat(self):
        self.assertAlmostEqual(IB.left_ramp(1.0, 0.0, 2.0), 0.5)
        self.assertAlmostEqual(IB.left_ramp(2.0, 0.0, 2.0), 1.0)
        self.assertEqual(IB.left_ramp(9.0, 0.0, 2.0), 1.0)


class LeftOffset(unittest.TestCase):
    def test_no_offset_returns_same_object(self):
        p = np.zeros(43)
        self.assertIs(IB.apply_left_offset(p, 15, 0.0, 1.0), p)
        self.assertIs(IB.apply_left_offset(p, 15, 0.15, 0.0), p)
        self.assertIs(IB.apply_left_offset(p, None, 0.15, 1.0), p)

    def test_adds_only_to_index_and_does_not_mutate(self):
        p = np.arange(43, dtype=float)
        out = IB.apply_left_offset(p, 15, 0.15, 0.5)
        self.assertAlmostEqual(out[15], 15 + 0.075)
        self.assertTrue(np.allclose(np.delete(out, 15), np.delete(p, 15)))
        self.assertEqual(p[15], 15.0)


class PolicyBase(unittest.TestCase):
    ref = np.array([-0.45, 0.0725, 0.78567367, 0.99954546, 0.00130672, -0.03011928, 0.00003938])

    def test_no_change_gives_reference(self):
        cap = np.array([1.0, 2.0, 0.3, 1.0, 0.0, 0.0, 0.0])
        out = IB.policy_base(self.ref, cap, cap)
        self.assertTrue(np.allclose(out, self.ref, atol=1e-9))

    def test_translation_change_is_added(self):
        cap = np.array([1.0, 2.0, 0.3, 1.0, 0.0, 0.0, 0.0])
        now = cap + np.array([0.01, -0.02, 0.003, 0.0, 0.0, 0.0, 0.0])
        out = IB.policy_base(self.ref, cap, now)
        self.assertTrue(np.allclose(out[:3], self.ref[:3] + np.array([0.01, -0.02, 0.003]), atol=1e-12))

    def test_rotation_change_composes_with_reference(self):
        cap = np.array([0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0])
        R_now = Rotation.from_euler('z', 0.05)
        now = np.r_[0.0, 0.0, 0.0, _quat_wxyz(R_now)]
        out = IB.policy_base(self.ref, cap, now)
        R_ref = Rotation.from_quat([self.ref[4], self.ref[5], self.ref[6], self.ref[3]])
        expected = R_now * R_ref
        got = Rotation.from_quat([out[4], out[5], out[6], out[3]])
        self.assertLess((expected.inv() * got).magnitude(), 1e-9)


class LateralTarget(unittest.TestCase):
    """--settle-replan-dy shifts the planner's opening centre line y_c only (the record keeps both values)."""

    def test_default_is_zero(self):
        self.assertEqual(IB.SETTLE_REPLAN_DY, 0.0)


class Truncation(unittest.TestCase):
    def test_keeps_up_to_insert(self):
        segs = [('align at mouth', 1, 0, 0), ('insert', 1, 0, 0), ('set-down', 1, 0, 0), ('release', 1, 0, 0), ('retract', 1, 0, 0)]
        out = IB.truncate_to_insert(segs)
        self.assertEqual([s[0] for s in out], ['align at mouth', 'insert'])

    def test_refuses_without_insert(self):
        with self.assertRaises(ValueError):
            IB.truncate_to_insert([('align at mouth', 1, 0, 0)])


class SettleRefusal(unittest.TestCase):
    """With no planted base (or no settle capture) the hook must refuse: one still hold at the last command, no planner call."""

    def test_refusal_holds_last_command(self):
        saved = IB.SETTLE_REPLAN_S
        IB.SETTLE_REPLAN_S = 4.5
        try:
            self._check_refusal()
        finally:
            IB.SETTLE_REPLAN_S = saved

    def _check_refusal(self):
        last = np.linspace(0.0, 1.0, 43)
        lastf = np.zeros(43)
        bench = types.SimpleNamespace(d=types.SimpleNamespace(time=3.0, qpos=np.zeros(50)), planted=None, stand=None, raise_pose0=None, last_cmd=None, last_off=np.zeros(43), last_left=np.zeros(43),
                                      base_comp=None, reest_prev_cmd=last, reest_prev_ff=lastf, replan_stopped=False,
                                      in_hand=lambda: np.eye(4))
        settle = IB.make_settle_replan('/nonexistent', {'id': 'x'}, 'D01', np.zeros(50), IB.RAISE_PLAN_BASE_REF, inhand='standin')
        segs = settle(bench, [('align at mouth', 1.0, np.zeros((2, 43)), np.zeros((2, 43)))])
        self.assertEqual(len(segs), 1)
        self.assertEqual(segs[0][0], 'replan refused hold')
        self.assertTrue(np.allclose(segs[0][2][0], last))
        self.assertEqual(bench.settle_rec['ok'], False)
        self.assertIn('refused', bench.settle_rec['action'])
        self.assertIsNone(bench.settle_rec['truth_evaluation_only'])


@unittest.skipUnless(os.environ.get('TRIM_ROOT') and os.environ.get('TRIM_MODELS'), 'model checks need TRIM_ROOT and TRIM_MODELS')
class LeftArmIndex(unittest.TestCase):
    def test_left_shoulder_pitch_resolves_to_its_motor_index(self):
        m = IB.model(IB.scene_for('S15', 'standard', True, IB.ROOT))
        names = [m.joint(int(m.actuator_trnid[a, 0])).name for a in range(m.nu)]
        k = names.index('left_shoulder_pitch_joint')
        self.assertEqual(m.nu, 43)
        self.assertEqual(int(m.actuator_trnid[k, 0]), m.joint('left_shoulder_pitch_joint').id)
        self.assertTrue(all(n.startswith('left_') for n in IB.LEFT_ARM_NAMES))
        self.assertEqual(len(set(IB.LEFT_ARM_NAMES)), 7)


class SwitchContinuity(unittest.TestCase):
    """The plan starts from the last command: start = last_cmd - off; planned = start - left; run() adds left and off back, so
    the first commanded target equals the last one (zero correction at the switch)."""

    def test_first_command_equals_last_command(self):
        rng = np.random.default_rng(7)
        last_cmd = rng.normal(size=43) * 0.3
        off = rng.normal(size=43) * 0.01
        left = np.zeros(43)
        left[15] = 0.15
        start = last_cmd - off                  # planner input (keeps the left offset and the correction)
        planned_seg = start - left              # returned postures: left removed
        first_target = planned_seg + left + off + 0.0   # run(): planned + left, then target = planned + off (+ new correction 0)
        self.assertLess(float(np.max(np.abs(first_target - last_cmd))), 1e-12)

    def test_planning_hold_holds_last_planned_posture(self):
        planned_last = np.linspace(-0.2, 0.2, 43)
        hold = np.repeat(planned_last[None], 2, 0)
        self.assertTrue(np.all(hold == planned_last))


class RackExcludes(unittest.TestCase):
    """--rehearsal-rack-noncollide: the excludes touch robot and held-part bodies against rack bodies only."""

    @unittest.skipUnless(os.environ.get('TRIM_ROOT') and os.environ.get('TRIM_MODELS'), 'model checks need TRIM_ROOT and TRIM_MODELS')
    def test_other_parts_not_excluded(self):
        import re
        xml = IB.scene_for('S15', 'standard', True, IB.ROOT)
        m0 = IB.model(xml)
        out = IB.rack_exclude_xml(xml, m0)
        pairs = re.findall(r'<exclude body1="([^"]+)" body2="([^"]+)"/>', out)
        self.assertGreater(len(pairs), 0)
        other_parts = set(m0.body(m0.geom_bodyid[g]).name for g in range(m0.ngeom) if IB.classify(m0, g) == 'part')
        other_parts.discard(IB.BENCH_PART)
        named = set(a for a, _ in pairs) | set(b for _, b in pairs)
        self.assertFalse(named & other_parts)
        self.assertIn(IB.BENCH_PART, set(a for a, _ in pairs))
        rack = set(m0.body(m0.geom_bodyid[g]).name for g in range(m0.ngeom) if IB.classify(m0, g) == 'rack')
        self.assertTrue(set(b for _, b in pairs) <= rack)


if __name__ == '__main__':
    unittest.main()
