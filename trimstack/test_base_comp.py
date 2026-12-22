"""Unit tests for base-motion compensation (base_comp.py) and the settle wait (insert_stand.SettleWait).

Model checks need TRIM_ROOT (the design root with approach.xml); they skip with the reason otherwise. The settle-wait and
base-estimate checks need no model.
"""
import os
import pathlib
import unittest

import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation

from trimstack import base_comp as bc
from trimstack.insert_stand import SettleWait


def _quat_z(deg):
    x = Rotation.from_euler('z', deg, degrees=True).as_quat()        # xyzw
    return np.array([x[3], x[0], x[1], x[2]])                          # wxyz


class BaseEstimateTest(unittest.TestCase):
    def test_base_pose_is_relative_to_plan(self):
        p = bc.base_pose(odo_now=[1.2, -0.4], odo_plan=[1.0, -0.1], quat_now=[1, 0, 0, 0])
        np.testing.assert_allclose(p[:3], [0.2, -0.3, 0.0], atol=1e-12)
        np.testing.assert_allclose(p[3:], [1, 0, 0, 0])

    def test_settle_wait_settles_on_flat_yaw(self):
        sw = SettleWait(thr_deg_s=0.5, window_s=1.0, timeout_s=10.0)
        status = 'wait'
        for k in range(0, 300):
            t = 0.1 * k
            status = sw.update(t, np.radians(3.0))            # constant yaw: rate 0
            if status != 'wait':
                break
        self.assertEqual(status, 'settled')
        self.assertLess(t, 1.5)                                # a flat yaw settles after one window

    def test_settle_wait_times_out_on_yaw_ramp(self):
        sw = SettleWait(thr_deg_s=0.5, window_s=1.0, timeout_s=10.0)
        status = 'wait'
        for k in range(0, 300):
            t = 0.1 * k
            status = sw.update(t, np.radians(2.0 * t))        # 2 deg/s, never below 0.5
            if status != 'wait':
                break
        self.assertEqual(status, 'timeout')
        self.assertGreaterEqual(t, 10.0 - 1e-9)


class BaseCompModelTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        root = os.environ.get('TRIM_ROOT')
        if not root or not (pathlib.Path(root) / 'approach.xml').exists():
            raise unittest.SkipTest('needs TRIM_ROOT with approach.xml (design root)')
        cls.m = mj.MjModel.from_xml_path(str(pathlib.Path(root) / 'approach.xml'))
        cls.order = np.array([cls.m.jnt_qposadr[cls.m.actuator_trnid[a, 0]] - 7 for a in range(cls.m.nu)], int)

    def _posture(self):
        # a mid-range arm posture on the correction joints (the joint ranges keep it inside the limits)
        q = np.zeros(43)
        for a in bc.correction_joints(self.m):
            lo, hi = self.m.jnt_range[self.m.actuator_trnid[a, 0]]
            q[self.order[a]] = 0.5 * (lo + hi) if np.isfinite(lo) and hi > lo else 0.
        return q

    def _apply(self, comp, q_plan_joint, delta_act):
        q = q_plan_joint.copy()
        for k, a in enumerate(comp.acts):
            q[comp.qidx[k]] += delta_act[a]
        return q

    def _hand(self, base7, q43, body):
        d = mj.MjData(self.m)
        d.qpos[:7] = base7
        d.qpos[7:] = q43
        mj.mj_kinematics(self.m, d)
        return d.xpos[body].copy(), d.xmat[body].reshape(3, 3).copy()

    def test_yaw_ramp_keeps_hand_fixed_in_world(self):
        comp = bc.BaseComp(self.m)
        q_plan = self._posture()
        quat0 = np.array([1., 0, 0, 0])
        comp.capture(0.0, quat0, [0.0, 0.0])
        base_plan = bc.base_pose([0.0, 0.0], [0.0, 0.0], quat0)
        p_ref, R_ref = self._hand(base_plan, q_plan, comp.body)
        worst_pos = worst_rot = 0.0
        uncompensated = 0.0
        for k in range(1, 51):
            yaw = 1.5 * k / 50.0                                     # ramp to 1.5 deg, bound is 15 mm / 2 deg
            quat = _quat_z(yaw)
            delta = comp.delta(0.02 * k, 20 * k, quat, [0.0, 0.0], q_plan[self.order], self.order)
            q_c = self._apply(comp, q_plan, delta)
            base_now = bc.base_pose([0.0, 0.0], [0.0, 0.0], quat)
            p_c, R_c = self._hand(base_now, q_c, comp.body)
            p_u, _ = self._hand(base_now, q_plan, comp.body)
            worst_pos = max(worst_pos, float(np.linalg.norm(p_c - p_ref)))
            worst_rot = max(worst_rot, float(np.degrees(np.linalg.norm(Rotation.from_matrix(R_ref @ R_c.T).as_rotvec()))))
            uncompensated = max(uncompensated, float(np.linalg.norm(p_u - p_ref)))
        self.assertGreater(uncompensated, 0.005, 'the ramp must move the hand without compensation')
        self.assertLess(worst_pos, 0.001, 'compensated hand must stay within 1 mm of its plan-time world pose')
        self.assertLess(worst_rot, 0.2, 'compensated hand must keep its orientation within 0.2 deg')
        self.assertEqual([r for r in comp.log if r[3]], [], 'a 1.5 deg ramp is inside the bound: no clipping recorded')

    def test_large_ramp_is_clipped_and_recorded(self):
        comp = bc.BaseComp(self.m)
        q_plan = self._posture()
        quat0 = np.array([1., 0, 0, 0])
        comp.capture(0.0, quat0, [0.0, 0.0])
        delta = comp.delta(0.0, 0, _quat_z(6.0), [0.0, 0.0], q_plan[self.order], self.order)
        self.assertTrue(comp.log, 'a 6 deg base yaw exceeds the bound and must be recorded')
        self.assertTrue(comp.log[-1][3])
        self.assertIn('bound', comp.log[-1][4])
        self.assertTrue(np.all(np.isfinite(delta)))

    def test_no_truth_input(self):
        """Weak check: the compensation depends on the sensor inputs (IMU quaternion, leg odometry) and the joint targets.
        A separate MjData with a moved truth base is not read by delta(); the plumbing from Bench.run is not exercised here."""
        comp = bc.BaseComp(self.m)
        q_plan = self._posture()
        quat0 = np.array([1., 0, 0, 0])
        comp.capture(0.0, quat0, [0.0, 0.0])
        truth = mj.MjData(self.m)
        out = []
        for shift in (0.0, 0.3):
            truth.qpos[:7] = [shift, -shift, 0.78, 1, 0, 0, 0]           # the truth base the bench would hold
            comp.every = 1
            out.append(comp.delta(0.0, 0, _quat_z(1.0), [0.01, -0.02], q_plan[self.order], self.order).copy())
        np.testing.assert_array_equal(out[0], out[1])

    def test_clip_log_is_throttled(self):
        comp = bc.BaseComp(self.m)
        q_plan = self._posture()
        comp.capture(0.0, np.array([1., 0, 0, 0]), [0.0, 0.0])
        for k in range(0, 100):                                   # 2 s of recomputes at 50 Hz with the bound exceeded
            comp.delta(0.02 * k, 20 * k, _quat_z(6.0), [0.0, 0.0], q_plan[self.order], self.order)
        self.assertLessEqual(len(comp.log), 3, 'one clipped row per second, not per recompute')

    def test_delta_is_zero_before_capture(self):
        comp = bc.BaseComp(self.m)
        delta = comp.delta(0.0, 0, _quat_z(2.0), [0.0, 0.0], self._posture()[self.order], self.order)
        self.assertFalse(np.any(delta))


class TiltGateTest(unittest.TestCase):
    """The level gate: default band (pitch -3..+1) and the tilt rule (|pitch| <= 8 deg, TRIM_PLACE_TILT_GATE)."""

    @staticmethod
    def _q(pitch_deg):
        x = Rotation.from_euler('ZYX', [0., pitch_deg, 0.], degrees=True).as_quat()   # xyzw
        return np.array([x[3], x[0], x[1], x[2]])

    def _run(self, pitch_deg, tilt):
        from trimstack import transfer_place as tp
        g = tp.LevelGate(0.0, tilt=tilt)
        status = 'wait'
        for k in range(0, 40):
            status, _ = g.update(0.1 * k, self._q(pitch_deg))
            if status != 'wait':
                break
        return status

    def test_band_rule_rejects_extended_tilt(self):
        self.assertEqual(self._run(4.0, tilt=False), 'wait')

    def test_tilt_rule_passes_settled_tilt_within_bound(self):
        self.assertEqual(self._run(4.0, tilt=True), 'ready')

    def test_tilt_rule_hard_bound(self):
        self.assertEqual(self._run(9.0, tilt=True), 'wait')



class BoundsGuardTest(unittest.TestCase):
    """NOTES 39bv: bound-dependent reason text, waist switch, joint-cap log, and the guard (latched freeze on departure
    and speed; absolute clearance logged only). Model checks need TRIM_ROOT; the guard checks need no model."""

    @classmethod
    def setUpClass(cls):
        root = os.environ.get('TRIM_ROOT')
        if not root or not (pathlib.Path(root) / 'approach.xml').exists():
            raise unittest.SkipTest('needs TRIM_ROOT with approach.xml (design root)')
        cls.m = mj.MjModel.from_xml_path(str(pathlib.Path(root) / 'approach.xml'))
        cls.order = np.array([cls.m.jnt_qposadr[cls.m.actuator_trnid[a, 0]] - 7 for a in range(cls.m.nu)], int)

    def _posture(self):
        q = np.zeros(43)
        for a in bc.correction_joints(self.m):
            lo, hi = self.m.jnt_range[self.m.actuator_trnid[a, 0]]
            q[self.order[a]] = 0.5 * (lo + hi) if np.isfinite(lo) and hi > lo else 0.
        return q

    def test_reason_text_follows_the_bound(self):
        comp = bc.BaseComp(self.m, pos_bound=0.080, rot_bound=np.radians(11.0))
        comp.capture(0.0, np.array([1., 0, 0, 0]), [0.0, 0.0])
        comp.delta(0.0, 0, _quat_z(20.0), [0.0, 0.0], self._posture()[self.order], self.order)
        self.assertTrue(comp.log)
        self.assertIn('80 mm or 11 deg', comp.log[-1][4])
        self.assertNotIn('15 mm', comp.log[-1][4])

    def test_default_bound_text_unchanged(self):
        comp = bc.BaseComp(self.m)
        self.assertIn('15 mm or 2 deg', comp.reason)

    def test_no_waist_excludes_waist_joints(self):
        with_w = bc.correction_joints(self.m, True)
        no_w = bc.correction_joints(self.m, False)
        names = [self.m.joint(self.m.actuator_trnid[a, 0]).name for a in no_w]
        self.assertFalse(any('waist' in n for n in names))
        self.assertEqual(len(with_w) - len(no_w), 3)
        self.assertEqual(bc.BaseComp(self.m, use_waist=False).acts.tolist(), no_w.tolist())

    def test_joint_cap_hit_is_logged(self):
        comp = bc.BaseComp(self.m, pos_bound=0.5, rot_bound=np.radians(60.0))     # bounds do not clip; the cap may
        comp.capture(0.0, np.array([1., 0, 0, 0]), [0.0, 0.0])
        for k in range(20):
            comp.delta(0.02 * k, 20 * k, _quat_z(40.0), [0.0, 0.0], self._posture()[self.order], self.order)
        self.assertTrue(comp.cap_log, 'a 40 deg base yaw needs more than the 0.15 rad cap: the cap hit must be recorded')
        self.assertIn('joint cap', comp.cap_log[0][2])

    def test_guard_clearance_is_logged_not_used(self):
        comp = bc.BaseComp(self.m)
        comp.guard_update(0.0, 5.0, [0., 0., 0.])          # 5 mm absolute clearance: logged only
        comp.guard_update(0.1, 5.0, [0., 0., 0.])
        self.assertIsNone(comp.freeze)
        self.assertEqual(comp.guard_rows[0][1], 5.0)

    def test_guard_freezes_on_departure_and_latches(self):
        comp = bc.BaseComp(self.m)
        comp.capture(0.0, np.array([1., 0, 0, 0]), [0.0, 0.0])
        comp.guard_update(0.0, 100.0, [0., 0., 0.])
        comp.guard_update(0.1, 100.0, [0.02, 0., 0.])       # 20 mm departure from the hold-start hand
        self.assertIsNotNone(comp.freeze)
        self.assertIn('departure', comp.freeze['reason'])
        self.assertLess(comp.freeze['t'], 0.2)
        comp.guard_update(0.2, 100.0, [0., 0., 0.])          # back at the start: the freeze stays latched
        self.assertIsNotNone(comp.freeze)

    def test_guard_freezes_on_speed(self):
        comp = bc.BaseComp(self.m)
        comp.guard_update(0.0, 100.0, [0., 0., 0.])                  # reference
        for k in range(1, 11):
            t = 0.1 * k                                              # +14 / -14 mm alternating: departure 14 mm (under 15),
            x = 0.014 if k % 2 else -0.014                           # but 28 mm per 0.5 s window = 56 mm/s
            comp.guard_update(t, 100.0, [x, 0., 0.])
        self.assertIsNotNone(comp.freeze)
        self.assertIn('speed', comp.freeze['reason'])

    def test_planted_path_capture_pose_then_freeze(self):
        """The planted path calls capture_pose and delta_pose (restored after the 39bv review); freeze then holds the delta."""
        comp = bc.BaseComp(self.m)
        q_plan = self._posture()
        base7 = np.array([0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0])
        comp.capture_pose(0.0, base7)
        d0 = comp.delta_pose(0.0, 0, base7.copy(), q_plan[self.order], self.order).copy()
        comp.guard_update(0.0, 100.0, [0., 0., 0.])
        comp.guard_update(0.1, 100.0, [0.05, 0., 0.])
        d1 = comp.delta_pose(0.2, 200, base7 + np.r_[0.01, 0, 0, 0, 0, 0, 0], q_plan[self.order], self.order).copy()
        self.assertIsNotNone(comp.freeze)
        np.testing.assert_array_equal(d0, d1)

    def test_frozen_delta_is_held(self):
        comp = bc.BaseComp(self.m)
        q_plan = self._posture()
        comp.capture(0.0, np.array([1., 0, 0, 0]), [0.0, 0.0])
        d0 = comp.delta(0.0, 0, _quat_z(1.0), [0.0, 0.0], q_plan[self.order], self.order).copy()
        comp.guard_update(0.0, 100.0, [0., 0., 0.])
        comp.guard_update(0.1, 100.0, [0.05, 0., 0.])          # freeze
        d1 = comp.delta(0.2, 200, _quat_z(5.0), [0.0, 0.0], q_plan[self.order], self.order).copy()
        np.testing.assert_array_equal(d0, d1)


class BenchFlagTest(unittest.TestCase):
    """NOTES 39bv: the new bench flags parse, and their combination checks refuse bad input before any run (no launch)."""

    def _err(self, *args):
        import subprocess, sys
        r = subprocess.run([sys.executable, '-B', '-m', 'trimstack.insert_bench'] + list(args), capture_output=True, text=True,
                           timeout=110, cwd=str(pathlib.Path(__file__).resolve().parent.parent))
        return r.returncode, r.stderr

    def test_bound_pair_is_required_together(self):
        code, err = self._err('--base-comp', '--base-comp-bound-mm', '80', '--out', 'unused')
        self.assertEqual(code, 2)
        self.assertIn('given together', err)

    def test_guard_needs_policy_in_hand_and_planted_base(self):
        code, err = self._err('--base-comp', '--base-comp-guard', '--out', 'unused')
        self.assertEqual(code, 2)
        self.assertIn('--base-comp-guard needs', err)

    def test_39bw_flags_need_base_comp(self):
        code, err = self._err('--base-comp-lead-tau', '0.037', '--out', 'unused')
        self.assertEqual(code, 2)
        self.assertIn('need --base-comp', err)

    def test_no_waist_needs_base_comp(self):
        code, err = self._err('--base-comp-no-waist', '--out', 'unused')
        self.assertEqual(code, 2)
        self.assertIn('--base-comp-no-waist needs --base-comp', err)


class PlannedLeadWaistTest(unittest.TestCase):
    """NOTES 39bw: default-off lead term and waist low-pass. Model checks need TRIM_ROOT."""

    @classmethod
    def setUpClass(cls):
        root = os.environ.get('TRIM_ROOT')
        if not root or not (pathlib.Path(root) / 'approach.xml').exists():
            raise unittest.SkipTest('needs TRIM_ROOT with approach.xml (design root)')
        cls.m = mj.MjModel.from_xml_path(str(pathlib.Path(root) / 'approach.xml'))
        cls.order = np.array([cls.m.jnt_qposadr[cls.m.actuator_trnid[a, 0]] - 7 for a in range(cls.m.nu)], int)

    def _posture(self):
        q = np.zeros(43)
        for a in bc.correction_joints(self.m):
            lo, hi = self.m.jnt_range[self.m.actuator_trnid[a, 0]]
            q[self.order[a]] = 0.5 * (lo + hi) if np.isfinite(lo) and hi > lo else 0.
        return q

    def _run(self, comp, yaw_end_deg=2.0, steps=12, dt=0.01):
        q_plan = self._posture()
        comp.capture(0.0, np.array([1., 0, 0, 0]), [0.0, 0.0])
        out = None
        for k in range(1, steps + 1):
            t = dt * k
            out = comp.delta(t, int(round(t * 1000)), _quat_z(yaw_end_deg * k / steps), [0.0, 0.0], q_plan[self.order], self.order)
        return out.copy()

    def test_lead_zero_is_unchanged(self):
        a = self._run(bc.BaseComp(self.m, every=10))
        b = self._run(bc.BaseComp(self.m, every=10, lead_tau=0.0))
        np.testing.assert_array_equal(a, b)

    def test_lead_moves_the_command_ahead_of_the_motion(self):
        a = self._run(bc.BaseComp(self.m, every=10))
        b = self._run(bc.BaseComp(self.m, every=10, lead_tau=0.037))
        self.assertGreater(np.linalg.norm(b - a), 1e-6, 'the lead must change the command while the offset is moving')
        self.assertTrue(np.all(np.isfinite(b)))

    def test_waist_lp_keeps_the_waist_slow_and_the_arm_takes_the_rest(self):
        comp = bc.BaseComp(self.m, every=10, waist_lp_tau=1.0)
        out = self._run(comp)
        wcols = [a for a in comp.acts if 'waist' in self.m.joint(self.m.actuator_trnid[a, 0]).name]
        acols = [a for a in comp.acts if a not in wcols]
        self.assertTrue(wcols and acols)
        self.assertLess(max(abs(out[a]) for a in wcols), max(abs(out[a]) for a in acols) + 1e-6)
        self.assertTrue(np.all(np.isfinite(out)))

    def test_waist_lp_needs_the_waist(self):
        with self.assertRaises(ValueError):
            bc.BaseComp(self.m, use_waist=False, waist_lp_tau=1.0)


class Review39bwTest(unittest.TestCase):
    """NOTES 39bw review fixes: the waist low-pass keeps the hand on the planned pose, the lead is exact and clipped, and the
    freeze holds the offset without the lead."""

    @classmethod
    def setUpClass(cls):
        root = os.environ.get('TRIM_ROOT')
        if not root or not (pathlib.Path(root) / 'approach.xml').exists():
            raise unittest.SkipTest('needs TRIM_ROOT with approach.xml (design root)')
        cls.m = mj.MjModel.from_xml_path(str(pathlib.Path(root) / 'approach.xml'))
        cls.order = np.array([cls.m.jnt_qposadr[cls.m.actuator_trnid[a, 0]] - 7 for a in range(cls.m.nu)], int)
        cls.body = cls.m.body(bc.HAND_BODY).id

    def _posture(self):
        q = np.zeros(43)
        for a in bc.correction_joints(self.m):
            lo, hi = self.m.jnt_range[self.m.actuator_trnid[a, 0]]
            q[self.order[a]] = 0.5 * (lo + hi) if np.isfinite(lo) and hi > lo else 0.
        return q

    def _hand(self, base7, q43):
        d = mj.MjData(self.m)
        d.qpos[:7] = base7
        d.qpos[7:] = q43
        mj.mj_kinematics(self.m, d)
        return d.xpos[self.body].copy()

    def test_waist_lp_keeps_the_hand_on_the_planned_pose(self):
        comp = bc.BaseComp(self.m, every=10, waist_lp_tau=1.0)
        q_plan = self._posture()
        quat0 = np.array([1., 0, 0, 0])
        comp.capture(0.0, quat0, [0.0, 0.0])
        base_plan = bc.base_pose([0.0, 0.0], [0.0, 0.0], quat0)
        p_ref = self._hand(base_plan, q_plan)
        worst = 0.0
        for k in range(1, 201):
            t = 0.01 * k
            yaw = 2.0 * min(1.0, t)                       # 2 deg ramp in 1 s, then hold
            quat = _quat_z(yaw)
            out = comp.delta(t, int(round(t * 1000)), quat, [0.0, 0.0], q_plan[self.order], self.order).copy()
            q_c = q_plan.copy()
            for a in range(self.m.nu):
                q_c[self.order[a]] += out[a]
            worst = max(worst, float(np.linalg.norm(self._hand(bc.base_pose([0.0, 0.0], [0.0, 0.0], quat), q_c) - p_ref)))
        self.assertLess(worst, 1e-4, 'W must keep the hand on its planned pose (review finding 1): %.6f m' % worst)

    def test_lead_is_exact_and_respects_the_cap(self):
        comp = bc.BaseComp(self.m, every=10, lead_tau=0.037)
        ref = bc.BaseComp(self.m, every=10)
        q_plan = self._posture()
        for c in (comp, ref):
            c.capture(0.0, np.array([1., 0, 0, 0]), [0.0, 0.0])
        o1 = o2 = None
        for k in (1, 2):
            t = 0.01 * k
            quat = _quat_z(0.5 * k)
            r = ref.delta(t, int(round(t * 1000)), quat, [0.0, 0.0], q_plan[self.order], self.order).copy()
            l = comp.delta(t, int(round(t * 1000)), quat, [0.0, 0.0], q_plan[self.order], self.order).copy()
            if k == 1:
                o1 = r
            else:
                o2 = r
                expect = o2 + 0.037 * (o2 - o1) / 0.01
                np.testing.assert_allclose(l, expect, atol=1e-9)
        big = bc.BaseComp(self.m, every=10, lead_tau=0.5, pos_bound=0.5, rot_bound=1.0)
        big.capture(0.0, np.array([1., 0, 0, 0]), [0.0, 0.0])
        worst = 0.0
        for k in range(1, 120):
            t = 0.01 * k
            out = big.delta(t, int(round(t * 1000)), _quat_z(0.0), [0.2 * t, 0.0], q_plan[self.order], self.order)
            for a in big.acts:
                worst = max(worst, abs(out[a]))
        self.assertLessEqual(worst, bc.MAX_TOTAL_RAD + 1e-9, 'the lead must not push the offset past the joint cap')
        self.assertTrue(any('lead' in str(row[2]) for row in big.cap_log), 'a lead clip must be logged')

    def test_freeze_holds_the_offset_without_the_lead_on_every_tick(self):
        comp = bc.BaseComp(self.m, every=10, lead_tau=0.037)
        q_plan = self._posture()
        comp.capture(0.0, np.array([1., 0, 0, 0]), [0.0, 0.0])
        comp.delta(0.01, 10, _quat_z(np.radians(1.0)), [0.0, 0.0], q_plan[self.order], self.order)
        comp.delta(0.02, 20, _quat_z(np.radians(2.0)), [0.0, 0.0], q_plan[self.order], self.order)
        raw = comp.delta_raw.copy()
        comp.guard_update(0.02, 100.0, [0., 0., 0.])
        comp.guard_update(0.03, 100.0, [0.05, 0., 0.])       # departure freeze
        held = comp.delta_pose(0.5, 500, bc.base_pose([0.0, 0.0], [0.0, 0.0], _quat_z(np.radians(9.0))), q_plan[self.order], self.order)
        np.testing.assert_array_equal(held, raw)
        plain = comp.delta(0.51, 501, _quat_z(np.radians(9.0)), [0.0, 0.0], q_plan[self.order], self.order)
        np.testing.assert_array_equal(plain, raw)



class Rehearsal39byTest(unittest.TestCase):
    """NOTES 39by (default off): plan-relative guard reference, stand-off offset (ramped, frame-mapped, in the solve)."""

    @classmethod
    def setUpClass(cls):
        root = os.environ.get('TRIM_ROOT')
        if not root or not (pathlib.Path(root) / 'approach.xml').exists():
            raise unittest.SkipTest('needs TRIM_ROOT with approach.xml (design root)')
        cls.m = mj.MjModel.from_xml_path(str(pathlib.Path(root) / 'approach.xml'))
        cls.order = np.array([cls.m.jnt_qposadr[cls.m.actuator_trnid[a, 0]] - 7 for a in range(cls.m.nu)], int)
        cls.base = np.array([-0.45, 0.0725, 0.78567367, 0.99954546, 0.00130672, -0.03011928, 0.00003938])

    def _posture(self):
        q = np.zeros(43)
        for a in bc.correction_joints(self.m):
            lo, hi = self.m.jnt_range[self.m.actuator_trnid[a, 0]]
            q[self.order[a]] = 0.5 * (lo + hi) if np.isfinite(lo) and hi > lo else 0.
        return q

    def test_guard_relative_to_plan_freezes_on_tracking_error_only(self):
        comp = bc.BaseComp(self.m, every=10)
        plan = np.array([0.5, 0.1, 1.0])
        for k in range(0, 60):
            p = plan + np.array([0.001 * k, 0., 0.])
            comp.guard_update(0.01 * k, None, p, plan_hand_pos=p)
        self.assertIsNone(comp.freeze, 'a hand that follows the plan must not freeze')
        comp.guard_update(1.0, None, plan + np.array([0.02, 0., 0.]), plan_hand_pos=plan)
        self.assertIsNotNone(comp.freeze)
        self.assertGreater(comp.freeze['value'], 15.0)

    def test_guard_relative_slow_tracking_error_does_not_freeze(self):
        comp = bc.BaseComp(self.m, every=10)
        plan = np.array([0.5, 0.1, 1.0])
        for k in range(0, 100):                 # tracking error drifts 0.1 mm per 10 ms (10 mm/s), 10 mm in total
            comp.guard_update(0.01 * k, None, plan + np.array([0.0001 * k, 0., 0.]), plan_hand_pos=plan)
        self.assertIsNone(comp.freeze)

    def test_hold_start_reference_still_default(self):
        comp = bc.BaseComp(self.m, every=10)
        p = np.array([0.5, 0.1, 1.0])
        comp.guard_update(0.0, None, p)
        comp.guard_update(0.5, None, p + np.array([0.02, 0., 0.]))
        self.assertIsNotNone(comp.freeze, 'the default guard still uses the hold-start reference')

    def test_standoff_is_in_the_solve_target(self):
        c = bc.BaseComp(self.m, every=10, standoff=[0.04, 0., 0.])
        c.capture(0.0, np.array([1., 0, 0, 0]), [0.0, 0.0])
        c.plan = dict(t=0.0, base=self.base.copy(), odo=np.zeros(2))
        c.plan_frame = self.base.copy()
        q = self._posture()
        _, info = c.solve(self.base, q)          # the hand at the plan base; the target is 40 mm away along x
        self.assertGreater(info['req_pos_mm'], 39.0)
        self.assertLess(info['req_pos_mm'], 41.0)

    def test_standoff_ramps_in_and_is_zero_before_the_capture(self):
        c = bc.BaseComp(self.m, every=10, standoff=[0.04, 0., 0.])
        c.plan = dict(t=2.0, base=self.base.copy(), odo=np.zeros(2))
        self.assertAlmostEqual(c.standoff_factor(2.0), 0.0)
        self.assertAlmostEqual(c.standoff_factor(2.0 + bc.STANDOFF_RAMP_S / 2), 0.5)
        self.assertAlmostEqual(c.standoff_factor(9.0), 1.0)
        self.assertLessEqual(0.1 / bc.STANDOFF_RAMP_S, bc.FREEZE_SPEED_MM_S / 1e3 + 1e-12)   # 100 mm ramp stays below 50 mm/s

    def test_standoff_frame_mapping_matches_the_guard(self):
        from scipy.spatial.transform import Rotation as Rot
        def T(p7):
            q = np.asarray(p7, float)
            M = np.eye(4); M[:3, :3] = Rot.from_quat([q[4], q[5], q[6], q[3]]).as_matrix(); M[:3, 3] = q[:3]
            return M
        plan = self.base.copy()
        cap = np.r_[0.2, -0.1, 0.5, np.cos(0.1), 0.0, 0.0, np.sin(0.1)]     # estimator frame yawed relative to the plan
        c = bc.BaseComp(self.m, every=10, standoff=[0.04, 0., 0.])
        c.plan = dict(t=0.0, base=cap, odo=np.zeros(2)); c.plan_frame = plan
        s_cap = c.standoff_cap(10.0)
        H_cap = np.array([0.3, 0.2, 1.0, 1.0])
        plan_T, cap_T = T(plan), T(cap)
        H_plan = (plan_T @ np.linalg.inv(cap_T) @ H_cap)[:3]
        H_back = (cap_T @ np.linalg.inv(plan_T) @ np.r_[H_plan + np.array([0.04, 0., 0.]), 1.0])[:3]
        np.testing.assert_allclose(H_back - H_cap[:3], s_cap, atol=1e-9)

    def test_standoff_zero_is_the_default_target(self):
        c0 = bc.BaseComp(self.m, every=10)
        c2 = bc.BaseComp(self.m, every=10, standoff=[0., 0., 0.])
        np.testing.assert_allclose(c0.planned_hand(self.base, np.zeros(43), 5.0), c2.planned_hand(self.base, np.zeros(43), 5.0))

    def test_standoff_is_passed_to_the_waist_arm_solver(self):
        c = bc.BaseComp(self.m, every=10, waist_lp_tau=0.5, standoff=[0.01, 0., 0.])
        self.assertTrue(np.allclose(c._arm.standoff, c.standoff))

if __name__ == '__main__':
    unittest.main()
