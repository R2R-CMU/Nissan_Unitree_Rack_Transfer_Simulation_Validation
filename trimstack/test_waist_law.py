"""Tests of the differential waist law (trimstack/waist_law.py). Offline, no simulation.
Needs TRIM_TEST_G1_MODEL (the robot model XML) and TRIM_TEST_R2_RECORD (the trajectory.npz of run r2; posture from the record).
Run: python -B -I trimstack/test_waist_law.py  (or through the unittest runner)."""
import ast, os, sys, unittest
from types import SimpleNamespace
import numpy as np
import mujoco as mj

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
from trimstack import waist_law as WL  # noqa: E402

MODEL = os.environ.get('TRIM_TEST_G1_MODEL', '')
RECORD = os.environ.get('TRIM_TEST_R2_RECORD', '')
PART_KG = 0.135
PART_COM = np.array([0.0, 0.0, 0.03])


def _posture(t_s):
    z = np.load(RECORD)
    k = int(np.argmin(np.abs(z['time'] - t_s)))
    q = z['qpos'][k]
    return q[7:50].copy(), q[3:7].copy()


class WaistLawTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        if not MODEL or not os.path.exists(MODEL):
            raise AssertionError('TRIM_TEST_G1_MODEL is not set (the test does not skip silently)')
        if not RECORD or not os.path.exists(RECORD):
            raise AssertionError('TRIM_TEST_R2_RECORD is not set (the test does not skip silently)')
        cls.m = mj.MjModel.from_xml_path(MODEL)
        cls.wrist = cls.m.body('right_wrist_yaw_link').id
        cls.j_ref, cls.q_ref = _posture(32.0)
        cls.j_lean, cls.q_lean = _posture(57.0)

    def test_mode_default_off_and_refusal_by_name(self):
        self.assertEqual(WL.mode({}), 'off')
        self.assertEqual(WL.mode({'TRIM_WAIST_LAW': 'diff'}), 'diff')
        with self.assertRaisesRegex(ValueError, 'TRIM_WAIST_LAW must be off'):
            WL.mode({'TRIM_WAIST_LAW': 'on'})

    def test_no_jump_at_the_start_and_zero_offset_at_the_reference(self):
        law = WL.WaistLaw(self.m, PART_KG, PART_COM, self.wrist)
        first = law.offset(self.j_ref, self.q_ref)
        self.assertTrue(np.array_equal(first, np.zeros(2)))          # the first tick is the reference: nothing added
        again = law.offset(self.j_ref, self.q_ref)
        self.assertLess(np.max(np.abs(again)), 1e-12)                  # no change, no offset

    def test_planted_wrong_sign_is_refused_by_the_static_balance(self):
        # the feedforward must equal the needed gravity torque: ff_pick + offset = G(now) exactly (identity, own model);
        # a planted sign error doubles the difference, which the check must see
        law = WL.WaistLaw(self.m, PART_KG, PART_COM, self.wrist)
        law.offset(self.j_ref, self.q_ref)                              # the first tick is the reference
        g0 = law.gravity(self.j_ref, self.q_ref)
        ff_pick = g0[1:]                                                # the fixed feedforward of pick time
        off = law.offset(self.j_lean, self.q_lean)
        need = law.gravity(self.j_lean, self.q_lean)[1:]
        self.assertLess(np.max(np.abs(ff_pick + off - need)), 1e-12)
        wrong = ff_pick - off
        self.assertGreater(np.max(np.abs(wrong - need)), 0.1)           # the wrong sign is seen (offset is above 0.1 Nm)

    def test_is_the_slope_of_the_potential_energy(self):
        # another way to the same torque: potential energy of all bodies and of the part, moved by +-1e-5 rad at each waist joint
        def height(joints, quat):
            d = mj.MjData(self.m); d.qpos[3:7] = quat; d.qpos[7:7 + len(joints)] = joints; mj.mj_kinematics(self.m, d)
            return 9.81 * (self.m.body_mass @ d.xipos[:, 2] + PART_KG * (d.xpos[self.wrist] + d.xmat[self.wrist].reshape(3, 3) @ PART_COM)[2])
        for joints, quat in ((self.j_ref, self.q_ref), (self.j_lean, self.q_lean)):
            slope = []
            for n in WL.ALL_WAIST:
                e = np.zeros(len(joints)); e[int(self.m.joint(n).qposadr[0]) - 7] = 1e-5; slope.append((height(joints + e, quat) - height(joints - e, quat)) / 2e-5)
            self.assertLess(np.max(np.abs(WL.nominal_gravity(self.m, joints, quat, PART_KG, PART_COM, self.wrist) - slope)), 1e-4)

    def test_part_is_included(self):
        with_part = WL.nominal_gravity(self.m, self.j_lean, self.q_lean, PART_KG, PART_COM, self.wrist)
        no_part = WL.nominal_gravity(self.m, self.j_lean, self.q_lean, None, None, self.wrist)
        self.assertGreater(np.max(np.abs(with_part - no_part)[1:]), 0.05)   # roll and pitch change by the part weight

    def test_one_tick_latency_is_small(self):
        # the law reads this tick's measured joints; the reading one millisecond old (record velocity times 1 ms) moves the offset little
        z = np.load(RECORD)
        k = int(np.argmin(np.abs(z['time'] - 57.0)))
        q, q1 = z['qpos'][k], z['qpos'][k + 1]
        dt = float(z['time'][k + 1] - z['time'][k])
        v = (q1[7:50] - q[7:50]) / dt
        law = WL.WaistLaw(self.m, PART_KG, PART_COM, self.wrist)
        law.offset(self.j_ref, self.q_ref)
        now = law.offset(q[7:50], q[3:7])
        old = law.offset(q[7:50] - 0.001 * v, q[3:7])
        self.assertLess(np.max(np.abs(now - old)), 0.01)                # Nm: one millisecond of motion is a small change

    def test_leakage_the_simulator_bias_is_not_read(self):
        # the law must not read simulation data: no qfrc_bias or simulation object in the module, and a garbage simulation state
        # elsewhere changes nothing
        with open(WL.__file__) as f:
            tree = ast.parse(f.read())
        names = {n.attr for n in ast.walk(tree) if isinstance(n, ast.Attribute)} | {n.id for n in ast.walk(tree) if isinstance(n, ast.Name)}
        self.assertNotIn('qfrc_bias', names)
        attrs = {n.attr for n in ast.walk(tree) if isinstance(n, ast.Attribute)}
        self.assertNotIn('mj_step', attrs); self.assertNotIn('mj_forward', attrs)     # no simulation is stepped
        a = WL.nominal_gravity(self.m, self.j_lean, self.q_lean, PART_KG, PART_COM, self.wrist)
        garbage = mj.MjData(self.m); garbage.qfrc_bias[:] = 1e3
        b = WL.nominal_gravity(self.m, self.j_lean, self.q_lean, PART_KG, PART_COM, self.wrist)
        self.assertTrue(np.array_equal(a, b))


class CarryHookTests(unittest.TestCase):
    """The hook in carry.Carry (_waist_apply) with a stub carry: switch off is not called; the first call adds nothing; clip; sign."""
    @classmethod
    def setUpClass(cls):
        if not MODEL or not os.path.exists(MODEL):
            raise AssertionError('TRIM_TEST_G1_MODEL is not set (the test does not skip silently)')
        if not RECORD or not os.path.exists(RECORD):
            raise AssertionError('TRIM_TEST_R2_RECORD is not set (the test does not skip silently)')
        cls.m = mj.MjModel.from_xml_path(MODEL)
        cls.wrist = cls.m.body('right_wrist_yaw_link').id
        cls.j_ref, cls.q_ref = _posture(32.0)
        cls.j_lean, cls.q_lean = _posture(57.0)
        cls.ids = np.array([cls.m.actuator(n).id for n in WL.OUT_JOINTS])

    def _stub(self, sign=1.0):
        from types import SimpleNamespace
        from trimstack import carry as C
        law = WL.WaistLaw(self.m, PART_KG, PART_COM, self.wrist)
        stub = SimpleNamespace(m=self.m, _waist=law, _waist_refused=False, _waist_ids=self.ids, imu=self.q_ref.copy(),
                               pick=SimpleNamespace(arm=SimpleNamespace(root='', limit=np.full(self.m.nu, 50.0))))
        stub.sign = sign
        return stub, C.Carry._waist_apply

    def test_first_call_adds_nothing_and_off_is_not_called(self):
        stub, apply = self._stub()
        tau = np.linspace(-1, 1, self.m.nu)
        obs = SimpleNamespace(joints=self.j_ref)
        out = apply(stub, tau, obs)
        self.assertTrue(np.array_equal(out, tau))                       # the first call is the reference: no jump
        from trimstack import carry as C
        with open(C.__file__) as f:
            src = f.read()
        self.assertIn("if getattr(self, '_waist_mode', 'off') == 'diff':", src)           # the hook runs only with the switch on

    def test_clip_to_the_actuator_limit(self):
        stub, apply = self._stub()
        tau = np.zeros(self.m.nu)
        obs = SimpleNamespace(joints=self.j_ref)
        apply(stub, tau, obs)
        stub.pick.arm.limit = np.full(self.m.nu, 0.01)
        out = apply(stub, tau, SimpleNamespace(joints=self.j_lean))
        self.assertLessEqual(np.max(np.abs(out[self.ids])), 0.01 + 1e-12)

    def test_planted_wrong_sign_is_seen_on_the_hook(self):
        stub, apply = self._stub()
        apply(stub, np.zeros(self.m.nu), SimpleNamespace(joints=self.j_ref))
        out = apply(stub, np.zeros(self.m.nu), SimpleNamespace(joints=self.j_lean))[self.ids]
        off = stub._waist.last[1:]                                     # roll, pitch (Nm), as the hook adds them
        self.assertGreater(np.max(np.abs(off)), 0.1)                   # the lean is large enough to test the sign
        self.assertTrue(np.allclose(out, off, atol=1e-12))              # the hook adds +offset
        self.assertGreater(np.max(np.abs(out + off)), 0.1)             # a planted minus sign would be off by 2x the offset

    def test_part_missing_changes_the_hook(self):
        stub, apply = self._stub()
        apply(stub, np.zeros(self.m.nu), SimpleNamespace(joints=self.j_ref))
        with_part = apply(stub, np.zeros(self.m.nu), SimpleNamespace(joints=self.j_lean))[self.ids]
        stub2, apply2 = self._stub()
        stub2._waist = WL.WaistLaw(self.m, None, None, self.wrist)
        apply2(stub2, np.zeros(self.m.nu), SimpleNamespace(joints=self.j_ref))
        no_part = apply2(stub2, np.zeros(self.m.nu), SimpleNamespace(joints=self.j_lean))[self.ids]
        self.assertGreater(np.max(np.abs(with_part - no_part)), 0.05)


class CarryFrameTests(CarryHookTests):
    """The hook through the own W: the part centre is taken in the wrist frame, once, at the first call; no own W is refused by name."""
    def test_refused_without_the_own_part_pose(self):
        stub, apply = self._stub()
        del stub._waist
        stub._waist = None
        told = []; mirrored, large, moved = np.diag([1., 1., -1., 1.]), np.diag([50., 50., 50., 1.]), np.eye(4); moved[3, 0] = .1
        for last, why, live in ((None, 'missing', True), ((np.full((4, 4), np.nan),), 'not finite', True), (None, 'missing', False), ((np.eye(4)[:3],), 'not a 4 x 4 matrix', True), ((large,), 'not a pose', True), ((mirrored,), 'not a pose', True), ((moved,), 'not a pose', True)):
            with self.subTest(why, run_b=live):
                stub._last_own = last; stub._waist_refused = False; told.clear()
                stub._cont = SimpleNamespace(insert=dict(run_b=SimpleNamespace(refuse_from_outside=told.append)) if live else None, fail=lambda r: told.append('END ' + r))
                tau = np.linspace(-1, 1, self.m.nu)
                for joints in (self.j_ref, self.j_lean):          # no error in the control tick, told once, torque as without the switch
                    self.assertTrue(np.array_equal(apply(stub, tau, SimpleNamespace(joints=joints)), tau))
                self.assertEqual(len(told), 1); self.assertIn('own part pose W at the take-over of the legs: ' + why, told[0]); self.assertEqual(told[0].startswith('END FAILED: '), not live)

    def test_centre_of_mass_is_taken_in_the_wrist_frame_once(self):
        from unittest import mock
        from trimstack import arm_fk
        stub, apply = self._stub()
        del stub._waist
        stub._waist = None
        W = np.eye(4); W[:3, :3] = WL_R = np.array([[0.0, -1, 0], [1, 0, 0], [0, 0, 1]]); W[:3, 3] = [0.3, 0.1, -0.1]
        stub._last_own = (W.copy(), np.zeros(3), np.array([1.0, 0, 0, 0]), 'own')
        live = SimpleNamespace(waist_added=None); stub._cont = SimpleNamespace(insert=dict(run_b=live))
        with mock.patch.object(arm_fk, 'part_scene_json', return_value=(0.135, np.array([0.0, 0.0, 0.03]))):
            apply(stub, np.zeros(self.m.nu), SimpleNamespace(joints=self.j_ref))
        self.assertEqual(live.waist_added, dict(calls=1, roll_nm=0., pitch_nm=0.))      # what the law added goes into the log of the run
        want = W[:3, :3] @ np.array([0.0, 0.0, 0.03]) + W[:3, 3]
        self.assertTrue(np.allclose(stub._waist.part_com, want))
        stub._last_own = (np.eye(4), np.zeros(3), np.array([1.0, 0, 0, 0]), 'own')      # a later W does not change the law
        apply(stub, np.zeros(self.m.nu), SimpleNamespace(joints=self.j_lean))
        self.assertTrue(np.allclose(stub._waist.part_com, want))
        off = np.abs(stub._waist.last[1:]); self.assertGreater(off.max(), .1); self.assertEqual(live.waist_added, dict(calls=2, roll_nm=off[0], pitch_nm=off[1])); apply(stub, np.zeros(self.m.nu), SimpleNamespace(joints=self.j_ref)); self.assertEqual(live.waist_added, dict(calls=3, roll_nm=off[0], pitch_nm=off[1]))      # the largest, not the last


if __name__ == '__main__':
    unittest.main()
