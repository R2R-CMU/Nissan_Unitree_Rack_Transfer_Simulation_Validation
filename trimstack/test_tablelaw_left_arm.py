"""Left arm in the gravity term of the leg law (tablelaw.py; TRIM_LEFT_ARM_TERM is read by armhold_law.ArmTableLaw). On the real call path ArmTableLaw.start and step, with a small made-up
table: gains zero, u0 zero, so the torque is the gravity term alone. No simulation step. Env: TRIM_ROOT (workcell root with approach.xml); skips if unset."""
import os, sys
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, os.path.dirname(HERE))
import unittest  # noqa: E402
from unittest import mock  # noqa: E402
import numpy as np  # noqa: E402
import mujoco  # noqa: E402
from trimstack import armhold_law as AH, standlqr as LQ, tablelaw as TL  # noqa: E402

ROOT = os.environ.get('TRIM_ROOT')
WRIST = 'right_wrist_yaw_link'
LEFT = dict(left_shoulder_pitch_joint=0.2, left_shoulder_roll_joint=0.2, left_shoulder_yaw_joint=0.0, left_elbow_joint=0.6,       # own list, not the one under test
            left_wrist_roll_joint=0.0, left_wrist_pitch_joint=0.0, left_wrist_yaw_joint=0.0)
RIGHT = dict(zip(LQ.ARM_NAMES, (-0.6, -0.2, 0.1, 0.7, 0.0, 0.1, 0.0)))
LEGS = (('hip_pitch', -0.1), ('knee', 0.3), ('ankle_pitch', -0.2))


class Setting(unittest.TestCase):
    def test_values(self):
        for env, want in (({}, False), ({'TRIM_LEFT_ARM_TERM': ''}, False), ({'TRIM_LEFT_ARM_TERM': '0'}, False), ({'TRIM_LEFT_ARM_TERM': '1'}, True)):
            self.assertIs(TL.left_arm_setting(env), want)
        for bad in ('on', 'true', '2', ' 1', '01'):
            with self.assertRaisesRegex(ValueError, 'TRIM_LEFT_ARM_TERM'):
                TL.left_arm_setting({'TRIM_LEFT_ARM_TERM': bad})


@unittest.skipUnless(ROOT, 'TRIM_ROOT unset')
class LeftArmTerm(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.m = m = mujoco.MjModel.from_xml_path(os.path.join(ROOT, 'approach.xml')); cls.adr = lambda _, n: int(m.joint(n).qposadr[0])
        q = m.qpos0.copy(); q[3:7] = (1.0, 0.0, 0.0, 0.0)
        for n, v in {**LEFT, **RIGHT}.items(): q[m.joint(n).qposadr[0]] = v
        for n in LQ.LEG_NAMES: q[m.joint(n).qposadr[0]] = next((v for k, v in LEGS if k in n), 0.0)
        q[m.joint('waist_yaw_joint').qposadr[0]] = 0.3
        cls.q0 = q; cls.M = 0.2 * np.random.default_rng(7).standard_normal((12, 18))

    def law(self, value):
        m, q = self.m, self.q0; n = 3; tile = lambda a: np.tile(np.asarray(a, float), (n,) + (1,) * np.ndim(a)); arm = q[[self.adr(j) for j in LQ.ARM_NAMES]]; wy = q[self.adr('waist_yaw_joint')]
        tb = dict(t=np.arange(n) * 1.0, pel=tile(np.r_[q[:3], 0.0, 0.0, 0.0]), legs=tile(q[[self.adr(j) for j in LQ.LEG_NAMES]]), u0=np.zeros((n, 12)), Kp=np.zeros((n, 12, 14)), M=tile(self.M),
                  V=np.zeros((n, 6, 15)), arm_carry=arm, wy_carry=np.array(wy), q0=q.copy(), arm_rows=tile(arm), wy_rows=np.full(n, wy), RQ=np.zeros((n, 12, 8)), qdd_t=np.arange(n) * 1.0, qdd=np.zeros((n, 8)))
        with mock.patch.dict(os.environ, {} if value is None else {'TRIM_LEFT_ARM_TERM': value}):
            if value is None: os.environ.pop('TRIM_LEFT_ARM_TERM', None)
            law = AH.ArmTableLaw(m, tb, m.body(WRIST).id, 0.135)
        law.start(0.0, q[7:50], q[3:7]); return law

    def tau(self, value, law=None, **move):
        q = self.q0.copy()
        for n, dv in move.items(): q[self.adr(n)] += dv
        law = law or self.law(value); u = law.step(0.5, q[7:50], np.zeros(43), q[3:7], np.zeros(3)); self.assertTrue(np.all(np.abs(u) < 0.95 * law.lim), 'torque near its limit: the test would compare limits'); return u

    def left_weight(self, q):
        """Generalised gravity of the bodies of the left arm and hand from their masses and centres (not through the law and not through mj_rne)."""
        m = self.m; d = mujoco.MjData(m); d.qpos[:] = q; mujoco.mj_kinematics(m, d); mujoco.mj_comPos(m, d); top = m.body('left_shoulder_pitch_link').id; out = np.zeros(m.nv)
        for b in range(m.nbody):
            a = b
            while a and a != top: a = m.body_parentid[a]
            if a == top:
                jp = np.zeros((3, m.nv)); mujoco.mj_jacBodyCom(m, d, jp, None, b); out += -m.body_mass[b] * (m.opt.gravity @ jp)
        return out

    def expected(self, **move):
        """What the law misses without the term: change of the weight of the left arm with its real joints, minus the same with the joints at zero."""
        ref = self.m.qpos0.copy(); ref[0:3] = self.q0[0:3]
        for n in list(LQ.LEG_NAMES) + list(LQ.ARM_NAMES) + ['waist_yaw_joint']: ref[self.adr(n)] = self.q0[self.adr(n)]
        out = 0.0
        for sign, real in ((1.0, True), (-1.0, False)):
            a, b = ref.copy(), ref.copy()
            for n, dv in move.items():
                if n not in LEFT: b[self.adr(n)] += dv
            if real:
                for n in LEFT: a[self.adr(n)] = self.q0[self.adr(n)]; b[self.adr(n)] = self.q0[self.adr(n)] + move.get(n, 0.0)
            out = out + sign * (self.left_weight(b) - self.left_weight(a))
        dofs = np.r_[0:6, [self.m.joint(n).dofadr[0] for n in LQ.LEG_NAMES]]
        return self.M @ out[dofs]

    def test_off_is_the_default_and_does_not_read_the_left_arm(self):
        a = self.tau(None, waist_yaw_joint=0.1)
        self.assertTrue(np.array_equal(a, self.tau('0', waist_yaw_joint=0.1)))
        self.assertTrue(np.array_equal(a, self.tau('0', waist_yaw_joint=0.1, left_shoulder_pitch_joint=0.3, left_elbow_joint=-0.2)))

    def test_only_the_arm_hold_law_reads_the_switch(self):
        with mock.patch.dict(os.environ, {'TRIM_LEFT_ARM_TERM': '1'}):
            tb = dict(t=[0.0, 1.0], pel=np.zeros((2, 6)), legs=np.zeros((2, 12)), u0=np.zeros((2, 12)), Kp=np.zeros((2, 12, 14)), M=np.zeros((2, 12, 18)), V=np.zeros((2, 6, 15)), arm_carry=np.zeros(7), wy_carry=0.0, q0=self.q0)
            self.assertIs(TL.TableLaw(self.m, tb, self.m.body(WRIST).id, 0.135).left_on, False)
        self.assertIs(self.law('1').left_on, True)
        with self.assertRaisesRegex(ValueError, 'TRIM_LEFT_ARM_TERM'): self.law('yes')

    def test_on_the_row_nothing_changes(self):
        self.assertTrue(np.array_equal(self.tau('1'), self.tau('0')))

    def test_waist_yaw_off_the_row(self):
        got, want = self.tau('1', waist_yaw_joint=0.1) - self.tau('0', waist_yaw_joint=0.1), self.expected(waist_yaw_joint=0.1)
        self.assertGreater(np.abs(want).max(), 1e-2); np.testing.assert_allclose(got, want, atol=1e-10)

    def test_left_arm_off_its_start_pose(self):
        off = self.tau('0'); every = dict(zip(LEFT, (0.05, -0.03, 0.06, 0.04, 0.2, -0.15, 0.1)))
        for move in [{n: v} for n, v in every.items()] + [dict(every, waist_yaw_joint=-0.05)]:
            with self.subTest(sorted(move)):
                base = off if len(move) == 1 else self.tau('0', **move); got, want = self.tau('1', **move) - base, self.expected(**move)
                self.assertGreater(np.abs(want).max(), 1e-5); np.testing.assert_allclose(got, want, atol=1e-10)

    def test_reference_follows_a_new_start_pose(self):
        """The H law sets q0 again at the take-over (ArmTableLaw.retake): the left arm of that moment is then the reference."""
        law = self.law('1'); law.q0 = self.q0.copy(); law.q0[self.adr('left_elbow_joint')] += 0.2
        self.assertTrue(np.array_equal(self.tau('1', law=law, left_elbow_joint=0.2), self.tau('0')))

    def test_the_term_does_not_depend_on_the_speed_of_the_table_time(self):
        """A leg that is played faster or slower than in the table, and a table time that rests: the term is a weight and stays the same."""
        move = dict(left_shoulder_pitch_joint=0.05, left_elbow_joint=0.04); q = self.q0.copy(); want = self.expected(**move)
        for n, dv in move.items(): q[self.adr(n)] += dv
        for rate in (0.0, 0.5, 1.0, 1.5):
            out = []
            for value in ('0', '1'):
                law = self.law(value); law.step(0.5, q[7:50], np.zeros(43), q[3:7], np.zeros(3), t_ref=0.5); out.append(law.step(0.501, q[7:50], np.zeros(43), q[3:7], np.zeros(3), t_ref=0.5 + 0.001 * rate)); self.assertAlmostEqual(law._rate, rate, places=9)
            with self.subTest(rate): np.testing.assert_allclose(out[1] - out[0], want, atol=1e-10)


if __name__ == '__main__':
    unittest.main(verbosity=2)
