"""Frame consistency of the planner kinematics and of the bench's wrist reference (39ae amendment 7).

Run: python -m unittest trimstack.test_planner_frame   (needs TRIM_ROOT; no physics is stepped, only mj_kinematics)."""
import os
import unittest

import numpy as np
import mujoco as mj
from scipy.spatial.transform import Rotation

ROOT = os.environ.get('TRIM_ROOT')
DOCK_LIKE = np.array([-0.45, 0.0725, 0.78420218, 1., 0., 0., 0.])
PLAN_USED = np.array([-0.45, 0.0725, 0.7856736729339879, 0.9995454566972096, 0.0013067182726274292,
                      -0.03011927842608221, 3.9375309260834553e-05])


@unittest.skipUnless(ROOT, 'needs TRIM_ROOT (design data and the sim model)')
class PlannerFrame(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        from trimstack.insert_plan import InsertPlanner, WRIST_PARENT
        from trimstack.engine import scene_for, model
        cls.P = InsertPlanner(ROOT, 'D01', PLAN_USED, torso_align=np.array([-0.2, 0., 0.]),
                              torso_end=np.array([0.85, 0.30, 0.40]), z_c=1.1232)
        cls.S = model(scene_for('S15', 'standard', True, ROOT))
        cls.sd = mj.MjData(cls.S)
        cls.hand_s = cls.S.body(WRIST_PARENT).id
        cls.WRIST_PARENT = WRIST_PARENT

    def test_planner_fk_equals_mj_kinematics_for_random_q(self):
        # the planner's joint indices, names and addresses agree with the sim model for the first 50 coordinates
        rng = np.random.default_rng(20261221)
        worst_mm, worst_deg = 0., 0.
        for _ in range(60):
            q = np.zeros(50)
            q[:7] = PLAN_USED + np.r_[rng.uniform(-0.05, 0.05, 3), np.zeros(4)]     # pelvis near the plan pose
            for j in range(7, 50):
                a, b = self.S.jnt_range[j]
                q[j] = rng.uniform(max(a, -2.5), min(b, 2.5)) if b > a else 0.
            self.sd.qpos[:50] = q
            mj.mj_kinematics(self.S, self.sd)
            ps = self.sd.xpos[self.hand_s].copy()
            Rs = self.sd.xmat[self.hand_s].reshape(3, 3).copy()
            pp, Rp = self.P._fk(q)
            worst_mm = max(worst_mm, 1e3 * float(np.linalg.norm(ps - pp)))
            worst_deg = max(worst_deg, float(np.degrees(np.linalg.norm(Rotation.from_matrix(Rs.T @ Rp).as_rotvec()))))
        self.assertLess(worst_mm, 0.1)
        self.assertLess(worst_deg, 0.1)

    def test_leg_joints_do_not_move_the_wrist(self):
        # the pelvis is the floating root and no leg joint lies on the wrist chain
        q = np.zeros(50); q[:7] = PLAN_USED
        q[36:43] = 0.2
        p0, _ = self.P._fk(q)
        q[7:19] = np.linspace(-0.5, 0.5, 12)
        p1, _ = self.P._fk(q)
        self.assertLess(1e3 * float(np.linalg.norm(p1 - p0)), 1e-6)

    def test_reference_fields_zero_when_reference_matches_executed_base(self):
        from trimstack.insert_bench import wrist_reference_fields
        rng = np.random.default_rng(7)
        qe = np.zeros(50); qe[:7] = PLAN_USED
        for j in range(7, 50):
            a, b = self.S.jnt_range[j]
            qe[j] = rng.uniform(max(a, -1.5), min(b, 1.5)) if b > a else 0.
        planned = qe[7:50][self.P.arm.order].copy()          # the planned arm is the executed arm
        f = wrist_reference_fields(self.P, qe, planned, self.P.arm.order, base_plan=PLAN_USED)
        self.assertEqual(f['arm_mm'], 0.0)
        self.assertEqual(f['world_plan_mm'], 0.0)
        self.assertEqual(f['base_term_mm'], 0.0)            # P.base is the plan base here, so the old reference agrees too

    def test_nominal_reference_shows_base_term_and_no_plan_key_without_plan_base(self):
        from trimstack.insert_bench import wrist_reference_fields
        P = self.P
        orig = P.base.copy()
        try:
            P.base = DOCK_LIKE.copy()
            qe = np.zeros(50); qe[:7] = PLAN_USED
            qe[36:43] = 0.1
            planned = qe[7:50][P.arm.order].copy()
            with_plan = wrist_reference_fields(P, qe, planned, P.arm.order, base_plan=PLAN_USED)
            without = wrist_reference_fields(P, qe, planned, P.arm.order, base_plan=None)
            self.assertNotIn('world_plan_mm', without)
            self.assertGreater(with_plan['world_mm'], 5.0)     # the nominal reference is far from the plan base here
            self.assertAlmostEqual(with_plan['world_mm'], with_plan['base_term_mm'], delta=0.02)
            self.assertEqual(with_plan['world_plan_mm'], 0.0)
        finally:
            P.base = orig


if __name__ == '__main__':
    unittest.main()
