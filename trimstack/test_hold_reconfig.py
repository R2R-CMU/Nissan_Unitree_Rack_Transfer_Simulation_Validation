"""Hold reconfiguration (trimstack.hold_reconfig, development, planner only, default off).

Always runs: the soft-min margin gradient pushes the joint nearest a limit inward.

Planner calls (need the environment of test_transfer_settings.PlannerCall, otherwise skipped with the reason):
  TRIM_ROOT, TRIM_HOLD_RUN, TRIM_CANDIDATE_LIB, TRIM_CANDIDATE_ID
They check, on the recorded part1 hold at the nominal dock with the settled-stand tilt (pitch -1.9 deg, roll +1.0 deg):
the hold itself is inside 0.15 rad of a limit; the local arm-only null-space ascent from the hold does not reach a 0.15 rad arm margin; the
waist-and-arm null-space ascent reaches a 0.15 rad margin on every arm and waist joint with the wrist pose kept; the
arm-only ascent with a 20 mm / 5 deg wrist allowance does too; and the in-air move to the waist-and-arm configuration is
continuous, collision-free and shorter than 1.5 s. No workstation paths are written in this file. Development; gate pending.
Run: python -m unittest trimstack.test_hold_reconfig
"""
import json
import os
import pathlib
import unittest

import numpy as np
from scipy.spatial.transform import Rotation

from trimstack import hold_reconfig as hr


class SoftMinGrad(unittest.TestCase):
    def test_pushes_nearest_limit_inward(self):
        lo, hi = np.array([-1., -1., -1.]), np.array([1., 1., 1.])
        g = hr._soft_min_grad(np.array([.98, -.97, 0.]), lo, hi)
        self.assertLess(g[0], 0.)            # near the upper limit: move down
        self.assertGreater(g[1], 0.)         # near the lower limit: move up
        self.assertLess(abs(g[2]), 1e-6)     # far from both: no push


class HoldReconfig(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        need = ['TRIM_ROOT', 'TRIM_HOLD_RUN', 'TRIM_CANDIDATE_LIB', 'TRIM_CANDIDATE_ID']
        missing = [k for k in need if not os.environ.get(k)]
        if missing:
            raise unittest.SkipTest('planner call needs environment: ' + ', '.join(missing))
        hold = pathlib.Path(os.environ['TRIM_HOLD_RUN'])
        if not (hold / 'trajectory.npz').exists():
            raise unittest.SkipTest('recorded hold not found at TRIM_HOLD_RUN (no trajectory.npz)')
        import mujoco as mj
        from trimstack import transfer_place as tp
        from trimstack.engine import model, scene_for
        from trimstack.insert_plan import InsertPlanner
        root = os.environ['TRIM_ROOT']
        qf = np.asarray(np.load(hold / 'trajectory.npz', allow_pickle=True)['final_qpos'], float)
        m = model(scene_for('S15', 'standard', True, root))
        d = mj.MjData(m)
        d.qpos[:] = qf
        mj.mj_kinematics(m, d)

        def pose(body):
            T = np.eye(4)
            T[:3, :3] = d.xmat[m.body(body).id].reshape(3, 3)
            T[:3, 3] = d.xpos[m.body(body).id]
            return T
        T_wrist_part = np.linalg.inv(pose('right_wrist_yaw_link')) @ pose('part_S15')
        cands = json.loads(pathlib.Path(os.environ['TRIM_CANDIDATE_LIB']).read_text())['candidates']
        cand = next((c for c in cands if c['id'] == os.environ['TRIM_CANDIDATE_ID']), None)
        if cand is None:
            raise unittest.SkipTest('TRIM_CANDIDATE_ID not in the candidate library')
        q = Rotation.from_euler('ZYX', [0., np.radians(-1.9), np.radians(1.0)]).as_quat()
        base = np.array([-0.51, 0.0725, tp.PLACE_BASE_Z, q[3], q[0], q[1], q[2]])
        cls.pl = InsertPlanner(root, 'D01', base, z_c=tp.PLACE_ZC_PART1_D01, part_id='part1')
        cls.pl.set_in_hand(T_wrist_part)
        cls.q0 = np.zeros(50)
        cls.q0[7:50] = qf[7:50]
        cls.q0[:7] = base
        cls.q0[-7:] = cls.pl.closed_posture(cand)

    def test_recorded_hold_is_at_the_limits(self):
        mg = hr.margins(self.pl.m, self.q0)
        self.assertLess(mg[0], hr.MARGIN_RAD)     # right shoulder pitch
        self.assertLess(mg[4], hr.MARGIN_RAD)     # right wrist roll

    def test_arm_only_exact_pose_is_trapped(self):
        r = hr.ascend_margin(self.pl, self.q0, waist=False)
        self.assertLess(min(r['margins_rad'][:7]), hr.MARGIN_RAD)

    def test_waist_and_arm_null_space(self):
        r = hr.ascend_margin(self.pl, self.q0, waist=True)
        self.assertGreaterEqual(r['min_margin_rad'], hr.MARGIN_RAD)
        self.assertLess(r['hand_offset_mm'], 1.)
        self.assertLess(r['hand_offset_deg'], .3)
        self.assertLessEqual(np.abs(np.diff(r['path'][:, 19:43], axis=0)).max(), hr.TRACK_STEP_RAD)
        again = hr.ascend_margin(self.pl, self.q0, waist=True)
        self.assertTrue(np.array_equal(r['q'], again['q']))
        tr = hr.reconfig_track(self.pl, self.q0, r['q'])
        self.assertTrue(tr['ok'], tr['failure'])
        self.assertLessEqual(tr['seconds'], hr.MAX_RECONFIG_S)
        self.assertLess(tr['pose_err_max_mm'], 1.)

    def test_arm_only_with_wrist_allowance(self):
        r = hr.ascend_margin(self.pl, self.q0, waist=False, max_pos_m=.02, max_rot_deg=5.)
        self.assertGreaterEqual(r['min_margin_rad'], hr.MARGIN_RAD)
        self.assertLessEqual(r['hand_offset_mm'], 20. + 1e3 * hr.POS_TOL_M + .01)
        self.assertLessEqual(r['hand_offset_deg'], 5. + np.degrees(hr.ROT_TOL_RAD) + .01)
        self.assertTrue(np.allclose(r['q'][19:22], self.q0[19:22]))     # waist untouched


if __name__ == '__main__':
    unittest.main()
