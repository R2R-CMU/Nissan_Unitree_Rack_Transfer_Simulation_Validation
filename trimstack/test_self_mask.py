"""Run python -m unittest trimstack.test_self_mask. Synthetic arm geoms only; no release files needed."""
import unittest

import mujoco as mj
import numpy as np

from .unloaded_dock import SELF_MASK_MARGIN_M, own_body_mask

XML = """
<mujoco><worldbody>
  <body name="torso">
    <geom name="torso_g" type="sphere" size="0.05"/>
    <body name="right_shoulder_pitch_link" pos="0.3 0 0">
      <geom name="rsp_g" type="sphere" size="0.05"/>
      <body name="right_hand_palm_link" pos="0.1 0 0">
        <geom name="rhp_g" type="sphere" size="0.02"/>
      </body>
    </body>
    <body name="left_shoulder_pitch_link" pos="-0.3 0 0">
      <geom name="lsp_g" type="sphere" size="0.05"/>
    </body>
  </body>
</worldbody></mujoco>
"""


class SelfMaskTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.m = mj.MjModel.from_xml_string(XML)
        cls.d = mj.MjData(cls.m)
        mj.mj_kinematics(cls.m, cls.d)

    def mask(self, pts):
        return own_body_mask(self.m, self.d, np.asarray(pts, float).reshape(-1, 3))

    def test_margin_constant(self):
        self.assertEqual(SELF_MASK_MARGIN_M, .04)

    def test_points_on_shoulder_and_hand_are_removed(self):
        self.assertTrue(self.mask([[0.3, 0., 0.]])[0])                 # centre of the shoulder sphere
        self.assertTrue(self.mask([[0.4, 0.05, 0.]])[0])               # hand sphere (r .02) grown by the margin
        self.assertTrue(self.mask([[0.3 + .05 + SELF_MASK_MARGIN_M - .005, 0., 0.]])[0])   # just inside the margin

    def test_points_beyond_margin_are_kept(self):
        self.assertFalse(self.mask([[0.3 - .05 - SELF_MASK_MARGIN_M - .005, 0., 0.]])[0])  # just outside the margin (shoulder, -x side)
        self.assertFalse(self.mask([[1.2, 0.5, 0.]])[0])               # far in front of the robot (the rack side)
        self.assertFalse(self.mask([[0., 0., .3]])[0])                 # torso is not an arm geom: not masked

    def test_left_arm_and_mixed_batch(self):
        pts = [[-0.3, 0., 0.], [0., 0., 0.], [0.9, 0., 0.]]
        self.assertEqual(self.mask(pts).tolist(), [True, False, False])

    def test_empty_input(self):
        self.assertEqual(own_body_mask(self.m, self.d, np.zeros((0, 3))).shape, (0,))


if __name__ == '__main__':
    unittest.main()
