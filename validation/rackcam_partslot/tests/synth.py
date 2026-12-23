"""Synthetic test scene (boxes only; no customer geometry). A rack wall at x in [0, 0.1] with one rectangular
opening (the slot), a box part sitting in the opening, and a box robot part used as occluder in one test.
"""
import os
import tempfile

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
SLOT_C = np.array([0.03, 0.0, 1.1])

XML = """<mujoco model="synth">
  <option timestep="0.002"/>
  <worldbody>
    <body name="target_wall">
      <geom name="target_top" type="box" size="0.05 0.5 0.2" pos="0.05 0 1.45" group="0"/>
      <geom name="target_bottom" type="box" size="0.05 0.5 0.2" pos="0.05 0 0.7" group="0"/>
      <geom name="target_left" type="box" size="0.05 0.2 0.15" pos="0.05 -0.29 1.1" group="0"/>
      <geom name="target_right" type="box" size="0.05 0.2 0.15" pos="0.05 0.29 1.1" group="0"/>
      <geom name="target_back" type="box" size="0.02 0.5 0.5" pos="0.12 0 1.1" group="0"/>
    </body>
    <body name="part_T" pos="0.03 0 1.1">
      <freejoint name="part_T_free"/>
      <geom name="part_T_skin" type="box" size="0.06 0.025 0.015" group="1" contype="0" conaffinity="0"/>
      <geom name="part_T_hull" type="box" size="0.06 0.025 0.015" group="4" contype="0" conaffinity="0"/>
    </body>
    <body name="left_arm_occ" pos="-0.25 0.8 1.1">
      <geom name="left_arm_occ_g" type="box" size="0.02 0.06 0.2" group="1" contype="0" conaffinity="0"/>
    </body>
  </worldbody>
</mujoco>
"""

_path = None


def xml_path():
    global _path
    if _path is None:
        fd, p = tempfile.mkstemp(suffix='.xml', prefix='synth_')
        with os.fdopen(fd, 'w') as f:
            f.write(XML)
        _path = p
    return _path


def qpos_for(part_T, occluder=False):
    """Full qpos for the synthetic model: part free joint at part_T, occluder body (fixed) at its position."""
    import mujoco as mj
    from scipy.spatial.transform import Rotation as Rot
    q = np.zeros(7)
    q[:3] = part_T[:3, 3]
    x, y, z, w = Rot.from_matrix(part_T[:3, :3]).as_quat()
    q[3:] = [w, x, y, z]
    return q
