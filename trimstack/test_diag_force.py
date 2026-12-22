"""Unit test for the carry force log (engine.force_rows).

A free box rests on a box floor. The summed force on the box (sign applied to whichever geom is the box)
must equal +m*g upward within 5 %, for both orders of the two geoms (part as geom2 with a box part on a box floor; part as geom1 with a sphere part on a box floor).
"""
import unittest
import numpy as np
import mujoco as mj

from trimstack.engine import force_rows

MASS = 0.2
XML_BOX_PART_BOX_FLOOR = """
<mujoco><option timestep="0.001"/><worldbody>
  <body name="box" pos="0 0 0.05"><freejoint/>
    <geom name="box_geom" type="box" size="0.03 0.03 0.03" mass="%g" friction="0.8 0.005 0.0001"/></body>
  <geom name="floor" type="box" size="1 1 0.05" pos="0 0 -0.05" friction="0.8 0.005 0.0001"/>
</worldbody></mujoco>""" % MASS
# A sphere part against a box floor: MuJoCo orders this pair with the part as geom1 (checked).
XML_SPHERE_PART = """
<mujoco><option timestep="0.001"/><worldbody>
  <body name="box" pos="0 0 0.05"><freejoint/>
    <geom name="box_geom" type="sphere" size="0.03" mass="%g" friction="0.8 0.005 0.0001"/></body>
  <geom name="floor" type="box" size="1 1 0.05" pos="0 0 -0.05" friction="0.8 0.005 0.0001"/>
</worldbody></mujoco>""" % MASS


class ForceLogSignTest(unittest.TestCase):
    def _net_on_part(self, xml):
        m = mj.MjModel.from_xml_string(xml)
        d = mj.MjData(m)
        body = m.body('box').id
        obj = m.geom_bodyid == body
        for _ in range(1500):           # settle at rest (1.5 s)
            mj.mj_step(m, d)
        row = force_rows(m, d, obj, 0, [], [])
        self.assertTrue(row['contacts'], 'no contact on the part at rest')
        F = np.sum([np.add(c['N_on_part_world'], c['T_on_part_world']) for c in row['contacts']], axis=0)
        self.T = np.sum([c['T_on_part_world'] for c in row['contacts']], axis=0)
        return F, row

    def test_part_is_geom2(self):
        F, row = self._net_on_part(XML_BOX_PART_BOX_FLOOR)
        self.assertTrue(all(c['part_is_geom2'] for c in row['contacts']))
        mg = MASS * 9.81
        self.assertLess(abs(F[2] - mg) / mg, 0.05, F)
        self.assertLess(abs(F[0]) + abs(F[1]), 0.05 * mg, F)
        self.assertLess(np.linalg.norm(self.T), 0.05 * mg, self.T)   # resting: no net tangential load

    def test_part_is_geom1(self):
        F, row = self._net_on_part(XML_SPHERE_PART)
        self.assertTrue(all(not c['part_is_geom2'] for c in row['contacts']))
        mg = MASS * 9.81
        self.assertLess(abs(F[2] - mg) / mg, 0.05, F)


if __name__ == '__main__':
    unittest.main()
