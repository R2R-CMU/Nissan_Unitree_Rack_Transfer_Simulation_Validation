"""Unit test for the carry force log (engine.force_rows).

A free box rests on a box floor. The summed force on the box (sign applied to whichever geom is the box)
must equal +m*g upward within 5 %, for both orders of the two geoms (part as geom2 with a box part on a box floor; part as geom1 with a sphere part on a box floor).
"""
import unittest
import os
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


INCLINE_XML = """
<mujoco><option timestep="0.001" cone="elliptic" impratio="5"/><worldbody>
  <body name="box" pos="0 0 0.01"><freejoint/>
    <geom name="box_geom" type="box" size="0.03 0.03 0.005" mass="%g" friction="%g 0.005 0.0001" condim="4"/></body>
  <geom name="floor" type="plane" size="5 5 0.1" euler="0 %g 0" friction="%g 0.005 0.0001" condim="4"/>
</worldbody></mujoco>"""
THETA = 20.0   # degrees; the plane is tilted about y so the box slides down the +x-facing slope


def incline(mu):
    m = mj.MjModel.from_xml_string(INCLINE_XML % (MASS, mu, THETA, mu))
    d = mj.MjData(m)
    return m, d, m.body('box').id, m.geom_bodyid == m.body('box').id


class InclineTest(unittest.TestCase):
    """Box at rest on a 20 deg incline, high friction (mu 0.5 > tan 20 deg).

    Static balance: summed contact force on the part = -m*g (m*a = 0). Tangential force = m*g*sin(theta),
    pointing up the slope (the sign under load).
    """

    def test_static_balance_and_tangential_sign(self):
        m, d, body, obj = incline(0.5)
        for _ in range(2000):
            mj.mj_step(m, d)
        self.assertLess(np.linalg.norm(d.qvel[:3]), 1e-3, 'box must be at rest')
        row = force_rows(m, d, obj, 0, [], [])
        Fc = np.sum([np.add(c['N_on_part_world'], c['T_on_part_world']) for c in row['contacts']], axis=0)
        Tc = np.sum([c['T_on_part_world'] for c in row['contacts']], axis=0)
        resid = Fc + MASS * np.asarray(m.opt.gravity)
        self.assertLess(np.linalg.norm(resid), 0.01 * MASS * 9.81, resid)
        th = np.radians(THETA)
        up = np.array([-np.cos(th), 0.0, np.sin(th)])      # unit vector up the slope
        expect = MASS * 9.81 * np.sin(th)
        self.assertLess(abs(Tc @ up - expect) / expect, 0.05, (Tc @ up, expect))
        self.assertGreater(Tc @ up, 0.0)


class SlidingInclineTest(unittest.TestCase):
    """Box sliding down the same incline at mu 0.1: sum of contact forces + m*g = m*a, per step.

    The box hops on this low-friction incline (about 20 percent of frames have no contact); those frames are skipped.
    The check is against qacc from mj_forward, so it tests the logged signs and frames, not the solver.
    """

    def test_contact_sum_equals_m_a(self):
        m, d, body, obj = incline(0.1)
        for _ in range(300):
            mj.mj_step(m, d)
        checked, worst = 0, 0.0
        for k in range(300):
            mj.mj_step(m, d)
            mj.mj_forward(m, d)                             # qacc for the state just stepped
            row = force_rows(m, d, obj, k, [], [])
            if not row['contacts']:
                continue
            Fc = np.sum([np.add(c['N_on_part_world'], c['T_on_part_world']) for c in row['contacts']], axis=0)
            a = d.qacc[0:3]
            resid = Fc + MASS * np.asarray(m.opt.gravity) - MASS * a
            worst = max(worst, np.linalg.norm(resid) / (MASS * np.linalg.norm(a) + 1e-9))
            checked += 1
        self.assertGreater(checked, 150)
        self.assertLess(worst, 0.05, 'residual over m*a, relative')



class SceneContactSettingsTest(unittest.TestCase):
    """Elliptic cone and condim 4 on the pads, as in the scene. Needs TRIM_TEST_SCENE=<path to a scene.xml>."""

    @unittest.skipUnless(os.environ.get('TRIM_TEST_SCENE'), 'set TRIM_TEST_SCENE to a scene.xml')
    def test_cone_and_pad_condim(self):
        m = mj.MjModel.from_xml_path(os.environ['TRIM_TEST_SCENE'])
        self.assertEqual(m.opt.cone, mj.mjtCone.mjCONE_ELLIPTIC)
        for name in ('pad_thumb', 'pad_middle', 'pad_index'):
            self.assertEqual(int(m.geom(name).condim[0]), 4, name)


if __name__ == '__main__':
    unittest.main()
