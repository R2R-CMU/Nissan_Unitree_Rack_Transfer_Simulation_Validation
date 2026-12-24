"""Force of each digit on the part in the evaluation of the engine (run B only). Small made-up models, forces of one state, no simulation step.
Run: python -B -m trimstack.test_carry_eval_force (the last test needs TRIM_ROOT)"""
import os
import unittest
from unittest import mock

import mujoco as mj
import numpy as np

from . import carry_eval as CE

XML = '''<mujoco><option gravity="0 0 0"/><worldbody>
<body name="right_hand_index_1_link"><geom name="i" type="sphere" size=".01" pos="0 0 0"/></body>
<body name="right_hand_thumb_2_link"><geom name="t" type="sphere" size=".01" pos=".2 0 0"/></body>
<body name="part"><freejoint/><geom name="a" type="box" size=".02 .02 .02" pos="0 0 %s"/><geom name="b" type="box" size=".02 .02 .02" pos="0 0 %s"/></body>
<body name="other" pos="0 .1 0"><freejoint/><geom name="o" type="sphere" size=".01"/></body><body name="right_hand_middle_1_link"><geom name="m" type="sphere" size=".01" pos="0 .1005 .0185"/></body>
</worldbody></mujoco>'''


def state(up, down):
    m = mj.MjModel.from_xml_string(XML % (up, down)); d = mj.MjData(m); mj.mj_forward(m, d); body = [m.body(b).name for b in m.geom_bodyid]
    return m, d, np.array([next((x for x in CE.DIGITS if x in b), '') for b in body]), np.array([b == 'part' for b in body])


class Force(unittest.TestCase):
    def by_hand(self, m, d, geom):
        F = []
        for i in range(d.ncon):
            c, f = d.contact[i], np.zeros(6)
            if m.geom(geom).id in (c.geom1, c.geom2): mj.mj_contactForce(m, d, i, f); F.append(f[:3].copy())
        return F

    def test_clamped_finger(self):
        """Two faces press on the finger from both sides: the sum is large, the net force nearly zero. The other digits do not touch the part."""
        m, d, digit, obj = state(.0295, -.0295); r = CE.digit_forces(m, d, digit, obj); F = self.by_hand(m, d, 'i'); self.assertGreaterEqual(len(F), 2)
        self.assertEqual(set(r), {'index'}); self.assertAlmostEqual(r['index'][0], sum(np.linalg.norm(f) for f in F), places=9); self.assertGreater(r['index'][0], 1e-3); self.assertLess(r['index'][1], 1e-6 * r['index'][0])
        self.assertTrue(self.by_hand(m, d, 'm'))                                                        # the middle finger does touch something, but not the part

    def test_only_reads(self):
        """Not one value of the simulation state changes: every array and number of MjData before and after, contacts and forces included."""
        m, d, digit, obj = state(.0295, -.0295)

        def everything():
            out = {}
            for where, x in (('', d), ('contact.', d.contact)):
                for k in dir(x):
                    v = None if k.startswith('_') else getattr(x, k)
                    if isinstance(v, (np.ndarray, int, float, np.generic)): out[where + k] = np.array(v).tobytes()
            return out
        before = everything(); self.assertTrue({'qpos', 'qvel', 'qacc', 'qacc_warmstart', 'ctrl', 'efc_force', 'qfrc_constraint', 'time', 'contact.dist', 'contact.frame'} <= set(before))
        self.assertTrue(CE.digit_forces(m, d, digit, obj)); self.assertEqual(before, everything())
        d.efc_force[0] += 1e-9; self.assertNotEqual(before, everything())                                # the comparison would see a change

    def test_pressed_from_one_side(self):
        m, d, digit, obj = state(.0295, -.2); r = CE.digit_forces(m, d, digit, obj); self.assertGreater(r['index'][0], 1e-3); self.assertAlmostEqual(r['index'][0], r['index'][1], places=9)

    def test_order_of_the_shapes_does_not_matter(self):
        """Two contacts of one finger with the shapes named in different order: the net force stays the same."""
        m, d, digit, obj = state(.0295, -.0295); good = CE.digit_forces(m, d, digit, obj)['index']; f = mock.Mock(); f.contact.geom = d.contact.geom.copy(); f.contact.frame = d.contact.frame.copy()
        i = next(i for i in range(d.ncon) if m.geom('i').id in f.contact.geom[i]); f.contact.geom[i] = f.contact.geom[i][::-1]; f.contact.frame[i] = -f.contact.frame[i]      # the same force, seen from the other shape
        with mock.patch.object(CE.mj, 'mj_contactForce', side_effect=lambda M, D, k, out: mj_force(M, d, k, out)): r = CE.digit_forces(m, f, digit, obj)['index']
        self.assertAlmostEqual(r[0], good[0], places=9); self.assertLess(r[1], 1e-6 * r[0])

    def test_friction_and_turned_faces(self):
        """Fixed forces with friction on two turned faces: sum of the magnitudes, and the vector sum along the axes of the room. Rows of a contact frame: normal, two tangents."""
        F, d = np.array([[3., 4., 12.], [6., -2., 3.]]), mock.Mock(); d.contact.geom = np.array([[0, 1], [1, 0]])                      # finger first, then part first
        A = np.array([[0., 1, 0], [0, 0, 1], [1, 0, 0]]); B = np.array([[0., 0, 1], [1, 0, 0], [0, 1, 0]]); d.contact.frame = np.array([A.ravel(), B.ravel()])

        def force(m, d, i, out): out[:3] = F[i]
        with mock.patch.object(CE.mj, 'mj_contactForce', side_effect=force): r = CE.digit_forces(None, d, np.array(['index', '']), np.array([False, True]))
        self.assertAlmostEqual(r['index'][0], 13. + 7.); self.assertAlmostEqual(r['index'][1], np.linalg.norm(np.array([12., 3., 4.]) - np.array([-2., 3., 6.])))      # 3 along y, 4 along z, 12 along x; 6 along z, -2 along x, 3 along y

    @unittest.skipUnless(os.environ.get('TRIM_ROOT'), 'TRIM_ROOT unset')
    def test_largest_value_with_its_time_only_in_run_b(self):
        m = mj.MjModel.from_xml_path(os.path.join(os.environ['TRIM_ROOT'], 'g1_free.xml')); d = mj.MjData(m); mj.mj_kinematics(m, d); part, hand = m.body('part_S15').id, m.body('right_wrist_yaw_link').id
        seen = [{'index': [5., 1.]}, {'index': [132.9, 3.3], 'thumb': [16.9, 16.9]}, {'index': [50., 50.]}, {}]

        def run(flag):
            with mock.patch.object(CE, 'FORCE', flag), mock.patch.object(CE, 'digit_forces', side_effect=[dict(x) for x in seen]) as f:
                e = CE.CarryEval(m, part, hand, 'D01'); e.start(d, 0)
                for k in range(4): d.time = 4. + k / 10.; e.tick(d, k)
                return e, e.report(d, 'x', None, None), f.call_count
        with mock.patch.object(CE, 'len', lambda x: 1, create=True):                    # as if there were a contact
            e, on, n = run(True); _, off, none = run(False)
        self.assertEqual((n, none), (4, 0)); self.assertNotIn('digit_force', off); self.assertEqual({k: v for k, v in on.items() if k != 'digit_force'}, off)      # with the flag off the report is the old one
        self.assertEqual(on['digit_force'], dict(index=dict(largest_sum_n=132.9, net_then_n=3.3, t_s=4.1), thumb=dict(largest_sum_n=16.9, net_then_n=16.9, t_s=4.1), middle=dict(largest_sum_n=0., net_then_n=0., t_s=None)))
        self.assertEqual({x: {m.body(m.geom_bodyid[g]).name for g in np.flatnonzero(e.digit == x)} for x in CE.DIGITS},
                         dict(thumb={'right_hand_thumb_%d_link' % k for k in range(3)}, middle={'right_hand_middle_%d_link' % k for k in range(2)}, index={'right_hand_index_%d_link' % k for k in range(2)}))


mj_force = mj.mj_contactForce
if __name__ == '__main__':
    unittest.main()
