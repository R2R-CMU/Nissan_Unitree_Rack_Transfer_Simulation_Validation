"""Place-begin record (NOTES 39r): the policy writes planner inputs only; the engine reads the simulator truth on the same tick.
Leakage: truth names must not appear in any policy-side module, and the policy record must hold no truth keys."""
import os
import re
import unittest
from pathlib import Path

import numpy as np
import mujoco as mj
from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parent
POLICY_SIDE = ['carry.py', 'transfer_place.py', 'navigation.py', 'policy.py', 'insert_plan.py', 'place_base_gate.py', 'inhand.py']
TRUTH_NAMES = ('place_begin_truth', 'truth_in_rack', 'place_begin_truth.json')


class Leakage(unittest.TestCase):
    def test_truth_names_absent_from_policy_side_modules(self):
        for name in POLICY_SIDE:
            src = (ROOT / name).read_text()
            for t in TRUTH_NAMES:
                self.assertNotIn(t, src, '%s references %s (policy side must not)' % (name, t))

    def test_policy_record_block_has_no_truth_keys(self):
        src = (ROOT / 'carry.py').read_text()
        i = src.index("_pb_log = os.environ.get('TRIM_PLACE_BEGIN_LOG'")
        j = src.index('json.dump(dict(', i)
        keys = src[j:src.index('_fh)', j)]          # the record's dict literal only (comments excluded)
        self.assertNotRegex(keys, r'truth|qpos|xpos|mujoco', 'the policy-side place-begin record must hold no truth')

    def test_truth_is_written_only_by_engine(self):
        eng = (ROOT / 'engine.py').read_text()
        self.assertIn("place_begin_truth.json", eng)
        self.assertNotIn('place_begin_truth', (ROOT / 'carry.py').read_text())


@unittest.skipUnless(os.environ.get('TRIM_ROOT') and os.environ.get('TRIM_MODELS'), 'needs TRIM_ROOT and TRIM_MODELS (scene)')
class TruthFrame(unittest.TestCase):
    def test_truth_base_in_rack_frame_matches_known_offset(self):
        from . import insert_bench as ib
        from .engine import place_begin_truth
        m = ib.model(ib.scene_for('S15', 'standard', True, ib.ROOT))
        d = mj.MjData(m)
        mj.mj_forward(m, d)
        rack = m.body(m.geom_bodyid[m.geom('target_row1_shelf').id]).id
        Tr = np.eye(4); Tr[:3, :3] = d.xmat[rack].reshape(3, 3); Tr[:3, 3] = d.xpos[rack]
        off = np.eye(4); off[:3, 3] = [0.10, -0.02, 0.0]; off[:3, :3] = Rotation.from_euler('z', 0.2).as_matrix()
        Tp = Tr @ off
        d.qpos[0:3] = Tp[:3, 3]
        q = Rotation.from_matrix(Tp[:3, :3]).as_quat()     # xyzw
        d.qpos[3:7] = [q[3], q[0], q[1], q[2]]
        mj.mj_forward(m, d)
        out = place_begin_truth(d, m, 0, {})
        t = out['truth_in_rack']
        self.assertAlmostEqual(t['x'], 0.10, places=3)
        self.assertAlmostEqual(t['y'], -0.02, places=3)
        self.assertAlmostEqual(t['yaw_rad'], 0.2, places=3)


@unittest.skipUnless(os.environ.get('TRIM_ROOT'), 'needs TRIM_ROOT (scene)')
class TruthInHand(unittest.TestCase):
    def test_the_ordered_part_is_fed(self):
        """Both parts stand in the scene. The feed of the held one is its pose in the hand; the other one, still in the source rack, would be noticed: more than half a metre away. No body of a part is written out in the engine."""
        from .engine import truth_in_hand
        m = mj.MjModel.from_xml_path(os.path.join(os.environ['TRIM_ROOT'], 'g1_free.xml')); hand = m.body('right_wrist_yaw_link').id; W = np.eye(4); W[:3, :3] = Rotation.from_euler('xyz', [.3, -.2, .5]).as_matrix(); W[:3, 3] = .29, .09, -.09
        for held, other in (('part_S13', 'part_S15'), ('part_S15', 'part_S13')):
            d = mj.MjData(m); mj.mj_kinematics(m, d); T = np.eye(4); T[:3, :3], T[:3, 3] = d.xmat[hand].reshape(3, 3), d.xpos[hand]; X = T @ W; b = m.body(held).id; a = m.jnt_qposadr[m.body_jntadr[b]]
            d.qpos[a:a + 3] = X[:3, 3]; d.qpos[a + 3:a + 7] = np.roll(Rotation.from_matrix(X[:3, :3]).as_quat(), 1); mj.mj_kinematics(m, d)
            got = truth_in_hand(d, hand, b); self.assertTrue(np.allclose(got['W'], W, atol=1e-9)); self.assertTrue(np.array_equal(got['pelvis_pos'], d.qpos[:3]) and np.array_equal(got['pelvis_quat'], d.qpos[3:7]))
            self.assertGreater(np.linalg.norm(truth_in_hand(d, hand, m.body(other).id)['W'][:3, 3] - W[:3, 3]), .5)
        eng = (ROOT / 'engine.py').read_text(); self.assertEqual(re.findall(r'part_S\d+', eng), []); self.assertIn("shaft='part_'+slot if config['stock'] else 'part'", eng); self.assertIn('truth_in_hand(d,hand,body)', eng)


if __name__ == '__main__':
    unittest.main()
