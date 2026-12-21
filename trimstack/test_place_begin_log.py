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


if __name__ == '__main__':
    unittest.main()
