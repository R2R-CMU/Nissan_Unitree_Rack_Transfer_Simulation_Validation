"""Tests for trimstack/dest_stance.py (NOTES 39bm). Static and logic checks always run; the leakage check with a
simulator-scrambled sim state needs TRIM_ROOT (model root) and a working EGL renderer, and is skipped otherwise.

Run: PYTHONPATH=. MUJOCO_GL=egl TRIM_ROOT=... python -B -m unittest trimstack.test_dest_stance
"""
import inspect
import os
import re
import unittest
from pathlib import Path

import numpy as np

from trimstack import dest_stance as ds
from trimstack import start_tag as tagmod

SRC = Path(ds.__file__)
# Simulator-side names that the estimator must never reference (truth, segmentation, scene and study artefacts).
FORBIDDEN = ('segmentation', 'truth', 'true_', 'rack_log', 'posture_evaluation', 'g1_free', 'part_S', 'target_',
             'sensor_variant', 'scramble', 'hidden', 'oracle', 'odometry', 'odo')
ALLOWED_ESTIMATE_PARAMS = {'frames', 'policy', 'cad', 'calibration', 'mode', 'tag_layout', 'seeds'}
ALLOWED_FRAME_FIELDS = {'depth', 'joints', 'height_m', 'roll_rad', 'pitch_rad', 'rgb', 'hand_T_part'}


def _frame(i=0):
    return ds.Frame(depth=np.zeros((270, 480), np.float32), joints=np.zeros(43), height_m=0.78, roll_rad=0.,
                    pitch_rad=0., rgb=None, hand_T_part=None)


class _FakeGeom:
    def __init__(self, pos):
        self.pos = np.asarray(pos, float)


class _FakeModel:
    def __init__(self, geoms):
        self._g = geoms

    def geom(self, name):
        return self._g[name]


class Signature(unittest.TestCase):
    def test_estimate_takes_no_simulator_or_odometry_argument(self):
        params = set(inspect.signature(ds.estimate).parameters)
        self.assertLessEqual(params, ALLOWED_ESTIMATE_PARAMS)

    def test_frame_has_only_sensor_and_policy_fields(self):
        fields = {f for f in ds.Frame.__dataclass_fields__}
        self.assertEqual(fields, ALLOWED_FRAME_FIELDS)

    def test_source_has_no_simulator_truth_tokens(self):
        text = SRC.read_text()
        code = re.sub(r'""".*?"""', '', text, flags=re.S)
        code = re.sub(r'#[^\n]*', '', code)
        hits = [t for t in FORBIDDEN if t in code]
        self.assertEqual(hits, [])

    def test_leakage_inputs_are_rejected_by_signature(self):
        with self.assertRaises(TypeError):
            ds.estimate([_frame()] * 3, policy=None, cad={}, calibration={}, truth=(0, 0, 0))


class Candidates(unittest.TestCase):
    def test_single_candidate_taken(self):
        c = dict(n_band=500, yaw=0.1)
        self.assertIs(ds.choose_candidate([c]), c)

    def test_agreeing_seeds_pick_strongest(self):
        a = dict(n_band=900, yaw=-0.35)
        b = dict(n_band=700, yaw=-0.349)
        self.assertIs(ds.choose_candidate([b, a]), a)

    def test_distinct_plane_of_similar_strength_is_ambiguous(self):
        a = dict(n_band=900, yaw=-0.35)
        b = dict(n_band=800, yaw=0.05)
        self.assertIsNone(ds.choose_candidate([a, b]))

    def test_weak_distinct_plane_does_not_block(self):
        a = dict(n_band=900, yaw=-0.35)
        b = dict(n_band=300, yaw=0.05)
        self.assertIs(ds.choose_candidate([a, b]), a)

    def test_empty_is_none(self):
        self.assertIsNone(ds.choose_candidate([]))


class Fusion(unittest.TestCase):
    def setUp(self):
        self._orig = (ds.depth_fit, ds.tag_fit)

    def tearDown(self):
        ds.depth_fit, ds.tag_fit = self._orig

    def _stub(self, depth_seq, tag_seq):
        it_d, it_t = iter(depth_seq), iter(tag_seq)
        ds.depth_fit = lambda *a, **k: next(it_d)
        ds.tag_fit = lambda *a, **k: next(it_t)

    def test_depth_only_mode_never_reports_lateral(self):
        self._stub([dict(ok=True, x=-0.5, y=None, yaw=-0.35, reason='depth:lateral_not_observable')] * 3, [])
        out = ds.estimate([_frame()] * 3, policy=None, cad={}, calibration={}, mode='depth')
        self.assertFalse(out['ok'])
        self.assertEqual(out['reason'], 'lateral_not_observable')
        self.assertIsNone(out['y_m'])

    def test_fused_frames_agree(self):
        d = [dict(ok=True, x=-0.5, y=None, yaw=-0.35, reason='')] * 3
        t = [dict(x=-0.5 + 0.001 * i, y=-0.2, yaw=-0.35) for i in range(3)]
        self._stub(d, t)
        out = ds.estimate([_frame()] * 3, policy=None, cad={}, calibration={}, mode='both', tag_layout='dest_pair80')
        self.assertTrue(out['ok'])
        self.assertEqual(out['reason'], 'fused')
        self.assertAlmostEqual(out['y_m'], -0.2)
        self.assertEqual(out['source']['y'], 'tags')

    def test_frames_disagree_refuses(self):
        d = [dict(ok=True, x=-0.5 + 0.03 * i, y=None, yaw=-0.35, reason='') for i in range(3)]
        t = [dict(x=-0.5 + 0.03 * i, y=-0.2, yaw=-0.35) for i in range(3)]
        self._stub(d, t)
        out = ds.estimate([_frame()] * 3, policy=None, cad={}, calibration={}, mode='both', tag_layout='dest_pair80')
        self.assertFalse(out['ok'])
        self.assertEqual(out['reason'], 'frames_disagree')

    def test_depth_tag_disagreement_drops_frame(self):
        d = [dict(ok=True, x=-0.5, y=None, yaw=-0.35, reason='') for _ in range(3)]
        t = [dict(x=-0.48, y=-0.2, yaw=-0.35) for _ in range(3)]
        self._stub(d, t)
        out = ds.estimate([_frame()] * 3, policy=None, cad={}, calibration={}, mode='both', tag_layout='dest_pair80')
        self.assertFalse(out['ok'])
        self.assertTrue(all(f['reason'] == 'both:tags_disagree' for f in out['frames']))
        self.assertTrue(out['reason'].startswith('too_few_frames'))

    def test_no_tags_in_both_mode_refuses_rather_than_using_depth_lateral(self):
        d = [dict(ok=True, x=-0.5, y=None, yaw=-0.35, reason='') for _ in range(3)]
        self._stub(d, [None, None, None])
        out = ds.estimate([_frame()] * 3, policy=None, cad={}, calibration={}, mode='both', tag_layout='dest_pair80')
        self.assertFalse(out['ok'])
        self.assertTrue(all(f['reason'] == 'both:tags_not_seen' for f in out['frames']))

    def test_too_few_frames_refuses(self):
        self._stub([dict(ok=True, x=-0.5, y=None, yaw=-0.35, reason='')] * 2, [dict(x=-0.5, y=-0.2, yaw=-0.35)] * 2)
        out = ds.estimate([_frame()] * 2, policy=None, cad={}, calibration={}, mode='both', tag_layout='dest_pair80')
        self.assertFalse(out['ok'])
        self.assertTrue(out['reason'].startswith('too_few_frames'))

    def test_tag_mode_needs_layout(self):
        with self.assertRaises(ValueError):
            ds.estimate([_frame()] * 3, policy=None, cad={}, calibration={}, mode='tags')


class Cad(unittest.TestCase):
    def test_rack_cad_reads_geometry_only(self):
        m = _FakeModel({'a': _FakeGeom([0, -0.3, 0]), 'b': _FakeGeom([0, -0.1, 0]), 'p': _FakeGeom([0, -0.5, 0])})
        cad = ds.rack_cad(m, ['a', 'b'], ['p'], front_x=0.)
        self.assertEqual(cad['front_x'], 0.)
        np.testing.assert_allclose(cad['plate_y'], [-0.5, -0.3, -0.1])


class Tags(unittest.TestCase):
    def test_default_layout_unchanged(self):
        c = tagmod.tag_centres('pair160')
        self.assertAlmostEqual(c[0][0], tagmod.PLANE_X)
        self.assertAlmostEqual(c[0][1], 0.45)

    def test_destination_layout_plane_is_rack_front(self):
        c = tagmod.tag_centres('dest_pair80')
        self.assertAlmostEqual(c[2][0], 0.0)


@unittest.skipUnless(os.environ.get('TRIM_ROOT') and os.environ.get('MUJOCO_GL') == 'egl',
                     'needs TRIM_ROOT and an EGL renderer')
class Leakage(unittest.TestCase):
    def test_scrambled_sim_state_does_not_change_output(self):
        import mujoco as mj
        root = Path(os.environ['TRIM_ROOT'])
        m = mj.MjModel.from_xml_path(str(root / 'g1_free.xml'))
        d_sim = mj.MjData(m)
        rob = np.array([g for g in range(m.ngeom) if m.geom_bodyid[g] != 0 and not m.body(m.geom_bodyid[g]).name.startswith(('part_', 'target'))], int)
        held = np.array([g for g in range(m.ngeom) if m.body(m.geom_bodyid[g]).name == 'part_S15'], int)
        pol = ds.make_policy(root / 'g1_free.xml', 'g1_head_rgb', 'right_wrist_yaw_link', 'part_S15', rob, held)
        frames = [_frame() for _ in range(3)]
        cad = dict(front_x=0., plate_y=np.zeros(1))
        cal = dict(nominal_range_m=0.5, yaw_sign=1., x_bias_m=0.)
        first = ds.estimate(frames, policy=pol, cad=cad, calibration=cal, mode='depth')
        rng = np.random.default_rng(1)
        d_sim.qpos[:] = rng.normal(size=m.nq)
        second = ds.estimate(frames, policy=pol, cad=cad, calibration=cal, mode='depth')
        self.assertEqual(first['reason'], second['reason'])
        self.assertEqual(first['ok'], second['ok'])


if __name__ == '__main__':
    unittest.main()
