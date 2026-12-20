"""Windowed grasp generator (development). Run: python -m unittest trimstack.test_grasp_window"""
import inspect
import json
import sys
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path
from types import SimpleNamespace
from unittest import mock

import numpy as np

from . import grasp_window as W
from .grasp_bench import Bench
from .job import ROOT

PART, SLOT = 'part3', 'S25'


def bench(d1):
    b = Bench(ROOT, PART, spec={'source_slot': SLOT, 'setback_m': 0.006 - d1})
    W.settle_pulled(b)
    return b


class FakeBench:
    """Scripted contact queries for the screen rules. Geom index = group: 0 rack, 1 palm, 2-4 digits, 5 part."""

    def __init__(self, script, normals=None):
        self.script = list(script)
        self.groups = np.arange(6)
        self.normals = normals or {}
        self.d = SimpleNamespace(contact=None)
        self.gap_value = 0.0

    def update(self, wrist, q):
        pass

    def hits(self):
        pairs = self.script.pop(0) if self.script else []
        n = len(pairs)
        frame = np.zeros((n, 9))
        for i, (a, _) in enumerate(pairs):
            frame[i, :3] = self.normals.get(a, (0., 0., 1.))
        self.d.contact = SimpleNamespace(dist=np.zeros(n), frame=frame, pos=np.zeros((n, 3)),
                                         geom=np.array([[a, z] for a, z in pairs], int).reshape(n, 2))
        a = np.array([p[0] for p in pairs], int)
        z = np.array([p[1] for p in pairs], int)
        return a, z

    def gap(self, pairs, distance=0.03):
        return self.gap_value


QUIET = [[]] * 4   # open pose and the three approach offsets: no contact


class TestApproachRotation(unittest.TestCase):
    def test_maps_hand_x_onto_the_approach(self):
        for name, a in W.APPROACH.items():
            R = W.approach_rotation(name)
            np.testing.assert_allclose(R @ [1., 0., 0.], a, atol=1e-12)
            self.assertAlmostEqual(np.linalg.det(R), 1.0, places=12)


class TestScreenRules(unittest.TestCase):
    def test_pinch_rejects_rack_and_palm(self):
        q = np.zeros(7)
        self.assertEqual(W.screen(FakeBench([[(0, 2)]]), np.zeros(7), q, q, W.APPROACH['front']), 'fixture')
        b = FakeBench(QUIET + [[(1, 5)]])
        self.assertEqual(W.screen(b, np.zeros(7), q, q, W.APPROACH['front']), 'palm-contact')

    def test_pinch_needs_opposed_thumb_and_finger(self):
        q = np.zeros(7)
        opposed = FakeBench(QUIET + [[(2, 5), (3, 5)]], normals={2: (0., 1., 0.), 3: (0., -1., 0.)})
        self.assertIsInstance(W.screen(opposed, np.zeros(7), q, q, W.APPROACH['front']), tuple)
        same = FakeBench(QUIET + [[(2, 5), (3, 5)]] * 6, normals={2: (0., 1., 0.), 3: (0., 1., 0.)})
        self.assertEqual(W.screen(same, np.zeros(7), q, q, W.APPROACH['front']), 'oblique')
        alone = FakeBench(QUIET + [[(3, 5)]] * 6)
        self.assertEqual(W.screen(alone, np.zeros(7), q, q, W.APPROACH['front']), 'one-sided')

    def test_cradle_allows_palm_and_needs_a_digit_against_it(self):
        q, y = np.zeros(7), np.array([0., 1., 0.])
        with mock.patch.object(W, 'palm_pairs', return_value=[]):
            palm_only = FakeBench(QUIET + [[(1, 5)]] * 6)
            self.assertEqual(W.screen_cradle(palm_only, np.zeros(7), q, q, -y, y), 'no-digit')
            # Digit pushing the part along -y (against the palm, which pushes along +y): accepted.
            good = FakeBench(QUIET + [[(1, 5), (2, 5)]] * 6, normals={2: (0., -1., 0.)})
            out = W.screen_cradle(good, np.zeros(7), q, q, -y, y)
            self.assertIsInstance(out, tuple)
            self.assertTrue(out[2])
            # Same digit, palm too far from the part: rejected.
            far = FakeBench(QUIET + [[(2, 5)]] * 6, normals={2: (0., -1., 0.)})
            far.gap_value = W.PALM_REACH_M + 0.005
            self.assertEqual(W.screen_cradle(far, np.zeros(7), q, q, -y, y), 'palm-out-of-reach')
            # Digit pushing along the palm direction: no opposition.
            side = FakeBench(QUIET + [[(2, 5)]] * 6, normals={2: (0., 1., 0.)})
            self.assertEqual(W.screen_cradle(side, np.zeros(7), q, q, -y, y), 'no-digit-against-palm')
            # Digit-digit contact is not a touch on the part.
            dd = FakeBench(QUIET + [[(2, 3)]] * 6, normals={2: (0., -1., 0.)})
            self.assertEqual(W.screen_cradle(dd, np.zeros(7), q, q, -y, y), 'no-digit')

    def test_exposed_below(self):
        up = np.array([[[0., 0., 0.], [1., 0., 0.], [0., 1., 0.]]])
        lower = up + [0., 0., -0.05]
        tri = np.concatenate([up, lower])
        p = np.array([0.2, 0.2, 0.])
        self.assertFalse(W.exposed_below(tri, p, 0))
        self.assertTrue(W.exposed_below(tri, p + [0., 0., -0.05], 1))


class TestWindowAndDeterminism(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.near = bench(0.085)
        cls.far = bench(0.25)

    def test_window_bounds(self):
        self.assertIsNone(W.window(self.near))
        lo, hi, x = W.window(self.far)
        com = (self.far.T @ np.r_[np.asarray(self.far.meta['com_m'], float), 1.])[:3]
        self.assertAlmostEqual(x, com[0], places=9)
        self.assertAlmostEqual(lo, com[0] - 0.08, places=9)
        self.assertAlmostEqual(hi, min(com[0] + 0.08, -0.01), places=9)
        self.assertLess(hi, 0.0)

    def test_palm_geoms_exclude_the_wrist_housing(self):
        g = W.palm_geoms(self.far)
        self.assertEqual(len(g), 1)
        self.assertTrue(all(self.far.groups[i] == 1 for i in g))
        self.assertLess(len(g), int(np.sum((self.far.groups == 1) & (self.far.m.geom_contype > 0))))

    def test_generation_is_deterministic_and_classed(self):
        # Programs known to yield candidates (the registered banks: bottom pinch at 0.30, cradles at 0.25).
        prog = [(37, 900, 'aligned')]
        a = W.generate(ROOT, PART, SLOT, 0.30, prog, ['bottom'])
        b = W.generate(ROOT, PART, SLOT, 0.30, prog, ['bottom'])
        self.assertGreater(len(a['candidates']), 0)
        self.assertEqual(json.dumps(a, sort_keys=True), json.dumps(b, sort_keys=True))
        c = W.generate(ROOT, PART, SLOT, 0.25, [(37, 600, 'cradle')], ['cradle'])
        d = W.generate(ROOT, PART, SLOT, 0.25, [(37, 600, 'cradle')], ['cradle'])
        self.assertEqual(json.dumps(c, sort_keys=True), json.dumps(d, sort_keys=True))
        self.assertGreater(len(c['candidates']), 0)
        for cand in a['candidates']:
            self.assertEqual(cand['grasp_class'], 'pinch')
            digits = {x['digit'] for x in cand['contacts']}
            self.assertIn('thumb', digits)
            self.assertTrue(digits & {'index', 'middle'})
        for cand in c['candidates']:
            self.assertEqual(cand['grasp_class'], 'cradle')
        lo, hi, _ = a['region_bench_x']
        self.assertLess(lo, hi)


class TestInputsAreDesignOnly(unittest.TestCase):
    def test_reads_only_cad_mass_slot_and_hand_design(self):
        seen = []
        real_read, real_from, real_parse = Path.read_text, np.fromfile, ET.parse

        def rd(self, *a, **k):
            seen.append(Path(self))
            return real_read(self, *a, **k)

        def ff(f, *a, **k):
            seen.append(Path(f))
            return real_from(f, *a, **k)

        def ps(f, *a, **k):
            seen.append(Path(f))
            return real_parse(f, *a, **k)

        opened, active = [], [True]

        def hook(event, args):
            if active[0] and event == 'open' and isinstance(args[0], (str, Path)):
                opened.append(Path(args[0]))

        sys.addaudithook(hook)   # cannot be removed; disabled after the call
        try:
            with mock.patch.object(Path, 'read_text', rd), mock.patch.object(np, 'fromfile', ff), \
                    mock.patch.object(ET, 'parse', ps):
                res = W.generate(ROOT, PART, SLOT, 0.25, [(37, 600, 'cradle')], ['cradle'])
        finally:
            active[0] = False
        self.assertTrue(seen)
        self.assertGreater(len(res['candidates']), 0)
        for p in opened:
            if p.suffix in ('.py', '.pyc', '.so') or 'python' in str(p):
                continue
            self.assertTrue(p.resolve().is_relative_to(Path(ROOT).resolve()), p.name)
            self.assertIn(p.name, {'properties.json', 'scene.json', 'visual.stl', 'trial.xml', 'drop.xml'}, p.name)
        allowed = {'properties.json', 'scene.json', 'visual.stl', 'trial.xml', 'drop.xml'}
        for p in seen:
            self.assertIn(p.name, allowed, p.name)
            self.assertTrue(Path(p).resolve().is_relative_to(Path(ROOT).resolve()), p.name)

    def test_no_run_or_estimate_inputs_in_source(self):
        src = inspect.getsource(W)
        for word in ('state.json', 'audit', 'estimated_pose', 'TRIM_RUNS', 'policy'):
            self.assertNotIn(word, src)


if __name__ == '__main__':
    unittest.main()
