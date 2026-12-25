"""Leak guard for the carry gravity-reference knob (TRIM_QPLAN_GRAV_REF).

The grasp direction must come from the nominal hand model at the candidate's commanded closure and the part's in-hand
pose. The policy never receives simulator contacts (sensor_contract.public_job drops them), so the policy path must
not read contacts, normal_part or contact literals.

Static checks always run. Behavioural checks need TRIM_ROOT (model root) and TRIM_TEST_LIBRARY (an S15 / D01 grasp library
JSON with a candidate; the planner is built for S15 and D01); they are skipped otherwise.
Run: PYTHONPATH=. TRIM_ROOT=... TRIM_TEST_LIBRARY=... python -B -m unittest trimstack.test_grasp_leak
"""
import ast
import json
import os
import re
import unittest
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent
SRC = [ROOT / 'carry.py', ROOT / 'carry_plan.py']
# Earlier literal normals (medians of sim contact logs) and the removed measured in-hand constant, as exact text.
FORBIDDEN = [('0.757', '-0.632'), ('-0.264', '0.929'), ('-0.789', '0.614'), ('0.75', '-0.64'), ('-0.30', '0.93'),
             ('-0.80', '0.61')]
FORBIDDEN_NAMES = ('GRASP_NORMALS', 'NOMINAL_INHAND', 'inhand_from_scene')
# Code-level access to simulator contact arrays, library contact records, or evaluation-only modules.
CONTACT_READS = re.compile(r"\.contact\b|\.ncon\b|\bchar_eval\b|\bCharEval\b|\[\s*['\"](contacts|normal_part)['\"]\s*\]|\bnormal_part\b")


RUN_B = sorted(ROOT.glob('run_b_*.py'))      # every module of run B, also those of the evaluation: none of them needs the contact records of the library


def contact_reads(text):
    """Places (line, what) where a program reads contacts, whatever the form of the access: the key as a string anywhere (['contacts'], .get('contacts'), a list of keys), the arrays of the simulator."""
    out = []
    for n in ast.walk(ast.parse(text)):
        if isinstance(n, ast.Constant) and n.value in ('contacts', 'normal_part', 'point_part_m', 'closure_fraction', 'skin_point_m'):
            out.append((n.lineno, repr(n.value)))
        if isinstance(n, ast.Attribute) and n.attr in ('contact', 'ncon', 'normal_part'):
            out.append((n.lineno, '.' + n.attr))
        if isinstance(n, ast.keyword) and n.arg in ('contacts', 'normal_part'):
            out.append((n.value.lineno, n.arg + '='))
    return out


class GraspLeakStatic(unittest.TestCase):
    def test_no_contact_reads_in_run_b(self):
        """run_b_assembly read candidate.get('contacts') until the first live run: the form with .get was not looked for, and the files of run B were not looked at."""
        self.assertGreaterEqual(len(RUN_B), 10)
        for p in RUN_B + SRC:
            self.assertEqual(contact_reads(p.read_text()), [], p.name)
        for planted in ("x = c.get('contacts', ())", "x = c['contacts']", "k = 'contacts'; c[k]", "keys = ('id', 'normal_part')", "n = d.ncon", "p = d.contact.pos", "f(contacts=1)"):
            self.assertTrue(contact_reads(planted), planted)

    def setUp(self):
        self.texts = {p.name: p.read_text() for p in SRC}

    def test_no_contact_reads(self):
        for name, t in self.texts.items():
            m = CONTACT_READS.search(t)
            self.assertIsNone(m, name + ': contact-derived input in the policy path: %r' % (m.group(0) if m else ''))

    def test_no_literals_or_removed_names(self):
        for name, t in self.texts.items():
            for bad in FORBIDDEN_NAMES:
                self.assertNotIn(bad, t, name + ': removed name %s still present' % bad)
            for a, b in FORBIDDEN:
                self.assertIsNone(re.search(r'\[\s*%s\s*,\s*%s\s*,' % (re.escape(a), re.escape(b)), t),
                                  name + ': contact-derived literal [%s, %s, ...]' % (a, b))

    def test_call_site(self):
        self.assertIn('self._planner.grasp_normal(qh, self.pick.candidate', self.texts['carry.py'])
        self.assertIn('def grasp_normal(self, q_hold, candidate, digit)', self.texts['carry_plan.py'])


@unittest.skipUnless(os.environ.get('TRIM_ROOT') and os.environ.get('TRIM_TEST_LIBRARY'),
                     'needs TRIM_ROOT and TRIM_TEST_LIBRARY')
class GraspLeakBehaviour(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        from .carry_plan import CarryPlanner, set_inhand, inhand_from_library
        from .motion import observe_qpos
        root = Path(os.environ['TRIM_ROOT'])
        with open(os.environ['TRIM_TEST_LIBRARY']) as fh:
            lib = json.load(fh)
        cls.cand = lib['candidates'][0]
        cls.planner = CarryPlanner(root, 'D01', observe_qpos(root, 'S15').copy())
        cls.qh = observe_qpos(root, 'S15').copy()
        cls.pos, cls.quat = inhand_from_library(cls.cand['T_part_hand'])
        cls.set_inhand = staticmethod(set_inhand)

    def _normal(self, digit='thumb'):
        return np.array(self.planner.grasp_normal(self.qh, self.cand, digit))

    def test_unit_vector(self):
        self.set_inhand(self.planner, self.pos, self.quat)
        self.assertAlmostEqual(float(np.linalg.norm(self._normal())), 1.0, places=9)

    def test_sign_stable_under_penetration(self):
        self.set_inhand(self.planner, self.pos, self.quat)
        n0 = self._normal()
        for sh in (-0.003, 0.003, 0.006):
            self.set_inhand(self.planner, (np.array(self.pos) + sh * n0).tolist(), self.quat)
            self.assertGreater(float(self._normal() @ n0), 0.999, 'direction flipped at a %+.3f m shift' % sh)

    def test_missing_closure_target_raises(self):
        bad = dict(self.cand, close={k: v for k, v in self.cand['close'].items() if 'thumb_2' not in k})
        self.set_inhand(self.planner, self.pos, self.quat)
        with self.assertRaises(ValueError):
            self.planner.grasp_normal(self.qh, bad, 'thumb')


if __name__ == '__main__':
    unittest.main()
