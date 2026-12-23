"""Regression: the rest gate must not accept the narrow-search wrong-edge stances (coordinator 2026-12-22).

Fixture: numeric per-frame rack fits (range m, edge m in pelvis frame, heading rad) of two stances whose true yaw is
-8 deg, displaced 0.2 m in range and lateral from the nominal 0.38 m stance (true range 0.58 m, lateral 0.22 m). The
fits head -5.1 deg, inside the +/-6 deg narrow search but outside the 5 deg heading limit, so the gate must refuse them.
The replay needs no images or seeds."""
import json, math, os, unittest
from trimstack import closeout as C

FIX = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'fixtures_rest_wrong_edge.json')


class RestWrongEdge(unittest.TestCase):
    def setUp(self):
        with open(FIX) as fh:
            self.cases = json.load(fh)

    def test_fixture_is_the_wrong_pair(self):
        self.assertEqual(len(self.cases), 2)
        for c in self.cases:
            self.assertEqual(c['yaw_true_deg'], -8)
            self.assertAlmostEqual(c['R_true'], 0.58, places=6)

    def test_gate_refuses_every_frame_on_heading_limit(self):
        for c in self.cases:
            reasons = [C.rest_refusal(f[2]) for f in c['frames']]
            self.assertTrue(all(r == 'heading_limit' for r in reasons), c['posture'])

    def test_gate_never_accepts(self):
        for c in self.cases:
            rc = C.RestConsistency()
            accepted = [rc.push(*f) for f in c['frames']]
            self.assertFalse(any(accepted), c['posture'])

    def test_spread_rules_alone_would_have_accepted_them(self):
        # Without the heading limit the wrong stance passes the range, edge and heading spreads (frames 2 to 6),
        # so the heading rule is the guard that matters for this case.
        for c in self.cases:
            w = c['frames'][2:7]
            rs = [f[0] for f in w]; es = [f[1] for f in w]; hs = [f[2] for f in w]
            self.assertLessEqual(max(rs) - min(rs), C.REST_CONS_RANGE_M)
            self.assertLessEqual(max(es) - min(es), C.REST_CONS_EDGE_M)
            self.assertLessEqual(max(hs) - min(hs), C.STANCE_YAW_RAD)
            self.assertGreater(abs(sum(es) / 5 + c['L_true']), 0.03)   # the lateral is off by more than 30 mm


class RestGyro(unittest.TestCase):
    def test_gyro_disagreement_refused(self):
        self.assertEqual(C.rest_refusal(math.radians(1.0), math.radians(-2.5)), 'gyro_disagree')

    def test_gyro_agreement_passes(self):
        self.assertIsNone(C.rest_refusal(math.radians(1.0), math.radians(2.0)))

    def test_no_gyro_only_heading_rule(self):
        self.assertIsNone(C.rest_refusal(math.radians(4.9)))
        self.assertEqual(C.rest_refusal(math.radians(5.0)), 'heading_limit')


if __name__ == '__main__':
    unittest.main()
