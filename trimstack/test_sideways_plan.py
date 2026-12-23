"""No-physics test of the real TransferMission.start plan build (sideways transit, flags in the launch environment).
Each case runs in a subprocess because the flags are read at import time. The mission object is built without
__init__; the skill creation and the event are stubbed. Nothing here runs physics."""
import json, os, subprocess, sys, unittest

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
LAUNCH_ENV = dict(TRIM_ONE_CONTROLLER='1', TRIM_ONE_NEW='1', TRIM_ONE_CLOSEOUT='1', TRIM_LEG_ODOMETRY='1',
                  TRIM_SENSOR_WAIT_S='300', TRIM_PART_MONITOR='1', TRIM_LEFT_FOLD='1', TRIM_DEST_ODO='1')

SCRIPT = r'''
import json
import numpy as np
from unittest import mock
from trimstack import carry
M = carry.TransferMission
self = object.__new__(M)
self.plan = None
self.stage = None
self.events = []
out = {}
with mock.patch.object(M, "_new_skill", lambda s, *a, **k: None), \
     mock.patch.object(M, "_event", lambda s, text: text):
    plan_before = [('stand', 1.0), ('vis_back', 0.5), ('turn', -1.57), ('walk_to_y', 0.02, -1.57, 0.), ('turn', 1.57)]
    self.plan = list(plan_before)
    r = M.start(self, np.array([1., 0, 0, 0]), 0.9, 0.0, 0.9, np.zeros(43))
out['plan'] = [[it[0]] + [float(v) for v in it[1:]] for it in self.plan]
out['stage'] = self.stage
out['transit_test'] = bool(getattr(self, 'transit_test', False))
out['handover'] = bool(getattr(self, 'transit_handover', False))
print('RESULT ' + json.dumps(out))
'''


def run(extra):
    env = {k: v for k, v in os.environ.items() if not k.startswith('TRIM_')}
    env.update(LAUNCH_ENV)
    env.update(extra)
    env['PYTHONPATH'] = ROOT
    p = subprocess.run([sys.executable, '-B', '-c', SCRIPT], cwd=ROOT, env=env, capture_output=True, text=True, timeout=50)
    line = [l for l in p.stdout.splitlines() if l.startswith('RESULT ')]
    if not line:
        raise AssertionError('no result: ' + (p.stderr or p.stdout)[-800:])
    return json.loads(line[0][len('RESULT '):])


class PlanBuild(unittest.TestCase):
    def test_flags_off_plan_is_the_stock_leg(self):
        r = run({})
        self.assertFalse(r['transit_test'])
        self.assertEqual(r['stage'], 'leg2_skill')
        self.assertEqual([p[0] for p in r['plan']], ['stand', 'vis_back', 'turn', 'walk_to_y', 'turn'])

    def test_transit_plan_no_handover(self):
        r = run({'TRIM_TRANSIT_TEST': '1', 'TRIM_SIDEWAYS_DIST': '1', 'TRIM_TRANSIT_SPEEDS': '-0.40',
                 'TRIM_INSERT_Y': '0.02', 'TRIM_TRANSIT_LOG': 'transit_log_unused.json'})
        self.assertEqual(r['stage'], 'stand_test')
        self.assertEqual([p[0] for p in r['plan']], ['stand', 'vis_back', 'lat_hold', 'stand'])
        self.assertAlmostEqual(r['plan'][2][1], -0.40)
        self.assertAlmostEqual(r['plan'][3][1], 2.0)

    def test_handover_plan(self):
        r = run({'TRIM_TRANSIT_TEST': '1', 'TRIM_SIDEWAYS_DIST': '1', 'TRIM_SIDEWAYS_HANDOVER': '1',
                 'TRIM_TRANSIT_SPEEDS': '-0.40', 'TRIM_INSERT_Y': '0.02'})
        self.assertTrue(r['handover'])
        self.assertEqual(r['stage'], 'leg2_skill')                 # plan end starts the destination approach
        self.assertEqual([p[0] for p in r['plan']], ['stand', 'vis_back', 'lat_hold', 'stand', 'lat_corr'])
        self.assertAlmostEqual(r['plan'][3][1], 0.5)               # stand after the leg
        self.assertAlmostEqual(r['plan'][4][1], 0.02)              # correction target

    def test_handover_needs_distance_stop(self):
        with self.assertRaises(AssertionError):                    # the plan build raises: no result line
            run({'TRIM_TRANSIT_TEST': '1', 'TRIM_SIDEWAYS_HANDOVER': '1', 'TRIM_TRANSIT_SPEEDS': '-0.40'})

    def test_handover_needs_transit(self):
        r = run({'TRIM_SIDEWAYS_HANDOVER': '1'})                    # handover alone changes nothing
        self.assertFalse(r['handover'])
        self.assertEqual(r['stage'], 'leg2_skill')
        self.assertEqual([p[0] for p in r['plan']], ['stand', 'vis_back', 'turn', 'walk_to_y', 'turn'])



class NoBackPlan(unittest.TestCase):
    """TRIM_TRANSIT_NOBACK (merged from dev/transit-nobackup): no step back; the leg is lat_hold with a range floor."""
    NOBK = {'TRIM_TRANSIT_TEST': '1', 'TRIM_TRANSIT_NOBACK': '1', 'TRIM_TRANSIT_SPEEDS': '-0.40',
            'TRIM_TRANSIT_NOBACK_FLOOR': '0.40', 'TRIM_TRANSIT_NOBACK_LEAD': '0.20', 'TRIM_TRANSIT_NOBACK_S': '10'}

    def test_default_lead_is_the_usable_walk(self):
        r = run({k: v for k, v in self.NOBK.items() if k != 'TRIM_TRANSIT_NOBACK_LEAD'})
        self.assertAlmostEqual(r['plan'][1][3], 0.0725 + 0.04)   # 0.04 m default (D0 blead runs)

    def test_no_camera_options_is_the_stock_no_back_leg(self):
        r = run(self.NOBK)
        self.assertEqual([p[0] for p in r['plan']], ['stand', 'lat_hold', 'stand'])   # no vis_back, no turn
        self.assertEqual(r['plan'][1][1:3], [-0.40, 10.0])
        self.assertAlmostEqual(r['plan'][1][4], 0.40)                                  # the range floor is the 5th item
        self.assertAlmostEqual(r['plan'][1][3], 0.0725 + 0.20)                         # y_stop: INSERT_Y (default 0.0725) + lead
        self.assertEqual(r['stage'], 'stand_test')
        self.assertFalse(r['handover'])

    def test_camera_stop_targets_insert_y_without_lead(self):
        r = run(dict(self.NOBK, TRIM_SIDEWAYS_DIST='1'))
        self.assertEqual([p[0] for p in r['plan']], ['stand', 'lat_hold', 'stand'])
        self.assertAlmostEqual(r['plan'][1][3], 0.0725)                                # the camera stop subtracts its own coast

    def test_handover_adds_the_correction_and_the_short_stand(self):
        r = run(dict(self.NOBK, TRIM_SIDEWAYS_DIST='1', TRIM_SIDEWAYS_HANDOVER='1'))
        self.assertEqual([p[0] for p in r['plan']], ['stand', 'lat_hold', 'stand', 'lat_corr'])
        self.assertAlmostEqual(r['plan'][2][1], 0.5)                                   # STAND_AFTER_LEG_HANDOVER_S
        self.assertEqual(r['stage'], 'leg2_skill')
        self.assertTrue(r['handover'])

    def test_post_leg_flag_replaces_lat_corr_and_starts_the_stage(self):
        r = run(dict(self.NOBK, TRIM_SIDEWAYS_DIST='1', TRIM_SIDEWAYS_HANDOVER='1', TRIM_TRANSIT_POST_LEG='1'))
        self.assertEqual([p[0] for p in r['plan']], ['stand', 'lat_hold', 'stand'])   # no lat_corr item: the stage replaces it
        self.assertEqual(r['stage'], 'post_leg')

    def test_post_leg_flag_without_the_camera_options_raises(self):
        with self.assertRaises(AssertionError):
            run(dict(self.NOBK, TRIM_TRANSIT_POST_LEG='1'))

    def test_post_leg_flag_off_keeps_the_correction_item(self):
        r = run(dict(self.NOBK, TRIM_SIDEWAYS_DIST='1', TRIM_SIDEWAYS_HANDOVER='1'))
        self.assertEqual(r['stage'], 'leg2_skill')
        self.assertEqual(r['plan'][-1][0], 'lat_corr')

    def test_no_back_needs_the_transit_flag(self):
        with self.assertRaises(AssertionError):
            run({'TRIM_TRANSIT_NOBACK': '1'})


if __name__ == '__main__':
    unittest.main()
