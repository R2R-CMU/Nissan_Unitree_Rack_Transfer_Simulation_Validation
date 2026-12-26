import re
import unittest
from pathlib import Path

from trimstack import recipe as RC


class RecipeV2(unittest.TestCase):
    def setUp(self):
        self.r = RC.load('posture_pair_v2.json')

    def test_no_ramp_no_lat_hold_no_band(self):
        env = RC.environment(self.r, 'hold_on')
        self.assertEqual(env['TRIM_DEST_RAMP_IN_HOLD'], '0')
        self.assertEqual(env['TRIM_DEST_WINDOW_BAND'], '0')
        self.assertEqual(env['TRIM_PLACE_LEFT_HOLD'], '0')
        self.assertNotIn('TRIM_DEST_LAT_HOLD_WINDOW', env)

    def test_arm_setting_and_args_differ_only_in_posture(self):
        on = RC.launch_args(self.r, 'hold_on')
        off = RC.launch_args(self.r, 'hold_off')
        self.assertEqual(on[on.index('--left-rest') + 1], '0.4')
        self.assertEqual(off[off.index('--left-rest') + 1], 'off')
        self.assertEqual(RC.arm_setting(self.r, 'hold_on'), 0.4)
        self.assertIsNone(RC.arm_setting(self.r, 'hold_off'))
        self.assertEqual(on[:-2], off[:-2])

    def test_unknown_arm_refused(self):
        with self.assertRaises(ValueError):
            RC.environment(self.r, 'hold_maybe')

    def test_dock_x_is_a_parameter(self):
        self.assertEqual(RC.environment(self.r, 'hold_on')['TRIM_INSERT_X'], '-0.51')
        self.assertEqual(RC.environment(self.r, 'hold_on', dock_x=-0.38)['TRIM_INSERT_X'], '-0.38')

    def test_every_recipe_key_has_a_reader(self):
        src = ''.join(p.read_text() for p in Path(RC.__file__).resolve().parent.glob('*.py') if not p.name.startswith('test_'))
        def read(key, src): return re.search(r"environ(?:\.get\(|\[)\s*(['\"])%s\1" % key, src) is not None      # a name in a list, for example of the switches that a program knows, is no reader
        self.assertTrue(read('TRIM_A', "os.environ.get('TRIM_A', '0')")); self.assertFalse(read('TRIM_A', "KNOWN = ('TRIM_A', 'TRIM_AB'); os.environ.get('TRIM_AB')"))
        self.assertEqual({k for k in self.r['env'] if not k.startswith('TRIM_')}, {'MUJOCO_GL', 'OMP_NUM_THREADS'})      # these two are read by the libraries themselves
        for key in self.r['env']:
            self.assertTrue(read(key, src) or key in ('MUJOCO_GL', 'OMP_NUM_THREADS'), 'recipe key without a reader: ' + key)

    def test_no_local_paths_in_the_recipe_file(self):
        text = (RC.RECIPES / 'posture_pair_v2.json').read_text()
        self.assertIsNone(re.search(r'"/[A-Za-z]', text))   # no absolute path values
        self.assertNotIn('nissan' + '-dev', text)


class CheckRecord(unittest.TestCase):
    def test_same_record_passes_and_a_difference_is_reported(self):
        r = RC.load('posture_pair_v2.json')
        env = {k: v for k, v in RC.environment(r, 'hold_on').items()}
        rec = {k: v for k, v in env.items() if k not in ('MUJOCO_GL', 'OMP_NUM_THREADS')}
        rec['TRIM_DEST_LOG'] = {'path': 'TRIM_DEST_LOG'}
        cfg = {'environment': rec, 'left_rest': 0.4}
        self.assertEqual(RC.check_record(r, 'hold_on', cfg), [])
        cfg2 = {'environment': dict(rec, TRIM_PLACE_LEFT_HOLD='1'), 'left_rest': 0.4}
        self.assertTrue(any('TRIM_PLACE_LEFT_HOLD' in p for p in RC.check_record(r, 'hold_on', cfg2)))
        self.assertTrue(RC.check_record(r, 'hold_off', cfg))   # left_rest differs for the off arm


if __name__ == '__main__':
    unittest.main()
