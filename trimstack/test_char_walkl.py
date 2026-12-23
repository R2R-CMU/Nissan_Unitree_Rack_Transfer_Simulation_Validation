"""Schedule parsing for the loaded steering study (walkl:<vx>:<vy>:<wz>:<sec>, development)."""
import unittest

from trimstack.char_schedule import parse


class WalkLateral(unittest.TestCase):
    def test_walkl_parses(self):
        s = parse('walkl:0.28:0.25:0:2')
        self.assertEqual((s['kind'], s['vx'], s['vy'], s['wz'], s['sec'], s['budget']), ('walkl', 0.28, 0.25, 0.0, 2.0, 2.0))

    def test_walk_unchanged(self):
        s = parse('walk:0.28:0.10:4')
        self.assertEqual((s['kind'], s['vx'], s['wz'], s['sec']), ('walk', 0.28, 0.10, 4.0))
        self.assertNotIn('vy', s)

    def test_pre_parses(self):
        s = parse('pre:0.25:0.4:0.28:0:2.5')
        self.assertEqual((s['kind'], s['vy'], s['pre'], s['vx'], s['wz'], s['sec'], s['budget']), ('pre', 0.25, 0.4, 0.28, 0.0, 2.5, 2.9))

    def test_pre_range(self):
        for bad in ('pre:0.31:0.4:0.28:0:2.5', 'pre:0.25:1.5:0.28:0:2.5', 'pre:0.25:0.4:0.28:0:2.5:1'):
            with self.assertRaises(ValueError):
                parse(bad)

    def test_seq_parses(self):
        s = parse('seq:st:2/fw:0.20:0.6/st:2/fw:0.28:1.0')
        self.assertEqual(s['kind'], 'seq')
        self.assertEqual(s['steps'], [('st', 0., 2.), ('fw', 0.2, 0.6), ('st', 0., 2.), ('fw', 0.28, 1.0)])
        self.assertAlmostEqual(s['budget'], 5.6)

    def test_seq_dose_speeds(self):
        s = parse('seq:st:2.5/fw:0.28:0.4/st:2.5/fw:0.35:0.6/st:2.5')
        self.assertEqual([x[1] for x in s['steps'] if x[0] == 'fw'], [0.28, 0.35])

    def test_seq_lateral_reverse(self):
        s = parse('seq:bk:0.28:3.0/st:2.5/lt:0.30:2.5/st:2.5/lt:-0.40:2.5/st:2.5')
        self.assertEqual([x[:2] for x in s['steps'] if x[0] in ('bk', 'lt')], [('bk', -0.28), ('lt', 0.3), ('lt', -0.4)])
        for bad in ('seq:lt:0:2', 'seq:lt:0.61:2', 'seq:bk:0.3:3.5', 'seq:bk:0:1'):
            with self.assertRaises(ValueError):
                parse(bad)

    def test_seq_range(self):
        for bad in ('seq:fw:0.61:1.0', 'seq:fw:0.2:2.5', 'seq:st:4', 'seq:jog:1', 'seq:'):
            with self.assertRaises(ValueError):
                parse(bad)

    def test_walkl_range(self):
        for bad in ('walkl:0.28:0.31:0:2', 'walkl:0.28:0.25:0.6:2', 'walkl:0.28:0.25:0:11', 'walkl:0.28:0.25:0', 'walkl:0.28:0.25:0:2:1'):
            with self.assertRaises(ValueError):
                parse(bad)


if __name__ == '__main__':
    unittest.main()
