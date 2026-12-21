"""Turn fallback ladder (TRIM_TURN_LADDER, default off): unit tests on a stub arm. No simulator."""
import unittest

from . import motion


class _Stub:
    def __init__(self, ok_max, strict=False):
        self.turn = dict(name='baseline', pitch=1.45, seconds=1.65)
        self.stance = None
        self.strict_turn = strict
        self.turn_realized = {}
        self.turn_record = None
        self.ok_max = ok_max          # hang() succeeds at pitches up to this value and raises Unreachable above it
        self.calls = []

    def hang(self, q, part, candidate, pitch=1.45, seconds=1.65, solve=False):
        self.calls.append(pitch)
        if pitch > self.ok_max:
            raise motion.Unreachable('wrist IK')
        return ['seg', pitch]


class TurnLadderTests(unittest.TestCase):
    def setUp(self):
        self._old = motion.TURN_LADDER_ON

    def tearDown(self):
        motion.TURN_LADDER_ON = self._old

    def run_turn(self, stub):
        return motion._Arm.turn_trim(stub, None, None, None)

    def test_flag_off_falls_back_to_130(self):
        motion.TURN_LADDER_ON = False
        st = _Stub(ok_max=1.36)
        seg = self.run_turn(st)
        self.assertEqual(st.calls, [1.45, 1.30])
        self.assertEqual(seg, ['seg', 1.30])
        self.assertTrue(st.turn_record['fallback'])
        self.assertEqual(st.turn_record['fallback_reason'], 'wrist IK')
        self.assertNotIn('ladder_pitch', st.turn_record)

    def test_ladder_takes_intermediate_pitch_before_fallback(self):
        motion.TURN_LADDER_ON = True
        st = _Stub(ok_max=1.36)
        seg = self.run_turn(st)
        self.assertEqual(st.calls, [1.45, 1.40, 1.35])
        self.assertEqual(seg, ['seg', 1.35])
        self.assertFalse(st.turn_record['fallback'])
        self.assertEqual(st.turn_record['ladder_pitch'], 1.35)
        self.assertNotIn('fallback_reason', st.turn_record)

    def test_ladder_exhausted_still_falls_back(self):
        motion.TURN_LADDER_ON = True
        st = _Stub(ok_max=1.31)       # 1.40 and 1.35 fail; the 1.30 fallback succeeds
        seg = self.run_turn(st)
        self.assertEqual(st.calls, [1.45, 1.40, 1.35, 1.30])
        self.assertEqual(seg, ['seg', 1.30])
        self.assertTrue(st.turn_record['fallback'])
        self.assertNotIn('ladder_pitch', st.turn_record)

    def test_baseline_success_untouched(self):
        motion.TURN_LADDER_ON = True
        st = _Stub(ok_max=1.5)
        seg = self.run_turn(st)
        self.assertEqual(st.calls, [1.45])
        self.assertEqual(seg, ['seg', 1.45])
        self.assertFalse(st.turn_record['fallback'])
        self.assertNotIn('ladder_pitch', st.turn_record)

    def test_strict_turn_raises_without_ladder_or_fallback(self):
        motion.TURN_LADDER_ON = True
        st = _Stub(ok_max=1.0, strict=True)
        with self.assertRaises(motion.Unreachable):
            self.run_turn(st)
        self.assertEqual(st.calls, [1.45])


if __name__ == '__main__':
    unittest.main()
