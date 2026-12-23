import unittest
from trimstack.release_reaction import step, RState, HOLD_S, REBASE_S, SLOW

def run(samples, s=None):
    s = s or RState(); out = []
    for t, alarm, opn, rest in samples:
        s = step(s, t, alarm, opn, rest); out.append((round(t, 3), s.mode, s.cmd, s.speed))
    return s, out

def ticks(t0, t1, alarms=(), opn=True, rest=True):
    n = int(round((t1 - t0) / 0.01))
    return [(round(t0 + i * 0.01, 3), any(abs(t0 + i * 0.01 - a) < 1e-9 for a in alarms), opn, rest) for i in range(n + 1)]

class ReactionTests(unittest.TestCase):
    def test_alarm_before_release_keeps_old_behaviour(self):
        s, out = run(ticks(20.0, 20.2, alarms=(20.1,), opn=False))
        self.assertIn('old_backoff', [c for _, _, c, _ in out])
        self.assertEqual(s.mode, 'old')
        self.assertNotEqual(s.mode, 'not_free')

    def test_single_alarm_after_opening_stops_waits_and_continues_slowly(self):
        # G6r-like: one alarm at 28.41 while the fingers are open, no further alarm
        samples = ticks(27.0, 29.5, alarms=(28.41,))
        s, out = run(samples)
        self.assertNotEqual(s.mode, 'not_free')
        modes = [m for _, m, _, _ in out]
        self.assertIn('hold', modes); self.assertIn('slow', modes)
        t_hold = next(t for t, m, _, _ in out if m == 'hold')
        t_slow = next(t for t, m, _, _ in out if m == 'slow')
        self.assertAlmostEqual(t_hold, 28.41, places=2)
        self.assertGreaterEqual(t_slow - 28.41, HOLD_S + REBASE_S - 0.011)
        self.assertEqual(s.speed, SLOW)

    def test_never_moves_back_along_insertion_path_after_opening(self):
        samples = ticks(27.0, 29.0, alarms=(28.41,))
        _, out = run(samples)
        self.assertNotIn('old_backoff', [c for _, _, c, _ in out])

    def test_real_contact_that_stays_ends_hand_not_free(self):
        # contact of 3 N stays: the alarm comes back after the new baseline
        samples = ticks(27.0, 30.0, alarms=(28.41, 29.5))
        s, out = run(samples)
        self.assertEqual(s.mode, 'not_free')
        self.assertEqual(s.cmd, 'report_not_free')

    def test_arm_not_at_rest_delays_the_slow_continue(self):
        samples = ticks(27.0, 29.0, alarms=(28.41,), rest=False)
        s, out = run(samples)
        self.assertEqual(s.mode, 'rebase')
        self.assertNotEqual(s.speed, SLOW)

if __name__ == '__main__':
    unittest.main()
