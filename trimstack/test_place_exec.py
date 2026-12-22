"""NOTES 39bg: execution of the placement profile's finger grip offset and plan trace through SegmentTrack. Offline unit
tests (no sim). The grip weight and the motor-order map must equal the bench's (insert_bench)."""
import unittest

import numpy as np

from . import transfer_place as tp
from . import insert_bench as ib
from .transfer_place import ARM

N = 43                       # actuator count of the place track (arm, hand and waist as the carry passes them)
ORDER = np.arange(N)


def _track(segs, grip=None):
    kp = np.full(N, 10.)
    kd = np.full(N, 1.)
    lim = np.full(N, 1e3)
    t = tp.SegmentTrack(segs, kp, kd, lim, insert_len_m=None)
    t.grip_off = grip
    return t


def _seg(name, seconds, base):
    a = np.tile(np.asarray(base, float), (6, 1))
    a[:, 36:43] = np.linspace(0.1, 0.2, 6)[:, None] + np.arange(7) * 0.01
    return (name, seconds, a, np.zeros_like(a))


def _expected(seg, t_in_seg):
    """The planned target the track must issue at time t_in_seg into the segment (the track's own interpolation law)."""
    name, seconds, angles, _ = seg
    u = min(1., t_in_seg / seconds) if seconds > 0 else 1.
    k, s = tp._smooth_index(u, len(angles))
    return angles[k] + s * (angles[k + 1] - angles[k])


class GripWeightParity(unittest.TestCase):
    def test_weight_matches_the_bench_formula(self):
        self.assertEqual(set(tp.GRIP_CMD_STAGES), set(ib.GRIP_CMD_STAGES) | {'stall_hold', 'backout'})
        for name in ('squeeze', 'raise trim', 'align at mouth', 'reestimate transition', 'insert', 'set-down', 'stall hold',
                     'stall backout', 'hold', 'static hold 1', 'engage dwell', 'reestimate hold',
                     'retract', 'walk posture', 'settle', 'release'):   # bench names; engine names are in the stall test
            for t in (0., 0.1, 0.3, 1.0):
                self.assertEqual(tp.grip_command_weight(name, t), ib.grip_command_weight(name, t), (name, t))

    def test_release_ramps_out_over_the_bench_ramp(self):
        self.assertEqual(tp.GRIP_RELEASE_RAMP_S, ib.GRIP_RELEASE_RAMP_S)
        self.assertAlmostEqual(tp.grip_command_weight('release', 0.0), 1.0)
        self.assertAlmostEqual(tp.grip_command_weight('release', tp.GRIP_RELEASE_RAMP_S), 0.0)

    def test_motor_map_matches_the_bench_on_a_permuted_finger_order(self):
        g = np.arange(7, dtype=float) + 1.
        order = np.concatenate([np.arange(36), np.array([36, 37, 38, 41, 42, 39, 40])])
        self.assertTrue(np.array_equal(tp.motor_grip_offset(g, order), ib.motor_grip_offset(g, order)))
        self.assertTrue(np.array_equal(tp.motor_grip_offset(g, order), g[[0, 1, 2, 5, 6, 3, 4]]))


class ExecutionTrace(unittest.TestCase):
    def test_off_track_issues_the_planned_targets(self):
        base = np.linspace(0., 0.5, N)
        seg = _seg('retract', 0.5, base)
        t = _track([seg])
        t.step(base, np.zeros(N), ORDER)
        self.assertTrue(np.allclose(t.last_target, _expected(seg, tp.DT)))

    def test_closed_stage_grip_command_is_nonzero_and_equals_the_bench_formula(self):
        base = np.linspace(0., 0.5, N)
        g = np.zeros(N); g[36:43] = np.array([0.02, -0.06, -0.02, 0.01, 0.006, 0.026, 0.015])
        grip = tp.motor_grip_offset(g[36:43], ORDER)
        seg = _seg('insert', 1.0, base)
        t = _track([seg], grip=grip)
        t.step(base, np.zeros(N), ORDER)
        w = ib.grip_command_weight('insert', tp.DT)
        self.assertTrue(np.allclose(t.last_target - _expected(seg, tp.DT), np.r_[np.zeros(36), w * grip]))
        self.assertGreater(np.abs(t.last_target[36:43] - _expected(seg, tp.DT)[36:43]).max(), 0.0)

    def test_release_stage_grip_ramps_out_with_the_bench_weight(self):
        base = np.linspace(0., 0.5, N)
        grip = np.full(7, 0.05)
        seg = _seg('release', 1.0, base)
        a = _track([seg], grip=grip)
        b = _track([seg], grip=None)
        for n_steps in (1, int(round(0.5 * tp.GRIP_RELEASE_RAMP_S / tp.DT))):
            while a.t < n_steps * tp.DT - 1e-12 or a.t == 0.0 and n_steps == 1 and a.k == 0 and not a.names:
                a.step(base, np.zeros(N), ORDER)
                break
        # direct: weight at the first tick and at mid ramp, both equal to the bench weight times the grip
        a = _track([seg], grip=grip)
        b = _track([seg], grip=None)
        a.step(base, np.zeros(N), ORDER); b.step(base, np.zeros(N), ORDER)
        w0 = ib.grip_command_weight('release', tp.DT)
        self.assertTrue(np.allclose(a.last_target[-7:] - b.last_target[-7:], w0 * grip))
        self.assertGreater(w0, 0.9)
        mid = int(round(0.5 * tp.GRIP_RELEASE_RAMP_S / tp.DT))
        for _ in range(mid - 1):
            a.step(base, np.zeros(N), ORDER); b.step(base, np.zeros(N), ORDER)
        w_mid = ib.grip_command_weight('release', a.t)
        self.assertTrue(0.4 < w_mid < 0.6)
        self.assertTrue(np.allclose(a.last_target[-7:] - b.last_target[-7:], w_mid * grip))

    def test_stall_response_keeps_the_grip_continuous_through_step(self):
        """Drives a real stall through step(): arm lag after the baseline, backout to completion. The grip track and a
        grip-free track run in lockstep; the finger difference must equal the grip on every tick (weight 1 through
        insert, stall_hold and backout) and the grip track's finger command must never jump."""
        base = np.linspace(0., 0.5, N)
        g = np.full(7, 0.05)
        ins = _seg('insert', 2.0, base)
        ins = (ins[0], ins[1], ins[2], ins[3])
        a = _track([ins], grip=g)
        b = _track([ins], grip=None)
        a.insert_len_m = b.insert_len_m = 0.05
        a.stall = b.stall = None
        seen = []
        prev = None
        for tick in range(4000):
            if a.done and b.done:
                break
            sa = np.array(a.last_target if a.last_target is not None else base, float)
            sb = np.array(b.last_target if b.last_target is not None else base, float)
            if tick > 60:
                sa[ARM] += 0.1          # sustained arm lag: the stall detector trips after its baseline
                sb[ARM] += 0.1
            a.step(sa, np.zeros(N), ORDER)
            b.step(sb, np.zeros(N), ORDER)
            diff = a.last_target[-7:] - b.last_target[-7:]
            seen.append(a.names[-1] if a.names else '')
            self.assertTrue(np.allclose(diff, g, atol=1e-9), (tick, seen[-1], diff))
            if prev is not None:
                self.assertLess(np.abs(a.last_target[-7:] - prev[-7:]).max(), 0.02, (tick, seen[-1]))
            prev = a.last_target.copy()
        self.assertIsNotNone(a.stall)
        self.assertIn('stall_hold', a.names)
        self.assertIn('backout', a.names)
        self.assertTrue(a.done)

if __name__ == '__main__':
    unittest.main()
