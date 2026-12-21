"""Unit tests: TRIM_PLACE_SONIC_REF=live (placement SONIC reference follows the commanded segment posture)."""
import unittest

import numpy as np

from trimstack import transfer_place as tp


class LiveRefTest(unittest.TestCase):
    def test_default_is_off(self):
        self.assertFalse(tp.SONIC_REF_LIVE)

    def test_update_writes_only_reference_ids(self):
        order = np.array([3, 7, 9, 12])                 # actuator index -> joint index (arm order)
        target = np.array([0.1, 0.2, 0.3, 0.4])          # commanded posture, actuator order
        targetq = {3: 9., 7: 9., 9: 9., 12: 9., 50: 9.}  # 50 is not an arm/waist reference
        tp.live_ref_update(targetq, order, ref_ids={3, 9, 12}, target=target)
        self.assertAlmostEqual(targetq[3], 0.1)
        self.assertAlmostEqual(targetq[9], 0.3)
        self.assertAlmostEqual(targetq[12], 0.4)
        self.assertEqual(targetq[7], 9.)                 # not a reference id: unchanged
        self.assertEqual(targetq[50], 9.)

    def test_reference_follows_the_segment_each_tick(self):
        n_act = 4
        order = np.arange(n_act)
        kp, kd = np.ones(n_act), np.zeros(n_act)
        limit = np.full(n_act, 100.)
        angles = np.array([np.zeros(n_act), np.full(n_act, 0.5), np.full(n_act, 1.0)])
        ff = np.zeros((3, n_act))
        seg = tp.SegmentTrack([('raise trim', 0.3, angles, ff)], kp, kd, limit)
        targetq = {i: -9. for i in range(n_act)}
        ref_ids = set(range(n_act))
        sensed = np.zeros(n_act)
        rates = np.zeros(n_act)
        last = []
        for _ in range(100000):
            if seg.done:
                break
            seg.step(sensed, rates, order)
            tp.live_ref_update(targetq, order, ref_ids, seg.last_target)
            last.append(seg.last_target.copy())
            # the reference equals the commanded posture of this tick
            for j in range(n_act):
                self.assertAlmostEqual(targetq[j], seg.last_target[j])
        # the commanded posture moves with the segment (not stuck at the start posture)
        self.assertGreater(len(last), 10)
        self.assertGreater(np.abs(last[-1] - last[0]).max(), 0.2)


if __name__ == '__main__':
    unittest.main()
