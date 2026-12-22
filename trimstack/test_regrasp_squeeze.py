"""Dev regrasp squeeze (NOTES 42): default off; commanded finger target only, monitors on the nominal target."""
import tempfile, unittest
from unittest import mock
import numpy as np
from . import motion, shelf_regrasp as S
from .motion import Pick
from .job import ROOT


class TestSqueeze(unittest.TestCase):
    def _pick(self, squeeze):
        p = Pick(ROOT, 'S07', None, [], squeeze_rad=squeeze)
        q0 = p.initial_qpos[7:][p.arm.order]
        names = p.arm.fingers
        opened = {n: 0. for n in names}; shut = {n: 0. for n in names}
        shut['right_hand_index_0_joint'] = .3; shut['right_hand_thumb_1_joint'] = -.2   # two closing joints
        p.arm.ctx = dict(shut_q=p.arm.fingers_q(shut), candidate={'open': opened})
        A = np.stack([q0, q0]); ff = np.zeros((2, 43))
        p.path = [('align', .1, A, ff), ('close', .5, A, ff), ('check grip', .2, A[-1:], ff[-1:]),
                  ('lift', .3, A[-1:], ff[-1:]), ('settle at source', 1., A[-1:], ff[-1:])]
        p.index, p.t = 0, 0.
        return p

    def _run(self, squeeze, n=900):
        p = self._pick(squeeze)
        q = p.initial_qpos[7:].copy(); qd = np.zeros(43); imu = np.array([1., 0., 0., 0.])
        out, eff = [], []
        for _ in range(n):
            out.append(p.step(q, qd, imu)); eff.append(p.grip_effort)
        return p, np.array(out), np.array(eff)

    def test_validation_and_default(self):
        self.assertIsNone(Pick(ROOT, 'S07', None, []).squeeze)
        for bad in (0., -.01, .2):
            with self.assertRaises(ValueError):
                Pick(ROOT, 'S07', None, [], squeeze_rad=bad)
        order = dict(source='S07', destination='D01', part='part2')
        lib = dict(count=0, part_id='part2', candidates=[])
        with tempfile.TemporaryDirectory() as w:
            self.assertIsNone(S.ShelfRegrasp(ROOT, order, lib, None, w, []).regrasp_squeeze)
            self.assertNotIn('regrasp_squeeze', S.ShelfRegrasp(ROOT, order, lib, None, w, []).info)
            with self.assertRaises(ValueError):
                S.ShelfRegrasp(ROOT, order, lib, None, w, [], regrasp_squeeze=.5)

    def test_offset_only_on_closing_fingers_and_monitor_nominal(self):
        p0, off, e0 = self._run(None)
        p1, on, e1 = self._run(.08)
        kp = p1.arm.kp
        names = p1.arm.fingers
        m = p1.arm.m
        act = [m.joint(m.actuator_trnid[i, 0]).name for i in range(36, 43)]   # finger actuator order
        self.assertTrue(np.array_equal(on[:100], off[:100]))             # before 'close': unchanged
        self.assertTrue(np.array_equal(on[:, :36], off[:, :36]))         # body and arm: unchanged
        self.assertTrue(np.array_equal(e0, e1))                          # frozen fingers: same reading
        i0, t1 = 36 + act.index('right_hand_index_0_joint'), 36 + act.index('right_hand_thumb_1_joint')
        held = on[-1] - off[-1]
        self.assertAlmostEqual(held[i0], kp[i0] * .08, places=6)
        self.assertAlmostEqual(held[t1], -kp[t1] * .08, places=6)
        others = [j for j in range(36, 43) if j not in (i0, t1)]
        self.assertTrue(np.allclose(held[others], 0.))
        mid = on[350] - off[350]                                         # mid-'close': partly ramped
        self.assertTrue(0. < mid[i0] < kp[i0] * .08)

    def _track(self, squeeze, free_from_phase=None, n=1300):
        """Fingers blocked 0.042 rad short of nominal along the closing direction (held part), or tracking the
        commanded target exactly once the Pick reaches free_from_phase (empty hand: 'close'; slip: 'check grip')."""
        p = self._pick(squeeze)
        a = p.arm
        q = p.initial_qpos[7:].copy(); qd = np.zeros(43); imu = np.array([1., 0., 0., 0.])
        shut = a.fingers_q({n: (.3 if n == 'right_hand_index_0_joint' else -.2 if n == 'right_hand_thumb_1_joint' else 0.)
                            for n in a.fingers})
        dir_j = np.sign(shut)
        free = False
        for _ in range(n):
            if p.done:
                break
            if free_from_phase and p.phase == free_from_phase:
                free = True
            cmd = p.target[-7:].copy()
            if p.squeeze_now is not None:
                cmd = np.clip(cmd + p.squeeze_now, p.finger_lo, p.finger_hi)
            if free:
                q[a.order[-7:]] = cmd
            else:
                blocked = cmd.copy()
                d_act = dir_j[a.order[-7:] - 36]
                blocked = np.where(d_act != 0, p.target[-7:] - d_act * .042, cmd)
                q[a.order[-7:]] = blocked
            p.step(q, qd, imu)
        return p

    def test_monitors_still_detect_empty_and_slip(self):
        for sq in (None, .04, .08, .12):
            p = self._track(sq, free_from_phase='close')
            self.assertEqual(p.reason, 'no opposed finger load', sq)
            p = self._track(sq, free_from_phase='lift')                  # slips at lift
            self.assertEqual(p.reason, 'opposed finger load lost', sq)
            p = self._track(sq)                                          # held throughout: no stop
            self.assertFalse(p.reason in ('no opposed finger load', 'opposed finger load lost'), (sq, p.reason))

    def test_regrasp_only(self):
        from types import SimpleNamespace
        seen = []
        fake = SimpleNamespace(state='observe 3', bank={'candidates': []}, diag=None, clearance=object(), info={},
                               regrasp_recentre=None, regrasp_squeeze=.04, support_recentred=False, steps=1,
                               _plan_variants=lambda T, o, q, kw, nxt, **k: seen.append(dict(kw)) or (None, []),
                               _record=lambda **kw: None, _stop=lambda r: None, _recentre_due=lambda r: False)
        with mock.patch.object(S, 'rank', lambda lib, T, limit: []):
            S.ShelfRegrasp._plan_next_impl(fake, np.eye(4), np.zeros(50), None)
        self.assertEqual(seen[0].get('squeeze_rad'), .04)
        fake.state, fake.stroke2_lib, fake._step_again = 'observe 2', {'candidates': []}, lambda j: False
        seen.clear()
        with mock.patch.object(S, 'rank', lambda lib, T, limit: []):
            S.ShelfRegrasp._plan_next_impl(fake, np.eye(4), np.zeros(50), None)
        self.assertNotIn('squeeze_rad', seen[0])


if __name__ == '__main__':
    unittest.main()
