"""Hand-computable checks for the per-digit wrench LP."""
import unittest

import numpy as np

from trimstack import wrench_lp as W


def _c(p, n, mu=0.65, mu_t=0.002, **kw):
    return dict(p=np.asarray(p, float), n=np.asarray(n, float), mu=mu, mu_t=mu_t, **kw)


class WrenchLPTests(unittest.TestCase):
    def test_two_opposed_normal_contacts(self):
        # Contacts at x=+-0.05 pushing inward along -x and +x. Moments about the origin vanish
        # for pure x-force. Only normal forces enter, so max s = Nmax of one contact.
        cts = [_c([0.05, 0, 0], [-1, 0, 0], Nmax=10.0), _c([-0.05, 0, 0], [1, 0, 0], Nmax=10.0)]
        s, status, _ = W.max_scale(cts, np.zeros(3), np.array([1.0, 0, 0, 0, 0, 0]))
        self.assertEqual(status, 0)
        self.assertAlmostEqual(s, 10.0, places=6)

    def test_joint_limit_on_one_digit(self):
        # Contact 2 (normal +x) pushes the part +x and is torque-limited: tau = A F with
        # A=[[1,0,0]], T=0.5 -> f2 <= 0.5. Contact 1 pushes -x, unlimited (Nmax=10). s = f2 - f1 <= 0.5.
        cts = [_c([0.05, 0, 0], [-1, 0, 0], Nmax=10.0),
               _c([-0.05, 0, 0], [1, 0, 0], A=[[1.0, 0, 0]], T=[0.5], digit='thumb')]
        s, status, _ = W.max_scale(cts, np.zeros(3), np.array([1.0, 0, 0, 0, 0, 0]))
        self.assertEqual(status, 0)
        self.assertAlmostEqual(s, 0.5, places=6)

    def test_split_contact_same_digit_equals_unsplit(self):
        # One limited contact on digit 'thumb' versus the same contact split into two coincident
        # contacts on that digit. Per-digit grouping must give the same multiple.
        base = dict(A=[[1.0, 0, 0]], T=[0.5], digit='thumb')
        one = [_c([0.05, 0, 0], [-1, 0, 0], Nmax=10.0), _c([-0.05, 0, 0], [1, 0, 0], **base)]
        split = [_c([0.05, 0, 0], [-1, 0, 0], Nmax=10.0), _c([-0.05, 0, 0], [1, 0, 0], **base),
                 _c([-0.05, 0, 0], [1, 0, 0], **base)]
        s1, st1, _ = W.max_scale(one, np.zeros(3), np.array([1.0, 0, 0, 0, 0, 0]))
        s2, st2, _ = W.max_scale(split, np.zeros(3), np.array([1.0, 0, 0, 0, 0, 0]))
        self.assertEqual((st1, st2), (0, 0))
        self.assertAlmostEqual(s1, 0.5, places=6)
        self.assertAlmostEqual(s2, s1, places=6)

    def test_different_digits_do_not_share_budget(self):
        # Two +x contacts at y=+-0.05 on different digits, each torque-limited to 0.5. Moments cancel
        # only when f_a = f_b, so s = 2*0.5 = 1.0 if the budgets are independent (per digit).
        # A shared per-contact budget would give the same value, so also check the same-digit case
        # below to be sure the grouping is what limits it.
        cts = [_c([0, 0.05, 0], [1, 0, 0], A=[[1.0, 0, 0]], T=[0.5], digit='thumb'),
               _c([0, -0.05, 0], [1, 0, 0], A=[[1.0, 0, 0]], T=[0.5], digit='index')]
        s, status, _ = W.max_scale(cts, np.zeros(3), np.array([1.0, 0, 0, 0, 0, 0]))
        self.assertEqual(status, 0)
        self.assertAlmostEqual(s, 1.0, places=6)
        same = [dict(c, digit='thumb') for c in cts]
        s2, status2, _ = W.max_scale(same, np.zeros(3), np.array([1.0, 0, 0, 0, 0, 0]))
        self.assertEqual(status2, 0)
        self.assertAlmostEqual(s2, 0.5, places=6)  # one digit shares 0.5 total

    def test_gravity_target_sign_and_moment(self):
        # Mass 1 kg, COM 0.1 m along +x from the reference point, gravity -z in part frame.
        t = W.gravity_target(1.0, np.array([0.1, 0, 0]), np.zeros(3), np.array([0, 0, -W.G]))
        self.assertTrue(np.allclose(t[:3], [0, 0, W.G]))  # hand supplies +z
        self.assertTrue(np.allclose(t[3:], -np.cross([0.1, 0, 0], [0, 0, -W.G])))

    def test_inconsistent_digit_limits_raise(self):
        cts = [_c([0.05, 0, 0], [-1, 0, 0], A=[[1.0, 0, 0]], T=[0.5], digit='thumb'),
               _c([-0.05, 0, 0], [1, 0, 0], A=[[1.0, 0, 0]], T=[0.7], digit='thumb')]
        with self.assertRaises(W.LPError):
            W.build(cts, np.zeros(3))


    def test_nonoptimal_status_raises(self):
        # A zero target makes s unbounded (HiGHS status 3); it must raise, not return 0.
        cts = [_c([0.05, 0, 0], [-1, 0, 0], Nmax=10.0)]
        with self.assertRaises(W.LPError):
            W.max_scale(cts, np.zeros(3), np.zeros(6))


if __name__ == '__main__':
    unittest.main()
