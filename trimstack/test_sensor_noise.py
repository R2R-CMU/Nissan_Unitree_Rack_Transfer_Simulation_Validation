"""Tests of the measured sensor model (trimstack/sensor_noise.py). Statistics against the setting, planted wrong scale, repeatability,
truth unchanged, no effect on other random streams, latency and missing samples. No simulator is run here."""
import copy
import unittest
import numpy as np

from . import sensor_noise as SN

TEST_PROFILE = dict(
    gyro=dict(density_rad_s_rthz=2e-4, walk_rad_s_rthz=0.0, bias_rad_s=0.0),
    accel=dict(density_m_s2_rthz=2e-3, bias_m_s2=0.0),
    mount=dict(tilt_rad=0.0),
    joints=dict(bits=32, noise_rad=1e-3, zero_rad=0.0),
    rates=dict(noise_rad_s=1e-2),
    latency_ticks=0, missing_p=0.0,
)


def _with(profile_name, **over):
    """Temporary profile with overrides (deep copy, the module table is restored by the caller)."""
    p = copy.deepcopy(TEST_PROFILE)
    for k, v in over.items():
        if isinstance(v, dict):
            p[k].update(v)
        else:
            p[k] = v
    SN.PROFILES[profile_name] = p
    return p


def _zeros(n=20000):
    z = np.zeros((n, 43)), np.zeros((n, 43)), np.zeros((n, 3)), np.zeros((n, 3))
    return z


class Statistics(unittest.TestCase):
    def setUp(self):
        self.saved = dict(SN.PROFILES)

    def tearDown(self):
        SN.PROFILES.clear(); SN.PROFILES.update(self.saved)

    def run_model(self, name, seed=1, n=20000):
        m = SN.SensorNoise(name, seed)
        j, r, g, a = _zeros(n)
        out = []
        for k in range(n):
            out.append(m.measure(k * 1e-3, j[k], r[k], g[k], a[k]))
        return [np.array([o[i] for o in out]) for i in range(4)]

    def test_gyro_white_noise_matches_the_density(self):
        _with('t_gyro')
        jm, rm, gm, am = self.run_model('t_gyro')
        expect = 2e-4 * np.sqrt(500.0)
        sd = gm.std(axis=0)
        self.assertTrue(np.all(np.abs(sd / expect - 1.0) < 0.05), (sd, expect))

    def test_accel_white_noise_matches_the_density(self):
        _with('t_acc')
        jm, rm, gm, am = self.run_model('t_acc')
        expect = 2e-3 * np.sqrt(500.0)
        sd = am.std(axis=0)
        self.assertTrue(np.all(np.abs(sd / expect - 1.0) < 0.05), (sd, expect))

    def test_encoder_noise_and_quantisation(self):
        _with('t_enc', joints=dict(bits=12, noise_rad=1e-3, zero_rad=0.0))
        jm, rm, gm, am = self.run_model('t_enc')
        step = 2 * np.pi / 2 ** 12
        q = jm / step
        self.assertLess(np.max(np.abs(q - np.round(q))), 1e-6)            # on the grid
        self.assertLess(abs(float(jm.std()) - 1e-3) / 1e-3, 0.5)           # noise present (quantisation adds spread)
        # fine grid: the noise sd itself is pinned (5 percent), so a 2x or 0.5x joint noise is caught
        _with('t_enc30', joints=dict(bits=30, noise_rad=1e-3, zero_rad=0.0))
        jf, _, _, _ = self.run_model('t_enc30')
        self.assertLess(abs(float(jf.std()) / 1e-3 - 1.0), 0.05, 'joint noise sd must be the setting (1e-3 rad)')
        self.assertLess(abs(float(jf.mean())), 1e-4)

    def test_rate_noise_matches_the_setting(self):
        _with('t_rate')
        jm, rm, gm, am = self.run_model('t_rate')
        self.assertLess(abs(rm.std() / 1e-2 - 1.0), 0.05)

    def test_planted_wrong_scale_is_found(self):
        # the planted fault: the model is built with the gyro density doubled; the check against the setting must flag it
        _with('t_gyro_true')
        _with('t_gyro_bad', gyro=dict(density_rad_s_rthz=4e-4))           # wrong by 2x
        _, _, gm, _ = self.run_model('t_gyro_bad')
        expect = 2e-4 * np.sqrt(500.0)                       # the setting, as a literal
        ratio = gm.std(axis=0) / expect
        self.assertTrue(np.all(np.abs(ratio - 2.0) < 0.1), 'measured/setting ratio should be 2 (got %s)' % ratio)

    def test_constant_bias_is_per_run_and_repeatable(self):
        _with('t_bias', gyro=dict(bias_rad_s=1e-2, density_rad_s_rthz=0.0))
        a = SN.SensorNoise('t_bias', 5).gyro_bias
        b = SN.SensorNoise('t_bias', 5).gyro_bias
        c = SN.SensorNoise('t_bias', 6).gyro_bias
        np.testing.assert_array_equal(a, b)
        self.assertFalse(np.array_equal(a, c))
        np.testing.assert_allclose(a, [0.0125461749, 0.0017936478, 0.0038362895], atol=1e-9)   # literal, seed 5, bias 0.01 rad/s


class Behaviour(unittest.TestCase):
    def setUp(self):
        self.saved = dict(SN.PROFILES)
        _with('t_beh')

    def tearDown(self):
        SN.PROFILES.clear(); SN.PROFILES.update(self.saved)

    def test_same_seed_same_stream(self):
        j = np.linspace(0, 1, 43); r = np.zeros(43); g = np.zeros(3); a = np.zeros(3)
        m1 = SN.SensorNoise('t_beh', 21); m2 = SN.SensorNoise('t_beh', 21)
        for k in range(200):
            o1 = m1.measure(k, j, r, g, a); o2 = m2.measure(k, j, r, g, a)
            for x, y in zip(o1, o2):
                np.testing.assert_array_equal(x, y)

    def test_truth_inputs_not_changed(self):
        j = np.linspace(0, 1, 43); r = np.linspace(-1, 1, 43); g = np.array([0.1, 0.2, 0.3]); a = np.array([0.0, 0.0, 9.81])
        keep = [x.copy() for x in (j, r, g, a)]
        m = SN.SensorNoise('t_beh', 3)
        for k in range(50):
            m.measure(k, j, r, g, a)
        for x, y in zip((j, r, g, a), keep):
            np.testing.assert_array_equal(x, y)

    def test_no_effect_on_other_streams(self):
        before = np.random.get_state()[1].copy()
        m = SN.SensorNoise('t_beh', 21)
        for k in range(20):
            m.measure(k, np.zeros(43), np.zeros(43), np.zeros(3), np.zeros(3))
        after = np.random.get_state()[1]
        np.testing.assert_array_equal(before, after)                          # global numpy state untouched
        run_seed_stream = np.random.default_rng(21).random(5)                 # the run's own generator, first draws
        self.assertFalse(np.array_equal(SN.SensorNoise('t_beh', 21).rng.random(5), run_seed_stream))  # the model does not use it
        self.assertEqual(list(SN.SensorNoise('t_beh', 21).rng.bit_generator.seed_seq.entropy), [0x5E450001, 21])  # its own seed sequence

    def test_latency_delays_whole_samples(self):
        _with('t_lat', latency_ticks=2, joints=dict(bits=32, noise_rad=0.0, zero_rad=0.0),
              rates=dict(noise_rad_s=0.0), gyro=dict(density_rad_s_rthz=0.0), accel=dict(density_m_s2_rthz=0.0))
        m = SN.SensorNoise('t_lat', 1)
        outs = []
        for k in range(10):
            j = np.full(43, float(k))
            outs.append(m.measure(k, j, np.zeros(43), np.zeros(3), np.zeros(3))[0][0])
        self.assertAlmostEqual(outs[5], 3.0, places=6)                          # two ticks late (32-bit quantisation step)

    def test_missing_samples_hold_the_last_value(self):
        _with('t_miss', missing_p=0.2, joints=dict(bits=32, noise_rad=0.0, zero_rad=0.0),
              rates=dict(noise_rad_s=0.0), gyro=dict(density_rad_s_rthz=0.0), accel=dict(density_m_s2_rthz=0.0))
        m = SN.SensorNoise('t_miss', 2)
        n = 5000; prev = None; held = 0
        for k in range(n):
            j = np.full(43, float(k))
            out = m.measure(k, j, np.zeros(43), np.zeros(3), np.zeros(3))[0][0]
            if prev is not None and out == prev:
                held += 1
            prev = out
        self.assertLess(abs(held / n - 0.2), 0.03)

    def test_unknown_profile_refused(self):
        with self.assertRaises(ValueError):
            SN.SensorNoise('no_such_profile', 1)




class BitIdentity(unittest.TestCase):
    """With the profile unset, policy_inputs returns the exact values unchanged (both sample sites use it)."""

    def test_unset_returns_the_exact_values(self):
        rng = np.random.default_rng(7)
        q = rng.normal(size=43); v = rng.normal(size=43); g = rng.normal(size=3); a = rng.normal(size=3)
        out = SN.policy_inputs(None, 1.234, q, v, g, a)
        for x, y in zip(out, (q, v, g, a)):
            np.testing.assert_array_equal(x, y)
            self.assertIsNot(x, y)                                  # copies, the physics arrays are not handed out

    def test_unset_matches_recorded_bus_rows(self):
        import os
        bus = os.environ.get('S0_BUS')
        if not (bus and os.path.exists(bus)):
            print('SKIP test_unset_matches_recorded_bus_rows (S0_BUS unset)')
            self.skipTest('S0_BUS unset')
        S = np.load(bus)['sensors']
        for k in (0, 5000, 20000):
            j, r, g, a = SN.policy_inputs(None, k * 1e-3, S[k, 0:43], S[k, 43:86], S[k, 86:89], S[k, 89:92])
            np.testing.assert_array_equal(np.concatenate([j, r, g, a]), S[k, 0:92])

    def test_set_profile_changes_the_policy_inputs_only(self):
        m = SN.SensorNoise('medium', 4)
        q = np.linspace(0, 1, 43)
        j, r, g, a = SN.policy_inputs(m, 0.0, q, np.zeros(43), np.zeros(3), np.zeros(3))
        self.assertFalse(np.array_equal(j, q))


class OutputFaults(unittest.TestCase):
    """Output-level checks: each error term must appear in measure() output (a planted removal of any term must fail)."""

    def setUp(self):
        self._saved = dict(SN.PROFILES)

    def tearDown(self):
        SN.PROFILES.clear(); SN.PROFILES.update(self._saved)

    def _quiet(self, tilt=0.0):
        # no white noise, no walk, no quantisation to speak of, no latency or missing samples
        _with('quiet', gyro=dict(density_rad_s_rthz=0.0, walk_rad_s_rthz=0.0, bias_rad_s=0.05),
              accel=dict(density_m_s2_rthz=0.0, bias_m_s2=0.2), mount=dict(tilt_rad=tilt),
              joints=dict(bits=30, noise_rad=0.0, zero_rad=0.01), rates=dict(noise_rad_s=0.0),
              latency_ticks=0, missing_p=0.0)
        return SN.SensorNoise('quiet', 5)

    def test_gyro_bias_and_accel_bias_appear_in_output(self):
        m = self._quiet()
        g = np.array([0.1, -0.2, 0.3]); a = np.array([0.0, 0.0, 9.81])
        out = m.measure(0.0, np.zeros(43), np.zeros(43), g, a)
        np.testing.assert_allclose(out[2], g + m.gyro_bias, atol=1e-12)
        np.testing.assert_allclose(out[3], a + m.accel_bias, atol=1e-12)
        np.testing.assert_allclose(m.gyro_bias, [0.06273087, 0.00896824, 0.01918145], atol=1e-7)   # literal, seed 5, bias 0.05 rad/s
        np.testing.assert_allclose(m.accel_bias, [0.1595425, 0.1393533, 0.7138984], atol=1e-6)         # literal, seed 5, bias 0.2 m/s2

    def test_joint_zero_error_appears_in_output(self):
        m = self._quiet()
        j = np.linspace(-0.5, 0.5, 43)
        out = m.measure(0.0, j, np.zeros(43), np.zeros(3), np.zeros(3))
        np.testing.assert_allclose(out[0] - j, m.zero_err, atol=1e-8)     # quantisation step 2 pi / 2^30 = 5.8e-9 rad
        np.testing.assert_allclose(m.zero_err[:3], [-0.00339685, 0.00278085, -0.00547727], atol=1e-7)  # literal, seed 5, sigma 0.01 rad

    def test_mount_rotates_gyro_and_accel_output(self):
        m = self._quiet(tilt=0.02)
        out = m.measure(0.0, np.zeros(43), np.zeros(43), np.array([0.3, 0, 0]), np.array([0, 0, 9.81]))
        R = np.array([[0.999801066, -0.018819575, -0.006607003], [0.018769742, 0.999795513, -0.00752516],
                      [0.006747272, 0.007399651, 0.999949858]])
        np.testing.assert_allclose(out[2], R @ (np.array([0.3, 0, 0]) + m.gyro_bias), atol=1e-8)
        np.testing.assert_allclose(out[3], R @ (np.array([0, 0, 9.81]) + m.accel_bias), atol=1e-8)
        self.assertFalse(np.allclose(m.R_mount, np.eye(3)))
        self.assertAlmostEqual(np.linalg.det(m.R_mount), 1.0, places=9)
        np.testing.assert_allclose(m.R_mount, [[0.999801066, -0.018819575, -0.006607003],
                                               [0.018769742, 0.999795513, -0.00752516],
                                               [0.006747272, 0.007399651, 0.999949858]], atol=1e-8)   # literal: seed 5, tilt 0.02 rad

    def test_latency_one_tick_shifts_all_channels(self):
        _with('lat1', gyro=dict(density_rad_s_rthz=0.0, walk_rad_s_rthz=0.0, bias_rad_s=0.0),
              accel=dict(density_m_s2_rthz=0.0, bias_m_s2=0.0), mount=dict(tilt_rad=0.0),
              joints=dict(bits=30, noise_rad=0.0, zero_rad=0.0), rates=dict(noise_rad_s=0.0),
              latency_ticks=1, missing_p=0.0)
        m = SN.SensorNoise('lat1', 3)
        o1 = m.measure(0.0, np.full(43, 0.1), np.full(43, 1.0), np.zeros(3), np.zeros(3))
        o2 = m.measure(0.001, np.full(43, 0.2), np.full(43, 2.0), np.array([0.5, 0, 0]), np.array([0, 0, 3.0]))
        np.testing.assert_allclose(o1[0], 0.1, atol=1e-8)                 # tick 0 has no older sample: returns itself
        np.testing.assert_allclose(o2[0], 0.1, atol=1e-8)                 # one tick late on the joints
        np.testing.assert_allclose(o2[1], 1.0, atol=1e-8)                 # and on the rates
        np.testing.assert_allclose(o2[2], [0.0, 0.0, 0.0], atol=1e-12)    # and on the gyro (tick 0 gyro was zero)
        np.testing.assert_allclose(o2[3], [0.0, 0.0, 0.0], atol=1e-12)    # and on the accel
        m3 = SN.SensorNoise('lat1', 3)
        m3.measure(0.0, np.zeros(43), np.zeros(43), np.array([0.5, 0, 0]), np.array([0, 0, 3.0]))
        o3 = m3.measure(0.001, np.zeros(43), np.zeros(43), np.array([0.7, 0, 0]), np.array([0, 0, 4.0]))
        np.testing.assert_allclose(o3[2], [0.5, 0, 0], atol=1e-12)       # gyro one tick late
        np.testing.assert_allclose(o3[3], [0, 0, 3.0], atol=1e-12)       # accel one tick late


class SensorModelBinding(unittest.TestCase):
    def test_unknown_profile_is_refused_with_a_clear_error(self):
        with self.assertRaises(ValueError):
            SN.config_record('no_such_profile')
        with self.assertRaises(ValueError):
            SN.SensorNoise('no_such_profile', 1)

    def test_policy_inputs_copies_when_unset(self):
        q = np.arange(43.0)
        j, r, g, a = SN.policy_inputs(None, 0.0, q, q, np.zeros(3), np.zeros(3))
        self.assertFalse(np.shares_memory(j, q))



class BiasWalk(unittest.TestCase):
    def setUp(self):
        self.saved = dict(SN.PROFILES)

    def tearDown(self):
        SN.PROFILES.clear(); SN.PROFILES.update(self.saved)

    def test_walk_spread_after_one_second_is_the_setting(self):
        # walk 1e-3 rad/s/rthz: after 1000 ticks (1 s) the walk sd is 1e-3 rad/s (literal), checked over 200 runs
        _with('walk1', gyro=dict(density_rad_s_rthz=0.0, walk_rad_s_rthz=1e-3, bias_rad_s=0.0),
              accel=dict(density_m_s2_rthz=0.0, bias_m_s2=0.0), mount=dict(tilt_rad=0.0),
              joints=dict(bits=30, noise_rad=0.0, zero_rad=0.0), rates=dict(noise_rad_s=0.0),
              latency_ticks=0, missing_p=0.0)
        xs = []
        for s_ in range(400):
            m = SN.SensorNoise('walk1', s_)
            for k in range(1000):
                out = m.measure(k * 1e-3, np.zeros(43), np.zeros(43), np.zeros(3), np.zeros(3))
            xs.append(out[2])
        sd = np.std(np.array(xs), axis=0)                       # all three axes
        self.assertTrue(np.all(np.abs(sd / 1e-3 - 1.0) < 0.08), 'walk sd after 1 s was %s, expected 1e-3' % sd)


class SensorModelBindingPlacement(unittest.TestCase):
    """The model must be bound outside any 'if seed' condition (seed 0 is a valid run seed)."""

    def _engine_source(self):
        import os
        with open(os.path.join(os.path.dirname(os.path.abspath(SN.__file__)), 'engine.py')) as f:
            return f.read()

    def test_binding_is_outside_the_seed_condition(self):
        import ast
        tree = ast.parse(self._engine_source())
        sim = [n for n in ast.walk(tree) if isinstance(n, ast.FunctionDef) and n.name == 'simulate']
        self.assertEqual(len(sim), 1)
        def is_bind(n):
            return isinstance(n, ast.Assign) and any(isinstance(t, ast.Name) and t.id == 'sensor_model' for t in n.targets)
        every = [n for n in ast.walk(sim[0]) if is_bind(n)]
        direct = [n for n in sim[0].body if is_bind(n)]
        self.assertTrue(direct, 'sensor_model must be bound directly in the body of simulate() (seed 0 must reach it)')
        self.assertEqual(len(every), len(direct), 'every sensor_model binding must be a direct statement of simulate(); found one nested in a condition')
        for n in ast.walk(sim[0]):
            if isinstance(n, ast.IfExp):
                self.assertFalse(any(isinstance(x, ast.Name) and x.id == 'seed' for x in ast.walk(n.test)),
                                 'sensor_model must not depend on seed (conditional expression at line %d)' % n.lineno)

if __name__ == '__main__':
    unittest.main()

