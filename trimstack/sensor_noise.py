"""Measured sensor model for the policy side (TRIM_SENSOR_NOISE=<profile>; unset = exact samples, bit-identical to before).

One place: engine.py builds the policy Sample from the exact simulator values. SensorNoise.measure() turns the exact sample into the
measured one. Only the sample that goes to the policy (and to sensors.npz) is changed; physics, the evaluation and the recorded truth
stay exact. The random stream is its own: SeedSequence((SALT, seed)) so no other stream of a run is touched.

Error types (per profile, see PROFILES; each value carries its source or the label ASSUMED):
  gyro    white noise (density, sqrt-time), constant bias (per run), slow bias walk (random walk, per second)
  accel   white noise (density), constant bias (per run)
  mount   constant IMU mounting tilt (per run, rotation applied to gyro and accel)
  joints  encoder quantisation (step = 2 pi / 2**bits), white noise, constant zero error per joint (per run)
  rates   white noise on joint velocities
  latency whole samples delayed by 0, 1 or 2 ticks (1 ms)
  missing single samples lost with probability p; the last value is held
"""
import math

import numpy as np

deg = math.pi / 180.0       # degrees to radians
SALT = 0x5E45_0001          # stream of the sensor model; differs from every other stream of the code base
FS = 1000.0                 # control ticks per second (dt 0.001)

# Values per profile. Sources (checked 2026-12-23, web, see the notes in the commit message):
#   BMI088 = Bosch BMI088 product page (fetched): gyro noise 0.014 deg/s/sqrt(Hz) typ., accel noise 175 ug/sqrt(Hz) typ.,
#            zero offset +-20 mg typ. over life.
#   ICM-42688-P = TDK DS-000347 (snippet only, NOT fetched): gyro 2.8 mdps/sqrt(Hz), accel 70 ug/sqrt(Hz). Used only for LOW.
#   BMI088-acc-noise-230 = Bosch flyer BST-BMI088-FL000 (snippet only, NOT fetched; conflicts with 175): used only for HIGH.
#   G1 = Unitree G1 page (fetched): dual joint encoders, PMSM motors. No IMU model, encoder resolution, rates or noise published.
#   ASSUMED = no published source; chosen for a realistic spread, to be replaced when a data sheet or a measurement is at hand.
PROFILES = {}


def _set(name, **kw):
    PROFILES[name] = kw


_set('low',
     gyro=dict(density_rad_s_rthz=0.0028*deg, walk_rad_s_rthz=0.5e-6*deg, bias_rad_s=0.10*deg,
               src_density='ICM-42688-P snippet 2.8 mdps/rtHz (unverified); walk ASSUMED; bias ASSUMED'),
     accel=dict(density_m_s2_rthz=70e-6*9.80665, bias_m_s2=5e-3*9.80665,
                src='ICM-42688-P snippet 70 ug/rtHz (unverified); bias ASSUMED'),
     mount=dict(tilt_rad=0.2*deg, src='ASSUMED'),
     joints=dict(bits=18, noise_rad=1e-5, zero_rad=0.002, src='bits, noise, zero error ASSUMED (G1 encoder resolution not published)'),
     rates=dict(noise_rad_s=0.01, src='ASSUMED'),
     latency_ticks=0, missing_p=0.0, src_latency='ASSUMED (no hardware figure published)')
_set('medium',
     gyro=dict(density_rad_s_rthz=0.014*deg, walk_rad_s_rthz=1.0e-6*deg, bias_rad_s=0.30*deg,
               src_density='BMI088 product page 0.014 deg/s/rtHz (fetched); walk and bias ASSUMED'),
     accel=dict(density_m_s2_rthz=175e-6*9.80665, bias_m_s2=20e-3*9.80665,
                src='BMI088 product page 175 ug/rtHz and +-20 mg zero offset (fetched; treated as 1 sigma, ASSUMED interpretation)'),
     mount=dict(tilt_rad=0.5*deg, src='ASSUMED'),
     joints=dict(bits=16, noise_rad=5e-5, zero_rad=0.005, src='bits, noise, zero error ASSUMED'),
     rates=dict(noise_rad_s=0.05, src='ASSUMED'),
     latency_ticks=1, missing_p=0.001, src_latency='ASSUMED (1 ms); missing 0.1 % ASSUMED')
_set('high',
     gyro=dict(density_rad_s_rthz=3.0*0.014*deg, walk_rad_s_rthz=3.0e-6*deg, bias_rad_s=1.0*deg,
               src_density='3 x BMI088 typ. (ASSUMED margin for vibration and temperature)'),
     accel=dict(density_m_s2_rthz=230e-6*9.80665, bias_m_s2=20e-3*9.80665,
                src='Bosch flyer snippet 230 ug/rtHz (unverified, conflicts with 175); bias from BMI088 zero offset'),
     mount=dict(tilt_rad=1.0*deg, src='ASSUMED'),
     joints=dict(bits=14, noise_rad=2e-4, zero_rad=0.01, src='bits, noise, zero error ASSUMED'),
     rates=dict(noise_rad_s=0.2, src='ASSUMED'),
     latency_ticks=2, missing_p=0.01, src_latency='ASSUMED (2 ms); missing 1 % ASSUMED')


class SensorNoise:
    def __init__(self, profile, seed, n_joints=43):
        if profile not in PROFILES:
            raise ValueError('TRIM_SENSOR_NOISE must be one of %s (got %r)' % (sorted(PROFILES), profile))
        self.profile = profile
        self.p = PROFILES[profile]
        self.rng = np.random.default_rng(np.random.SeedSequence([SALT, int(seed)]))
        self.n = int(n_joints)
        p = self.p
        # per-run constants
        self.gyro_bias = self.rng.normal(0.0, p['gyro']['bias_rad_s'], 3)
        self.accel_bias = self.rng.normal(0.0, p['accel']['bias_m_s2'], 3)
        self.zero_err = self.rng.normal(0.0, p['joints']['zero_rad'], self.n)
        tilt = self.rng.normal(0.0, p['mount']['tilt_rad'], 3)          # small-angle rotation vector
        self.R_mount = _small_rot(tilt)
        self.gyro_walk = np.zeros(3)
        self.buf = []                           # exact samples for the latency
        self.last = None                        # last measured output (held on a missing sample)
        self.counts = dict(missing=0, ticks=0)

    def measure(self, t, joints, rates, gyro, accel):
        """Returns (joints, rates, gyro, accel) measured, same shapes as the exact inputs."""
        p = self.p
        self.counts['ticks'] += 1
        self.buf.append((np.asarray(joints, float).copy(), np.asarray(rates, float).copy(),
                         np.asarray(gyro, float).copy(), np.asarray(accel, float).copy()))
        L = int(p['latency_ticks'])
        exact = self.buf[max(0, len(self.buf) - 1 - L)]
        if len(self.buf) > 3:
            self.buf = self.buf[-3:]
        if self.last is not None and self.rng.random() < p['missing_p']:
            self.counts['missing'] += 1
            return tuple(np.copy(v) for v in self.last)
        j, r, g, a = exact
        # encoders: zero error, quantisation, white noise
        step = 2.0 * np.pi / (2 ** int(p['joints']['bits']))
        jm = j + self.zero_err + self.rng.normal(0.0, p['joints']['noise_rad'], self.n)
        jm = np.round(jm / step) * step
        rm = r + self.rng.normal(0.0, p['rates']['noise_rad_s'], self.n)
        # gyro: bias walk, bias, white noise, mounting tilt
        g_sd = p['gyro']['density_rad_s_rthz'] * np.sqrt(FS / 2.0)
        self.gyro_walk = self.gyro_walk + self.rng.normal(0.0, p['gyro']['walk_rad_s_rthz'] * np.sqrt(1.0 / FS), 3)
        gm = self.R_mount @ (g + self.gyro_bias + self.gyro_walk + self.rng.normal(0.0, g_sd, 3))
        a_sd = p['accel']['density_m_s2_rthz'] * np.sqrt(FS / 2.0)
        am = self.R_mount @ (a + self.accel_bias + self.rng.normal(0.0, a_sd, 3))
        out = (jm, rm, gm, am)
        self.last = out
        return tuple(np.copy(v) for v in out)


def policy_inputs(model, t, qpos43, qvel43, gyro, accel):
    """The four arrays that go into the policy Sample: the exact values (copies) when model is None, else the measured ones.
    engine.py calls this at both Sample constructions (the tick sample and the terminal sample)."""
    j = np.array(qpos43, float, copy=True); r = np.array(qvel43, float, copy=True)
    g = np.array(gyro, float, copy=True); a = np.array(accel, float, copy=True)
    if model is None:
        return j, r, g, a
    return model.measure(t, j, r, g, a)


def _small_rot(v):
    """Rotation matrix for a small rotation vector (Rodrigues)."""
    th = float(np.linalg.norm(v))
    if th < 1e-12:
        return np.eye(3)
    k = v / th
    K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3) + np.sin(th) * K + (1 - np.cos(th)) * K @ K


def config_record(profile):
    """The profile as it is written to config.json (the source of every value is kept with it)."""
    if profile not in PROFILES:
        raise ValueError('unknown TRIM_SENSOR_NOISE profile %r; use one of %s' % (profile, sorted(PROFILES)))
    return dict(name=profile, values=PROFILES[profile])
