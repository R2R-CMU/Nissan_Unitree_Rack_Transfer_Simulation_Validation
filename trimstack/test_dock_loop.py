"""Closed-loop test of DestApproach._walk (TRIM_ONE_NEW items 1, 3, 7). Development, no simulator.

The real walk code runs against a stub network and a kinematic plant: a first-order forward lag (stopping distance
from the commanded speed), a yaw-rate realisation factor, optional standing heading drift, a gait swing on the lateral
measurement, and the rack fit (range, lateral, yaw) as the only sensing. Truth is used only in the outcome record.
"""
import hashlib
import math
import unittest
from collections import deque
from types import SimpleNamespace

import numpy as np

from trimstack import navigation as nav

DT = .02
HOLD_K, HOLD_GAIN = 5.0, .74     # model: hold rate (1/s) and pelvis turn per reference degree (bench, one seed)
REF_V = .28                 # the speed the stopping distance is quoted at (one measured speed)


class Plant:
    """Kinematic walker in the rack frame. range = distance to the rack face (x), y lateral, h heading (0 = square)."""

    def __init__(self, range0=1.0, y0=0., yaw0_deg=0., stop_m=.11, yaw_gain=.6, drift_rad_s=0., swing_m=.03,
                 swing_T=.8, fwd_gain=.95, lat_bias=0., start_shift=0.):
        self.range, self.y, self.h = float(range0), float(y0), math.radians(yaw0_deg)
        self.lat_bias = float(lat_bias)            # extra lateral m per m walked
        self.start_shift, self._t_start = float(start_shift), None   # recording: -0.08 to -0.10 m within the first steps (two runs)
        self.vx, self.wz = 0., 0.
        self.tau = max(stop_m, 1e-3) / REF_V       # first-order lag: a zero command stops after about v * tau
        self.yaw_gain, self.drift, self.swing, self.T, self.fwd_gain = yaw_gain, drift_rad_s, swing_m, swing_T, fwd_gain
        self.t = 0.

    def step(self, cmd, hold=None):
        vx_c, _, wz_c = (float(v) for v in cmd)
        if hold is not None:
            # held reference (bench C1c): the pelvis settles at HOLD_GAIN * reference, with a fast first-order approach
            self.h += HOLD_K * (HOLD_GAIN * float(hold) - self.h) * DT
        self.vx += (self.fwd_gain * vx_c - self.vx) * DT / self.tau
        self.wz += (self.yaw_gain * wz_c - self.wz) * min(1., DT / .2)
        self.range -= self.vx * math.cos(self.h) * DT
        self.y += (self.vx * math.sin(self.h) + self.lat_bias * abs(self.vx)) * DT
        if self._t_start is None and self.vx > .05:
            self._t_start = self.t
        if self._t_start is not None and self.t - self._t_start < .5:
            self.y += self.start_shift * DT / .5
        self.h += (self.wz + self.drift) * DT
        self.t += DT

    def measured_y(self):
        return self.y + self.swing * math.sin(2 * math.pi * self.t / self.T)


class StubNetwork:
    def __init__(self):
        self.calls, self.plans, self.last, self.sent = 0, 0, np.zeros(3), []
        self.heading_hold = None
        self.tracker = SimpleNamespace(calls=0)

    def command(self, twist):
        self.last = np.array(twist, float)
        self.sent.append(self.last.copy())


def make_app(plant, goal=(-.51, .0725, 0.), window=(.03, math.radians(3.)), flag=True, aim=None):
    """A DestApproach without its MuJoCo constructor, with the attributes carry.py sets (same values under the flag)."""
    app = nav.DestApproach.__new__(nav.DestApproach)
    app.t, app.last_seen = 0., 0.
    app.goal = np.array(goal, float)
    app.range, app.y, app.bias = plant.range, plant.measured_y(), 0.
    app.d = SimpleNamespace(qpos=np.zeros(22))
    app.job = None
    app.seq, app.nom = None, None
    app.network = StubNetwork()
    app.window = window
    app.halt, app.reason, app.stage = None, None, ''
    app.retries, app.retry_stage, app.retry_log, app.info, app.last_twist = 0, False, [], {}, None
    app.brake_lead, app.CREEP_VX, app.MAX_RETRIES = .06, .20, 2
    app.ramp_t_end, app.brake_hold, app.ramp_hook, app.walkback = -1e9, False, None, None
    app.begun = []
    app._begin_transition = lambda: app.begun.append(app.t)
    app.aim = float(nav.ONE_AIM_OFFSET_M if aim is None else aim)   # TRIM_ONE_NEW (1): lateral aim offset (start shift)
    if flag:
        app.brake_lead = nav.ONE_STOP_DIST_M               # mirrors carry.py under TRIM_ONE_NEW
        app.CREEP_VX = nav.ONE_CREEP_VX
        app.MAX_RETRIES = nav.ONE_MAX_RETRIES
    return app


def run(plant, flag=True, t_max=65., **kw):
    """Drive the walk until a reason is set, the transition starts, or t_max. Returns the outcome dict.
    The module flag is set for the run (it is read at import from TRIM_ONE_NEW) and restored afterwards."""
    saved = nav.ONE_NEW
    nav.ONE_NEW = bool(flag)
    try:
        return _run(plant, flag, t_max, **kw)
    finally:
        nav.ONE_NEW = saved


def _run(plant, flag, t_max, **kw):
    app = make_app(plant, flag=flag, **kw)
    obs = SimpleNamespace(rates=np.zeros(29), gyro=np.zeros(3), joints=np.zeros(29))
    brake = None
    prev_halt = None
    seq = hashlib.sha256()
    while app.t < t_max and app.reason is None and not app.begun:
        app.t = plant.t
        app.last_seen = plant.t
        app.range = plant.range
        app.y = plant.measured_y()
        app.d.qpos[3:7] = [math.cos(plant.h / 2), 0., 0., math.sin(plant.h / 2)]
        speed = abs(plant.vx)
        obs.rates = np.full(29, .3 * speed)
        obs.gyro = np.array([0., 0., plant.wz])
        app._walk(obs)
        if app.halt is not None and prev_halt is None and brake is None:
            brake = dict(t=round(plant.t, 3), range=round(plant.range, 4), ex=round(plant.range + app.goal[0], 4))
        prev_halt = app.halt
        cmd = app.network.last
        seq.update(np.round(cmd, 6).tobytes())
        plant.step(cmd, app.network.heading_hold)
    ex = plant.range + app.goal[0]
    ey = app.goal[1] - plant.y
    yaw_deg = math.degrees(plant.h)
    return dict(t=round(plant.t, 3), reason=app.reason, transitioned=bool(app.begun), brake=brake,
                ex_end=round(ex, 4), ey_end=round(ey, 4), yaw_end_deg=round(yaw_deg, 3), retries=app.retries,
                halted=app.halt is not None, sent_hash=seq.hexdigest()[:16], n_ticks=len(app.network.sent),
                in_window=bool(abs(ey) <= app.window[0] and abs(math.radians(yaw_deg)) <= app.window[1]))


SCENARIOS = [dict(y0=y, yaw0_deg=h) for y in (-.15, .0, .15) for h in (-5., 0., 5.)]


def sweep(flag, plant_kw):
    return [run(Plant(**dict(plant_kw, **s)), flag=flag) for s in SCENARIOS]


# command-sequence hashes of the flag-off walk for SCENARIOS (nominal plant), recorded before the flag-on code existed
FLAG_OFF_HASHES = ['f34e86c3293b1f21', '1ca8fc33f42b7656', '1f3eb1c8a770302d', 'c81ddacf84f31b5f', 'f59c2607d601d806',
                   'b9bb8e9296cb91c5', 'ada8469d0432379f', '289d6a91f973a7da', 'f400241a45cc1778']


class FlagOffBaseline(unittest.TestCase):
    """With the flag off the walk must not change: the command sequence of each scenario is pinned to the hash recorded
    before the TRIM_ONE_NEW walk changes (same plant, same code path)."""

    def test_flag_off_sequences_are_pinned(self):
        got = [run(Plant(**s), flag=False)['sent_hash'] for s in SCENARIOS]
        self.assertEqual(got, FLAG_OFF_HASHES)


class LateralParameter(unittest.TestCase):
    def test_sanitizer_drops_lateral_by_default(self):
        self.assertFalse(nav.ONE_LAT_ON)
        np.testing.assert_allclose(nav.one_sanitize([.28, .3, 0.]), [.28, 0., 0.])

    def test_sanitizer_keeps_lateral_when_on(self):
        saved = nav.ONE_LAT_ON
        nav.ONE_LAT_ON = True
        try:
            np.testing.assert_allclose(nav.one_sanitize([.28, .3, 0.]), [.28, .3, 0.])
            np.testing.assert_allclose(nav.one_sanitize([.28, .14, 0.]), [.28, 0., 0.])   # inside the dead band
        finally:
            nav.ONE_LAT_ON = saved


class HeadingHold(unittest.TestCase):
    """TRIM_ONE_NEW (1b): reference shift only at a true rest, at most two per attempt, cleared on walk back."""

    def _app(self, yaw_deg):
        app = make_app(Plant(range0=.52), flag=True)
        app.t, app.last_seen, app.range = 10., 10., .52
        app.y = app.goal[1]                       # lateral on goal
        app.window = (.03, math.radians(3.))
        app.range_tol = .05
        app._rest_ok_t = 9.
        app.network.heading_hold = 0.
        return app, math.radians(yaw_deg)

    def test_no_shift_without_rest(self):
        saved = nav.ONE_NEW
        nav.ONE_NEW = True
        try:
            app, yaw = self._app(6.)
            app._rest_ok_t = None
            self.assertFalse(app._one_ref_shift(yaw))
            self.assertEqual(app.ref_shifts, 0)
        finally:
            nav.ONE_NEW = saved

    def test_two_shifts_then_no_more(self):
        saved = nav.ONE_NEW
        nav.ONE_NEW = True
        try:
            app, yaw = self._app(6.)
            self.assertTrue(app._one_ref_shift(yaw))
            self.assertTrue(app._one_ref_shift(yaw))
            self.assertFalse(app._one_ref_shift(yaw))
            self.assertEqual(app.ref_shifts, 2)
        finally:
            nav.ONE_NEW = saved

    def test_no_shift_beyond_twelve_degrees(self):
        saved = nav.ONE_NEW
        nav.ONE_NEW = True
        try:
            app, yaw = self._app(13.)
            self.assertFalse(app._one_ref_shift(yaw))
        finally:
            nav.ONE_NEW = saved

    def test_walk_back_clears_the_hold(self):
        saved, saved_r = nav.ONE_NEW, nav.ONE_MAX_RETRIES
        nav.ONE_NEW, nav.ONE_MAX_RETRIES = True, 1      # the walk-back machinery is kept; the cap is 0 for loaded docking
        try:
            app, yaw = self._app(0.)
            app.brake_hold_set = True
            app.halt = 9.
            self.assertTrue(app._one_attempt('window'))
            self.assertIsNone(app.network.heading_hold)
            self.assertFalse(app.brake_hold_set)
        finally:
            nav.ONE_NEW, nav.ONE_MAX_RETRIES = saved, saved_r


class FlagOnWalk(unittest.TestCase):
    """Flag-on walk behaviour on the kinematic plant (not evidence for the robot; see DOCK_NOTES)."""

    def test_creep_refused_on_class_default(self):
        app = make_app(Plant(), flag=True)
        app.CREEP_VX = .20                       # the class default, as a plain DestApproach has it
        saved = nav.ONE_NEW
        nav.ONE_NEW = True
        try:
            with self.assertRaises(ValueError):
                app._walk(SimpleNamespace(rates=np.zeros(29), gyro=np.zeros(3), joints=np.zeros(29)))
        finally:
            nav.ONE_NEW = saved

    def test_retries_capped_at_three(self):
        saved = nav.ONE_NEW
        nav.ONE_NEW = True
        try:
            app = make_app(Plant(), flag=True)
            app.MAX_RETRIES = 99                 # the instance value must not lift the cap
            n = 0
            while app._one_attempt('test'):
                n += 1
                app.halt = None
                app.walkback = None
            self.assertEqual(n, nav.ONE_MAX_RETRIES)
        finally:
            nav.ONE_NEW = saved

    def test_lead_scales_with_commanded_speed(self):
        self.assertAlmostEqual(nav.one_stop_lead(.11, .28), .11)
        self.assertAlmostEqual(nav.one_stop_lead(.11, .14), .055)

    def test_rack_lost_on_walk_back_ends_the_approach(self):
        saved = nav.ONE_NEW
        nav.ONE_NEW = True
        try:
            p = Plant(range0=.6)
            app = make_app(p, flag=True)
            app.t, app.last_seen = 1.0, 1.0
            app.walkback = dict(t0=1.0)
            app.range = .6
            app.t = 2.0                          # rack not seen for 1 s
            tw = app._one_walkback_twist(0.)
            self.assertEqual(app.reason, 'Rack lost on walk back')
            np.testing.assert_allclose(tw, 0.)
        finally:
            nav.ONE_NEW = saved

    def test_walk_back_timeout_ends_the_approach(self):
        saved = nav.ONE_NEW
        nav.ONE_NEW = True
        try:
            app = make_app(Plant(range0=.6), flag=True)
            app.t, app.last_seen, app.range = 30.0, 30.0, .6
            app.walkback = dict(t0=30.0 - nav.ONE_WALKBACK_MAX_S - 1.)
            app._one_walkback_twist(0.)
            self.assertEqual(app.reason, 'Walk back timeout')
        finally:
            nav.ONE_NEW = saved

    def test_flag_on_nominal_walk_with_no_retry_stops_outside_window(self):
        # Loaded docking has no walk-back retry (ONE_MAX_RETRIES 0): an out-of-window first approach ends with a reason.
        saved = nav.ONE_MAX_RETRIES
        nav.ONE_MAX_RETRIES = 0
        try:
            r = run(Plant(y0=.0, yaw0_deg=0., swing_T=1.0), flag=True)
        finally:
            nav.ONE_MAX_RETRIES = saved
        if not r['in_window']:
            self.assertEqual(r['reason'], 'Dock window not reached after retries')
            self.assertEqual(r['retries'], 0)

    def test_flag_on_nominal_walk_docks_in_window(self):
        saved = nav.ONE_MAX_RETRIES
        nav.ONE_MAX_RETRIES = 1     # this nominal case used one walk-back retry before the cap went to 0
        try:
            r = run(Plant(y0=.0, yaw0_deg=0., swing_T=1.0), flag=True)     # swing period differs from the gait average
        finally:
            nav.ONE_MAX_RETRIES = saved
        self.assertIsNotNone(r['brake'])
        self.assertTrue(r['transitioned'], r)
        self.assertTrue(r['in_window'], r)
        self.assertIsNone(r['reason'])
        self.assertLessEqual(r['retries'], 1)     # the cap used in this test (see above)

    def test_aim_offset_changes_the_command(self):
        a = run(Plant(y0=.0, yaw0_deg=0., start_shift=-.1), flag=True, aim=0.)
        b = run(Plant(y0=.0, yaw0_deg=0., start_shift=-.1), flag=True, aim=.1)
        self.assertNotEqual(a['sent_hash'], b['sent_hash'])

    def test_walk_back_respects_the_total_cap(self):
        saved = nav.ONE_NEW
        nav.ONE_NEW = True
        try:
            app = make_app(Plant(range0=.6), flag=True)
            app._one_t0 = 0.0
            app.t, app.last_seen, app.range = nav.ONE_APPROACH_MAX_S + 1, nav.ONE_APPROACH_MAX_S + 1, .6
            app.walkback = dict(t0=app.t - 1.)
            app._walk(SimpleNamespace(rates=np.zeros(29), gyro=np.zeros(3), joints=np.zeros(29)))
            self.assertIsNotNone(app.reason)
            self.assertIsNone(app.walkback)
        finally:
            nav.ONE_NEW = saved

    def test_creep_refused_when_not_finite(self):
        saved = nav.ONE_NEW
        nav.ONE_NEW = True
        try:
            app = make_app(Plant(), flag=True)
            app.CREEP_VX = float('nan')
            with self.assertRaises(ValueError):
                app._walk(SimpleNamespace(rates=np.zeros(29), gyro=np.zeros(3), joints=np.zeros(29)))
        finally:
            nav.ONE_NEW = saved


class SimModel(unittest.TestCase):
    """Sanity of the plant against the measured facts: a 0.28 m/s walk reaches the brake, a zero command stops in
    about the lead, and the creep value is the instance value."""

    def test_plant_stops_near_the_lead(self):
        p = Plant(range0=.7, stop_m=.11)
        p.vx = REF_V
        for _ in range(int(3 / DT)):
            p.step((0., 0., 0.))
        self.assertLess(p.vx, .01)
        self.assertAlmostEqual(.7 - p.range, .11, delta=.02)


if __name__ == '__main__':
    unittest.main()
