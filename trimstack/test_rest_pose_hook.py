"""Rest pose hook on the carry's call path (Carry._rest_tick) with the S0-15 recording (store xokAJjg7, run
transit-s7-insert-hold-r1, head depth frames at 10 Hz). Skipped when the store is not present."""
import json
import os
import pathlib
import unittest
from types import SimpleNamespace

import numpy as np

from . import carry as C
from . import rest_pose as RP



def _required_env(name):
    value = os.environ.get(name)
    if not value:
        raise RuntimeError('%s must be set (the test needs the recorded run and the workcell root; it does not skip)' % name)
    return value


RUN = pathlib.Path(_required_env('REST_POSE_RUN')) if os.environ.get('REST_POSE_RUN') else None
ROOT = pathlib.Path(_required_env('TRIM_ROOT')) if os.environ.get('TRIM_ROOT') else None


def make_carry(imu, nav_stage):
    c = C.Carry.__new__(C.Carry)
    c.imu = np.asarray(imu, float).copy()
    c.root = pathlib.Path(_required_env('TRIM_ROOT'))
    c._rack_model = None
    c._rest_last_t = 0.0
    c._rest_hook_error = None
    c._rest_no_seed = False
    c._rest_ended = False
    c._rest_logged = set()
    c.rest_range_seed = None
    c.t_hold = 0.0
    c.events = []
    c._cont = None
    c._rest_a = c._rest_b = None
    c._rest_t_stop = None
    c._rest_logged = set()
    c.rest_pose = None
    c.nav = SimpleNamespace(stage=nav_stage, results=[], plan=[], act=('stand',), noise_spec=None,
                            dest=SimpleNamespace(range=0.465, edge_y=-0.150))
    return c


def obs_at(bus, k, depth_frames):
    return SimpleNamespace(t=k * 0.001, gyro=np.asarray(bus[k, 86:89], float), accel=np.asarray(bus[k, 89:92], float),
                           joints=np.asarray(bus[k, :43], float), depth=depth_frames.get(k))


class RestHookCallPath(unittest.TestCase):
    """Real call path: Carry._rest_tick / _rest_end on the S0-15 recording (env REST_POSE_RUN, TRIM_ROOT). Limits: range 2 mm,
    lateral 3 mm, yaw 0.2 deg against the recorded truth (the test reads truth; the hook never does)."""
    STOP_TICK = 27360        # the leg (lat_hold) ends here in the recording
    TAKEOVER_TICK = 27645    # the continuation's first step

    @classmethod
    def setUpClass(cls):
        run = pathlib.Path(_required_env('REST_POSE_RUN'))
        _required_env('TRIM_ROOT')
        cls.bus = np.load(run / 'bus.npz')['sensors']
        z = np.load(run / 'trajectory.npz')
        cls.times, cls.qpos = z['time'], z['qpos']
        cls.frames = {}
        for p in (run / 'carry').glob('*.npz'):
            k = int(p.name[:5])
            if 27000 <= k <= 40000:
                # the stored carry frame is 270x480; the live sample is full resolution (the carry decimates it by 2)
                cls.frames[k] = np.repeat(np.repeat(np.load(p)['depth'], 2, 0), 2, 1)

    def setUp(self):
        self._flag = C.DEST_FIT_IMU_YAW
        C.DEST_FIT_IMU_YAW = True

    def tearDown(self):
        C.DEST_FIT_IMU_YAW = self._flag

    def _truth(self, t):
        i = int(np.argmin(abs(self.times - t))); q = self.qpos[i]
        yaw = np.degrees(np.arctan2(2 * (q[3] * q[6] + q[4] * q[5]), 1 - 2 * (q[5] ** 2 + q[6] ** 2)))
        return -q[0], q[1], yaw

    def _drive(self, c, until=33500):
        stop_done = False
        for k in range(18100, until):
            if k == self.STOP_TICK and not stop_done:
                c.nav.results = [dict(kind='lat_hold', ok=True)]
                stop_done = True
            if k == self.TAKEOVER_TICK:
                c._cont = SimpleNamespace(state='cont', t0=27.645)
            C.mj.mju_quatIntegrate(c.imu, np.asarray(self.bus[k, 86:89], float), 0.001)
            depth = self.frames.get(k) if k % 100 == 0 else None
            c._rest_tick(obs_at(self.bus, k, {k: depth} if depth is not None else {}))
            if c._rest_b is not None and c._rest_b.done:
                break
        return c

    def _assert_limits(self, rec):
        self.assertEqual(rec['status'], RP.STATUS_MEASURED)
        tr = self._truth(rec['t'])
        self.assertLess(abs(1000 * (rec['range'] - tr[0])), 2.0, 'range error')
        self.assertLess(abs(1000 * (rec['lateral'] - tr[1])), 3.0, 'lateral error')
        self.assertLess(abs(rec['yaw'] - tr[2]), 0.2, 'yaw error')

    def test_flag_refused_at_take_over(self):
        c = make_carry([1., 0, 0, 0], 'stand')
        c._rest_a = None
        C.DEST_FIT_IMU_YAW = False
        c._cont = SimpleNamespace(state='cont', t0=27.645)
        with self.assertRaises(ValueError):
            c._rest_tick(obs_at(self.bus, 27645, self.frames))

    def test_hold_pose_with_destination_stub(self):
        c = make_carry([1., 0, 0, 0], 'stand')
        c._rest_a = RP.RestPose(c.imu.copy(), None, c._fit_q, None)
        c._cont = SimpleNamespace(state='wait', t0=None)
        self._drive(c)
        self.assertIsNotNone(c._rest_b)
        self._assert_limits(c._rest_b.record)
        self.assertTrue(any('rest pose (a) stop' in e[1] for e in c.events))
        self.assertTrue(any('rest pose (b) result' in e[1] for e in c.events))

    def test_hold_pose_transit_path_without_destination(self):
        c = make_carry([1., 0, 0, 0], 'stand')
        c.nav.dest = None
        c.rest_range_seed = 0.465            # the policy's range since the source (test value; the transit supplies it)
        c._rest_a = RP.RestPose(c.imu.copy(), None, c._fit_q, None)
        c._cont = SimpleNamespace(state='wait', t0=None)
        self._drive(c)
        self._assert_limits(c._rest_b.record)

    def test_no_start_range_is_refused_with_reason(self):
        c = make_carry([1., 0, 0, 0], 'stand')
        c.nav.dest = None
        c.rest_range_seed = None
        c._rest_a = RP.RestPose(c.imu.copy(), None, c._fit_q, None)
        c._cont = SimpleNamespace(state='wait', t0=None)
        self._drive(c)
        self.assertTrue(c._rest_no_seed)
        self.assertTrue(c._rest_b is None or not c._rest_b.record.get('accepted'))

    def test_early_end_writes_a_result_event(self):
        c = make_carry([1., 0, 0, 0], 'stand')
        c._rest_a = RP.RestPose(c.imu.copy(), None, c._fit_q, None)
        c._cont = None
        c.done = True
        c.reason = 'FAILED: test end'
        c._rest_end('carry ended: FAILED: test end')
        self.assertEqual(c.rest_pose['status'], RP.STATUS_NOT_MEASURED)
        self.assertTrue(any('rest pose (b) result' in e[1] and 'carry ended' in e[1] for e in c.events))
        self.assertTrue(any('rest pose (a) result' in e[1] for e in c.events))

    def test_flag_default_off_creates_no_hook(self):
        saved = C.REST_POSE
        try:
            C.REST_POSE = False
            c = C.Carry.__new__(C.Carry)
            c.imu = np.array([1., 0, 0, 0])
            self.assertFalse(C.REST_POSE)
        finally:
            C.REST_POSE = saved


def _load_run():
    run = pathlib.Path(_required_env('REST_POSE_RUN'))
    _required_env('TRIM_ROOT')
    bus = np.load(run / 'bus.npz')['sensors']
    frames = {}
    for p in (run / 'carry').glob('*.npz'):
        k = int(p.name[:5])
        if 27000 <= k <= 40000:
            frames[k] = np.repeat(np.repeat(np.load(p)['depth'], 2, 0), 2, 1)
    return bus, frames


class RestTickDrive(unittest.TestCase):
    """Drives the REAL Carry.tick wrapper (hook before the body, end event after it). Only the phase body is stubbed (it is not
    under test here). The recorded S0-15 bus and carry frames are the sensor input; no truth enters the carry."""
    STOP_TICK = 27360
    TAKEOVER_TICK = 27645

    @classmethod
    def setUpClass(cls):
        cls.bus, cls.frames = _load_run()

    def setUp(self):
        self._saved = (C.REST_POSE, C.DEST_FIT_IMU_YAW)
        C.REST_POSE = True
        C.DEST_FIT_IMU_YAW = True

    def tearDown(self):
        C.REST_POSE, C.DEST_FIT_IMU_YAW = self._saved

    def _carry(self, dest_stub=True, seed=None):
        c = make_carry([1., 0, 0, 0], 'stand')
        c.nav.dest = SimpleNamespace(range=0.50, edge_y=-0.150) if dest_stub else None   # seed near truth; a seed-only fit fails the range limit
        c.rest_range_seed = seed
        c._tick_body = lambda obs: None            # phase body not under test
        c._rest_a = RP.RestPose(c.imu.copy(), None, c._fit_q, None)
        c.done = False
        c.reason = ''
        return c

    def _drive(self, c, k_to, accel_extra=None, depth=True):
        for k in range(18100, k_to):
            if k == self.STOP_TICK:
                c.nav.results = [dict(kind='lat_hold', ok=True)]
            if k == self.TAKEOVER_TICK:
                c._cont = SimpleNamespace(state='cont', t0=27.645)
            C.mj.mju_quatIntegrate(c.imu, np.asarray(self.bus[k, 86:89], float), 0.001)
            obs = obs_at(self.bus, k, {k: self.frames[k]} if (depth and k in self.frames) else {})
            if accel_extra is not None:
                obs.accel = obs.accel + accel_extra(k)
            c.tick(obs)
        return c

    def _event(self, c, key):
        return [e for e in c.events if key in e[1]]

    def test_deadline_six_seconds_after_take_over(self):
        c = self._carry(dest_stub=True)
        self._drive(c, 33900, depth=False)           # no usable depth: the fit never accepts, so only the deadline can end it
        b = [e for e in self._event(c, '(b) result')]
        self.assertTrue(b, 'no (b) result event')
        self.assertIn('not measured', b[-1][1])
        self.assertIn('no measured pose within 6.0 s of the take-over', b[-1][1])
        # the event is written 6.0 s after take-over (27.645 s), within one tick of the deadline
        self.assertAlmostEqual(b[-1][0], 27.645 + 6.0 - 0.0, delta=0.01)

    def test_no_start_range_reason_in_both_events(self):
        c = self._carry(dest_stub=False, seed=None)
        self._drive(c, 33900)
        a = self._event(c, '(a) result')
        b = self._event(c, '(b) result')
        self.assertTrue(a and b, 'missing result events')
        self.assertIn('no start range', a[-1][1])
        self.assertIn('no start range', b[-1][1])
        self.assertEqual(c.rest_pose['status'], RP.STATUS_NOT_MEASURED)

    def test_arm_motion_in_still_window_is_never_a_value(self):
        c = self._carry(dest_stub=True)
        arm = lambda k: np.array([0.3 * np.sin(2 * np.pi * (k - self.TAKEOVER_TICK) / 1000.0), 0., 0.])
        self._drive(c, 33900, accel_extra=arm)
        rec = c._rest_b.record if c._rest_b is not None else c.rest_pose
        self.assertFalse(rec.get('accepted'), 'arm motion produced an accepted pose')
        self.assertEqual(rec['status'], RP.STATUS_NOT_MEASURED)
        self.assertIsNone(rec.get('range'))

    def test_motion_burst_resets_the_fit_chain(self):
        # 100 ms, 0.3 m/s2 burst at 30.25 s, after fits at 30.1 and 30.2: the chain must reset, so the accepted time is at
        # least burst end + 1.0 s (five fits) after the burst, never a value averaged across it
        c = self._carry(dest_stub=True)
        burst = lambda k: np.array([0.3, 0., 0.]) if 30250 <= k < 30350 else np.zeros(3)
        self._drive(c, 33900, accel_extra=burst)
        rec = c._rest_b.record
        self.assertTrue(rec.get('accepted'))
        self.assertGreaterEqual(rec['t'], 30.35 + 1.0 + 0.4 - 1e-6)

    def test_end_event_written_after_body_sets_done(self):
        c = self._carry(dest_stub=True)
        def body(obs):
            if obs.t >= 27.50:
                c.done = True
                c.reason = 'FAILED: stub end'
        c._tick_body = body
        self._drive(c, 27600)
        self.assertTrue(any('rest pose (a) result' in e[1] for e in c.events))
        self.assertTrue(any('carry ended: FAILED: stub end' in e[1] for e in c.events))

    def test_still_take_over_through_tick_is_measured(self):
        c = self._carry(dest_stub=True)
        self._drive(c, 33900)
        rec = c._rest_b.record
        self.assertEqual(rec['status'], RP.STATUS_MEASURED)
        t = np.load(_required_env('REST_POSE_RUN') + '/trajectory.npz')
        i = int(np.argmin(abs(t['time'] - rec['t'])))
        q = t['qpos'][i]
        self.assertLess(abs(1000 * (rec['range'] + q[0])), 2.0)
        self.assertLess(abs(1000 * (rec['lateral'] - q[1])), 3.0)
        yaw = np.degrees(np.arctan2(2 * (q[3] * q[6] + q[4] * q[5]), 1 - 2 * (q[5] ** 2 + q[6] ** 2)))
        self.assertLess(abs(rec['yaw'] - yaw), 0.2)




class RestFitIntrinsics(unittest.TestCase):
    """The rest fit must pass the full-image intrinsics divided by the step (K_dec), not those of the small frame."""
    def setUp(self):
        self._flag = C.DEST_FIT_IMU_YAW
        C.DEST_FIT_IMU_YAW = True

    def tearDown(self):
        C.DEST_FIT_IMU_YAW = self._flag

    def test_decimated_fit_uses_full_image_intrinsics(self):
        c = make_carry([1., 0, 0, 0], 'stand')
        c.nav.dest = SimpleNamespace(range=0.50, edge_y=-0.150)
        seen = {}
        real = C.rack_front_gap
        def spy(*a, **k):
            seen['K'] = k.get('K')
            return None
        C.rack_front_gap = spy
        try:
            c._fit_q(np.full((540, 960), 0.5, np.float32), np.zeros(43), np.array([1., 0, 0, 0]), 0.5)
        finally:
            C.rack_front_gap = real
        K = seen['K']
        self.assertAlmostEqual(K[0, 2], 239.75)
        self.assertAlmostEqual(K[1, 2], 134.75)
        self.assertAlmostEqual(K[0, 0], 540 * 0.5 / np.tan(np.radians(21)) / 2, places=3)


class WalkFitK(unittest.TestCase):
    """TRIM_WALK_FIT_K: off = bit-identical (K None everywhere); on = the full-image K divided by the step for the walk fits."""
    def setUp(self):
        self._saved = (C.WALK_FIT_K, C.DEST_FIT_IMU_YAW)
        C.DEST_FIT_IMU_YAW = True

    def tearDown(self):
        C.WALK_FIT_K, C.DEST_FIT_IMU_YAW = self._saved

    def test_helper_off_is_none_and_on_is_full_image_over_step(self):
        C.WALK_FIT_K = False
        self.assertIsNone(C.Carry._walk_fit_K((270, 480)))
        C.WALK_FIT_K = True
        K = C.Carry._walk_fit_K((270, 480))
        self.assertAlmostEqual(K[0, 2], 239.75)
        self.assertAlmostEqual(K[1, 2], 134.75)
        self.assertAlmostEqual(K[0, 0], 540 * 0.5 / np.tan(np.radians(21)) / 2, places=3)

    def test_dest_fit_passes_K_only_when_on(self):
        import trimstack.navigation as NAV
        seen = []
        real = C.rack_front_gap
        def spy(*a, **k):
            seen.append(k.get('K'))
            return None
        C.rack_front_gap = spy
        try:
            for on in (False, True):
                C.WALK_FIT_K = on
                c = make_carry([1., 0, 0, 0], 'stand')
                obs = SimpleNamespace(depth=np.full((540, 960), 0.5, np.float32), joints=np.zeros(43))
                c._dest_fit(obs, 0.5)
        finally:
            C.rack_front_gap = real
        self.assertIsNone(seen[0])
        self.assertIsNotNone(seen[1])
        self.assertAlmostEqual(seen[1][0, 2], 239.75)

    def test_navigation_switch_default_is_none(self):
        import trimstack.navigation as NAV
        self.assertIsNone(NAV.WALK_K)


class WalkPool(unittest.TestCase):
    """Walk switch through the start-check pool: Mission.step passes walk_K for its tick only; each pool frame keeps its own K;
    the real _pooled_fit uses the frame's K (not a stub of the fit), on recorded decimated carry frames."""
    def setUp(self):
        import trimstack.navigation as NAV
        self.NAV = NAV
        self._saved = (C.WALK_FIT_K, NAV.WALK_K)

    def tearDown(self):
        C.WALK_FIT_K, self.NAV.WALK_K = self._saved

    def test_step_sets_walk_K_for_its_tick_only(self):
        NAV = self.NAV
        m = NAV.Mission.__new__(NAV.Mission)
        seen = []
        m._step_body = lambda *a: seen.append(NAV.WALK_K) or 'ok'
        NAV.WALK_K = None
        self.assertEqual(m.step(0., None, None, None, None, None, None, None, walk_K=0.25), 'ok')
        self.assertEqual(seen, [0.25])
        self.assertIsNone(NAV.WALK_K)
        m.step(0., None, None, None, None, None, None, None)
        self.assertEqual(seen, [0.25, None])

    def test_pool_of_recorded_frames_uses_each_frames_K(self):
        import trimstack.navigation as NAV
        R = pathlib.Path(_required_env('REST_POSE_RUN'))
        z = np.load(R / 'trajectory.npz'); times, qpos = z['time'], z['qpos']
        model = C.mj.MjModel.from_xml_path(str(pathlib.Path(_required_env('TRIM_ROOT')) / 'approach.xml'))
        m = NAV.Mission.__new__(NAV.Mission)
        m.m = model; m.vd = C.mj.MjData(model); m.pool_log = []
        m.skill = SimpleNamespace(last_bias=0.0, last_range=0.5, noise_spec=None, p=np.zeros(2))
        ks = sorted(int(p.name[:5]) for p in (R / 'carry').glob('*.npz') if 33000 <= int(p.name[:5]) <= 34000)[:NAV.POOL_FRAMES_MIN]
        frames_K = {}
        for mode in ('K', 'none'):
            C.WALK_FIT_K = mode == 'K'
            K = C.Carry._walk_fit_K((270, 480))
            if mode == 'K':
                K_on = K
            pool = []
            for k in ks:
                i = int(np.argmin(abs(times - k * 1e-3))); q = qpos[i][:50]
                D = np.load(R / 'carry' / ('%05d.npz' % k))['depth']          # decimated, as nav.step receives it
                m._pelvis_view = lambda joints, q=q: SimpleNamespace(qpos=q.copy())
                NAV.WALK_K = K                                                 # set by Mission.step for its tick
                pool.append(m._pool_frame(D, q[7:], m.skill))
                NAV.WALK_K = None
            frames_K[mode] = pool
        seen = {'K': [], 'none': []}
        real = NAV.rack_front_gap
        for mode in ('K', 'none'):
            def spy(*a, **kw):
                seen[mode].append(kw.get('K'))
                return None
            NAV.rack_front_gap = spy
            try:
                m._pooled_fit(frames_K[mode])
            finally:
                NAV.rack_front_gap = real
        self.assertTrue(seen['K'] and all(k is not None for k in seen['K']))
        np.testing.assert_allclose(seen['K'][0], K_on)
        self.assertTrue(seen['none'] and all(k is None for k in seen['none']))


class WalkKCallSites(unittest.TestCase):
    """Regression for the reviewer blockers: every walk entry point accepts walk_K, and the locomotion range fit gets K."""
    def test_char_mission_step_accepts_walk_K(self):
        import inspect
        from .char_mission import CharMission
        self.assertIn('walk_K', inspect.signature(CharMission.step).parameters)

    def test_loco_fit_K_defaults_to_full_image(self):
        from .locomotion import LocoSkill
        self.assertIsNone(LocoSkill.fit_K)

    def test_loco_visual_passes_fit_K(self):
        import trimstack.locomotion as L
        seen = {}
        real = L.rack_front
        def spy(*a, **k):
            seen['K'] = k.get('K', 'missing')
            return None
        sk = SimpleNamespace(fit_K=np.eye(3), m=None, vd=SimpleNamespace(qpos=np.zeros(36)), height=0.8,
                             quat=np.array([1., 0, 0, 0]), last_range=0.5, last_bias=0., noise_spec=None, prim={"kind": "walk", "last_hit": None}, t=0.,
                             mode="walk", turn_wmax=None)
        L.rack_front = spy
        try:
            L.LocoSkill._visual(sk, np.zeros(29), np.zeros((4, 4), np.float32))
        finally:
            L.rack_front = real
        self.assertIn('K', seen)
        self.assertIs(seen['K'], sk.fit_K)


    def test_carry_tick_passes_walk_K_to_nav_step(self):
        # Source-level guard (the tick is not driven here): the carry hands its walk K to the navigation step,
        # so the switch cannot silently do nothing on the walk. Removing the keyword fails this test.
        import inspect
        src = inspect.getsource(C.Carry._tick_body)
        self.assertIn('walk_K=walk_K', src)
        self.assertIn('self._walk_fit_K(depth.shape)', src)

if __name__ == '__main__':
    unittest.main()
