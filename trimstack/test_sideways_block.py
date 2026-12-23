"""No-physics test of the sideways leg through the REAL MissionSkill.block() (TRIM_SIDEWAYS_HANDOVER family).

The skill is built without its SONIC network: the job and the network are stubs, and no simulator step runs. The
kinematic model (approach.xml, mj_kinematics only) is the real one. Inputs are the recorded sensor stream of
recorded runs in TRIM_TRANSIT_RUNS (seed 9001 and seed 7; joints, rates, gyro, accel from bus.npz at 1 ms, depth from
the carry frames at 100 ms), fed at the 20 ms block clock of the policy. The leg decisions (stop, camera fits, refusals,
correction) are the code under test. Odometry is what block() computes; its start pose is the truth at the window start
(the policy's own start pose is not in the logs; documented in the registration). The executor class (MissionExecutor)
drives Mission.step, so the plan executor and the results dictionary are the real ones; only the torque law and the
destination start are stubbed.

Requires the workcell (TRIM_ROOT or the default path) and the recorded runs; both are read, never written."""
import json, os, unittest
from unittest import mock
import types

import numpy as np
import mujoco as mj

from trimstack import navigation as nav
from trimstack import sideways as sw
from trimstack import carry

# Paths come from the environment (never in the source): TRIM_ROOT (workcell) and TRIM_TRANSIT_RUNS (the folder that holds
# transit-s9001-first-r1 and transit-s7-first-r1). Missing values are an error, not a skip.
WORKCELL = os.environ['TRIM_ROOT']
_RUNS = os.environ['TRIM_TRANSIT_RUNS']
RUN = os.path.join(_RUNS, 'transit-s9001-first-r1')
RUN_S7 = os.path.join(_RUNS, 'transit-s7-first-r1')      # reaches 0.08 m truth: the camera stop is reachable here
T0_MS, T1_MS = 25120, 29740          # the sideways leg (lat_hold) in the recorded run
FLAGS = dict(TRIM_TRANSIT_TEST='1', TRIM_SIDEWAYS_DIST='1', TRIM_SIDEWAYS_HANDOVER='1', TRIM_DEST_ODO='1',
             TRIM_LEG_ODOMETRY='1', TRIM_TRANSIT_SPEEDS='-0.40', TRIM_INSERT_Y='0.02')


class _Net:
    def __init__(self):
        self.commands, self.heading_hold = [], None
    def command(self, twist):
        self.commands.append(np.asarray(twist, float).copy())


def _skill(model, quat0, y0, t0, x0=0.0):
    """x0: the odometry x at the window start (the recorded truth x, as the policy's odometry would have it)."""
    s = nav.MissionSkill.__new__(nav.MissionSkill)
    s.m = model
    s.d = mj.MjData(model)
    s.data = s.d
    s.kin = mj.MjData(model)
    s.vd = mj.MjData(model)
    s.feet = [model.body(n + '_ankle_roll_link').id for n in ('left', 'right')]
    s.soles = np.isin(model.geom_bodyid, s.feet) & (model.geom_type == mj.mjtGeom.mjGEOM_SPHERE)
    s.quat = np.array(quat0, float)
    s.heading = 0.0
    s.yaw_u = 0.0
    s.p = np.array([float(x0), float(y0)])
    s.anchor, s.stance, s.height = None, None, 0.765
    s.t, s.mode, s.prim, s.events = float(t0), 'idle', None, []
    s.network = _Net()
    s.job = types.SimpleNamespace(targetq=np.zeros(43))
    s.last_joints = np.zeros(43)
    s.tilt_time = 0.0
    s.last_range, s.last_bias, s.noise_spec = 0.9, 0.0, None
    s.visible_blocks, s.moving_blocks = 0, 0
    s.result = None
    return s


def _recorded(run, start_ms=25100):
    bus = np.load(run + '/bus.npz')['sensors']
    z = np.load(run + '/trajectory.npz')
    frames = {}
    for ms in range(int(start_ms) // 100 * 100, 31801, 100):     # carry frames to 31.8 s (the one-second-longer executor test needs the stand)
        f = os.path.join(run, 'carry', '%d.npz' % ms)
        if os.path.exists(f):
            frames[ms] = np.load(f)['depth']
    return bus, z['time'], z['qpos'], frames


def _model():
    return mj.MjModel.from_xml_path(WORKCELL + '/approach.xml')


class LegThroughBlock(unittest.TestCase):
    """One run of the leg through block() with the launch flags. Shared by the cases below."""

    run_dir = RUN

    @classmethod
    def setUpClass(cls):
        cls.bus, cls.tt, cls.q, cls.frames = _recorded(cls.run_dir)
        cls.model = _model()

    def run_leg_s7(self):
        """The same leg on the seed 7 recording (its truth reaches 0.08 m, so the camera stop is reachable)."""
        return self.run_leg(run=RUN_S7)

    def run_leg(self, fit_patch=None, run=None):
        bus, tt, q, frames = _recorded(run or self.run_dir)
        q0 = q[int(np.searchsorted(tt, T0_MS * 1e-3)), 3:7]
        y0 = float(q[int(np.searchsorted(tt, T0_MS * 1e-3)), 1])
        s = _skill(self.model, q0, y0, T0_MS * 1e-3, x0=q[int(np.searchsorted(tt, T0_MS * 1e-3)), 0])
        log = dict(calls=0, fits=[])
        real_refusal = sw.fit_refusal
        cur = [T0_MS]

        def refusal_log(cam, odo):
            r = real_refusal(cam, odo)
            log['fits'].append(dict(ms=cur[0], cam=float(cam), odo=float(odo), refusal=r))
            return r

        real_camera = s._sw_camera

        def count_camera(joints, depth):
            log['calls'] += 1
            return real_camera(joints, depth)

        s._sw_camera = count_camera
        with mock.patch.dict(os.environ, FLAGS), mock.patch.object(sw, 'fit_refusal', refusal_log):
            s.lat_hold(-0.40, 3.0, 0.02)              # the leg is started under the launch flags (distance stop)
            ctx = mock.patch.object(nav, 'rack_front_gap', fit_patch) if fit_patch else mock.patch.object(nav, 'rack_front_gap', nav.rack_front_gap)
            with ctx:
                for ms in range(T0_MS, T1_MS + 1, 20):
                    cur[0] = ms
                    depth = frames.get(ms)
                    gyro = bus[ms - 19:ms + 1, 86:89]
                    accel = bus[ms - 19:ms + 1, 89:92]
                    s.block(bus[ms, :43], bus[ms, 43:86], gyro, accel, ms * 1e-3, depth=depth)
                    if s.prim is not None and s.prim.get('stopped') and 'stop_ms' not in log:
                        log['stop_ms'] = ms
                        log['stop_cam_n'] = s.prim.get('cam_n', 0)
                        log['stop_cam'] = s.prim.get('cam_lat')
                        log['stop_odo'] = float(s.p[1])
                        log['stop_cause'] = s.prim.get('stop_cause')
                    if s.mode in ('done', 'failed'):
                        break
        log['skill'] = s
        return log


class BlockHook(LegThroughBlock):
    """Seed 9001 recording: the destination fits, the refusals and the hook calls."""

    def test_hook_runs_at_every_depth_frame_in_the_leg(self):
        log = self.run_leg()
        n_frames = len([ms for ms in self.frames if T0_MS <= ms <= T1_MS])
        self.assertGreater(n_frames, 40)
        self.assertEqual(log['calls'], n_frames)                  # block() called the camera hook once per depth frame

    def test_refused_at_25_2_and_accepted_below_035(self):
        log = self.run_leg()
        at_252 = [f for f in log['fits'] if f['ms'] == 25200]
        self.assertTrue(at_252, 'no fit attempted at 25.2 s')
        self.assertIsNotNone(at_252[0]['refusal'])               # refused at the start of the leg
        acc = [f for f in log['fits'] if f['refusal'] is None]
        self.assertTrue(acc, 'no accepted camera fit in the leg')
        self.assertTrue(all(f['cam'] >= -0.35 for f in acc))
        low = [f for f in acc if f['cam'] < 0.35]
        self.assertTrue(low, 'no accepted fit below 0.35 m')

    def test_stop_from_camera_lateral_with_three_fits(self):
        log = self.run_leg_s7()
        self.assertIn('stop_ms', log, 'the leg did not stop')
        self.assertEqual(log['stop_cause'], 'distance')
        self.assertGreaterEqual(log['stop_cam_n'], sw.CAM_STOP_N)   # the camera drove the stop only after 3 accepted fits
        self.assertIsNotNone(log['stop_cam'])
        self.assertAlmostEqual(sw.stop_lateral(log['stop_cam_n'], log['stop_odo'], log['stop_cam']), log['stop_cam'])
        y_stop = sw.stop_y(0.02, -0.40, sw.coast_m())                  # 0.14 m: the camera-frame stop line
        self.assertGreater(log['stop_odo'], y_stop)                    # odometry had not yet reached the line ...
        self.assertGreaterEqual(y_stop, log['stop_cam'])               # ... the camera had: the camera stopped the leg

    def test_correction_from_the_stand_fits(self):
        log = self.run_leg()
        s = log['skill']
        # the stand after the leg: the leg's prim is settled and cleared; the stand fits go into _sw_cam_list
        s.prim = None
        s.mode = 'idle'
        s._sw_cam_list = []
        q_end = int(round(s.t * 1000))
        for ms in range(q_end, q_end + 500, 20):
            depth = self.frames.get(ms) if ms in self.frames else self.frames.get(ms - ms % 100)
            gyro = self.bus[ms - 19:ms + 1, 86:89]
            accel = self.bus[ms - 19:ms + 1, 89:92]
            with mock.patch.dict(os.environ, FLAGS):
                s.block(self.bus[ms, :43], self.bus[ms, 43:86], gyro, accel, ms * 1e-3, depth=depth)
        cams = list(s._sw_cam_list)
        self.assertGreaterEqual(len(cams), 1)
        (speed, sec), lat = sw.correction_from_camera(cams if len(cams) >= 3 else [], s.p[1], 0.02)
        self.assertAlmostEqual(lat, sorted(cams)[len(cams) // 2] if len(cams) >= 3 else s.p[1])
        self.assertLessEqual(sec, sw.CORRECTION_MAX_S)

    def test_handover_to_destination_approach(self):
        class _Dest(types.SimpleNamespace):
            pass
        obj = carry.TransferMission.__new__(carry.TransferMission)
        obj.skill = types.SimpleNamespace(p=np.array([0.0, 0.02]), _co_bias_ref=None)
        obj.dest = _Dest(retry_log=[], goal=np.array([-0.38, 0.02]), t=0.0)
        obj.transit_handover = True
        base_calls = []
        with mock.patch.dict(os.environ, FLAGS), \
             mock.patch.object(nav.Mission, '_start_dest', lambda s: base_calls.append(1) or 'dest event'):
            ev = carry.TransferMission._start_dest(obj)
        self.assertEqual(base_calls, [1])
        self.assertIsNotNone(getattr(obj.dest, '_sw_odo_lat', None))            # odometry guard installed
        self.assertEqual(obj.dest._sw_odo_lat(), 0.02)                           # reads the leg skill odometry
        self.assertEqual(obj.dest._sw_bias_pending['samples'], [])


class NoFitFallback(LegThroughBlock):
    """Seed 7 recording: one second without any accepted fit (28.6 to 29.6 s) must fall back to odometry, with a log entry,
    without a crash and without walking more than the coast past the target."""
    run_dir = RUN_S7

    def test_one_second_without_fits_falls_back_to_odometry(self):
        real_fit = nav.rack_front_gap

        def fit(m, d, depth, seed, bias, **kw):
            ms = int(round(d_time[0] * 1000))
            return None if 28600 <= ms <= 29600 else real_fit(m, d, depth, seed, bias, **kw)

        d_time = [0.0]
        q0 = self.q[int(np.searchsorted(self.tt, T0_MS * 1e-3)), 3:7]
        y0 = float(self.q[int(np.searchsorted(self.tt, T0_MS * 1e-3)), 1])
        s = _skill(self.model, q0, y0, T0_MS * 1e-3, x0=self.q[int(np.searchsorted(self.tt, T0_MS * 1e-3)), 0])
        with mock.patch.dict(os.environ, FLAGS), mock.patch.object(nav, 'rack_front_gap', fit):
            s.lat_hold(-0.40, 3.0, 0.02)
            for ms in range(T0_MS, T1_MS + 1, 20):
                d_time[0] = ms * 1e-3
                s.block(self.bus[ms, :43], self.bus[ms, 43:86], self.bus[ms - 19:ms + 1, 86:89],
                        self.bus[ms - 19:ms + 1, 89:92], ms * 1e-3, depth=self.frames.get(ms))
        # no crash: the 20 ms loop ran to the end of the window (the exception would propagate)
        self.assertIn('no fit', s._sw_refusals)                                                   # logged fallback
        stop = s.prim
        self.assertTrue(stop.get('stopped'), 'the leg was not stopped by a stop rule')
        self.assertLess(stop.get('cam_n', 0), sw.CAM_STOP_N)                                      # fewer than three fits: the stop is odometry's
        self.assertIn(stop.get('stop_cause'), ('distance', 'timer'))
        self.assertGreaterEqual(float(s.p[1]), 0.02 - sw.coast_m() - 0.05)                      # no walk past target by more than coast



class MissionExecutor(unittest.TestCase):
    """The leg, the 0.5 s stand and the correction through the REAL Mission.step (stage leg2_skill): step -> _skill_step ->
    skill.block (the camera hook) -> _advance (the plan executor). Stubbed: the torque law (simulator side) and the
    destination start (the approach is a later stage). The stand's camera lateral is planted at 0.02 + delta (the fit's
    edge is set so that -0.15 - edge = 0.02 + delta); the leg uses the real fits of the seed 7 recording."""
    run_dir = RUN_S7

    @classmethod
    def setUpClass(cls):
        cls.model = _model()

    def _mission(self, skill):
        m = nav.Mission.__new__(nav.Mission)
        m.stage, m.skill, m.act, m.check, m.sc_log = 'leg2_skill', skill, None, None, None
        m.point_pool, m.start_tag, m.tag_log, m.events, m.results = False, False, [], [], []
        m.gyro_buf, m.accel_buf, m.ms, m.vis_to_active = [], [], 0, False
        m.turn_timeout_accept, m.item_joints, m._pre_stand_done = False, None, True
        m.depth_average, m.avg_log = False, None
        m.plan = [('lat_hold', -0.40, 3.0, 0.02), ('stand', 0.5), ('lat_corr', 0.02)]
        return m

    def run_mission(self, delta, flags=True):
        bus, tt, q, frames = _recorded(self.run_dir)
        q0 = q[int(np.searchsorted(tt, T0_MS * 1e-3)), 3:7]
        y0 = float(q[int(np.searchsorted(tt, T0_MS * 1e-3)), 1])
        skill = _skill(self.model, q0, y0, T0_MS * 1e-3, x0=q[int(np.searchsorted(tt, T0_MS * 1e-3)), 0])
        m = self._mission(skill)
        if not flags:
            m.plan = [('lat_hold', -0.40, 3.0, 0.02), ('stand', 0.5)]   # flags off: the timed leg and the stand; no lat_corr item
        real_fit = nav.rack_front_gap

        def fit(mm, d, depth, seed, bias, **kw):
            hit = real_fit(mm, d, depth, seed, bias, **kw)
            if hit is None or skill.prim is not None or delta is None:
                return hit
            dist, b, edge, n, info = hit                  # planted: the stand's camera lateral is 0.02 + delta
            return (dist, b, -0.15 - (0.02 + delta), n, info)

        env = dict(FLAGS) if flags else {}
        with mock.patch.dict(os.environ, env, clear=True), \
             mock.patch.object(nav, 'rack_front_gap', fit), \
             mock.patch.object(nav.Mission, '_torque', lambda self, *a, **k: np.zeros(43)), \
             mock.patch.object(nav.Mission, '_start_dest', lambda self: (setattr(self, 'stage', 'dest_approach') or 'dest event')):
            t = T0_MS * 1e-3
            end_ms = len(bus) - 1           # the stand, the correction leg and its settle; the stage check reports a run that ends early
            while round(t * 1000) <= end_ms and m.stage == 'leg2_skill':
                ms = int(round(t * 1000))
                # Mission.step is called at the 1 ms clock, as in the run; it blocks the skill at every 20 ms tick
                m.step(t, bus[ms, :43], bus[ms, 43:86], bus[ms, 86:89], bus[ms, 89:92], frames.get(ms) if ms % 20 == 0 else None, t)
                t = round(t + 0.001, 3)
        return m, skill

    def test_flags_off_no_transit_items_and_stock_record_keys(self):
        m, skill = self.run_mission(None, flags=False)
        self.assertEqual(m.stage, 'dest_approach')
        self.assertTrue(m.results, 'no results written at the end of the mission')
        keys = set(m.results[0])
        self.assertEqual(keys, {'kind', 'ok', 'reason', 'yaw_rad', 'forward_m', 'duration_s', 't_end'})
        self.assertEqual(m.results[0]['kind'], 'lat_hold')
        self.assertFalse(hasattr(skill, '_sw_refusals'))          # the flag-off run never touches the camera log

    def test_correction_for_planted_0p06(self):
        m, skill = self.run_mission(0.06)
        self.assertEqual(m.stage, 'dest_approach')
        legs = [r for r in m.results if r['kind'] == 'lat_hold']
        self.assertEqual(len(legs), 2, 'expected the leg and one correction leg')     # the correction ran
        self.assertTrue(any(e[1].startswith('lat_corr lateral 0.080 from camera speed -0.30') for e in m.events))  # toward the target
        self.assertIn('lateral_m', legs[0])                       # results dictionary: transit fields with the flags
        self.assertEqual(legs[0]['stop_cause'], 'distance')       # the leg stops by camera distance on this recording
        self.assertIn('odometry lateral above 0.60 m', legs[0]['camera_refusals'])   # the leg's refusals are its own
        self.assertNotIn('odometry lateral above 0.60 m', legs[1]['camera_refusals'])
        self.assertIsInstance(legs[0]['stand_refusals'], list)    # the stand's refusals are on the leg's entry

    def test_correction_for_planted_minus_0p06_goes_the_other_way(self):
        m, _ = self.run_mission(-0.06)
        self.assertEqual(m.stage, 'dest_approach')
        self.assertEqual(len([r for r in m.results if r['kind'] == 'lat_hold']), 2)
        self.assertTrue(any(e[1].startswith('lat_corr lateral -0.040 from camera speed 0.30') for e in m.events))

    def test_no_correction_for_planted_0p01(self):
        m, skill = self.run_mission(0.01)
        self.assertEqual(m.stage, 'dest_approach')
        legs = [r for r in m.results if r['kind'] == 'lat_hold']
        self.assertEqual(len(legs), 1, 'no correction inside the 0.04 m window')
        self.assertIsInstance(legs[0]['stand_refusals'], list)    # stored on the leg even though no correction runs
        self.assertTrue(any(e[1].startswith('lat_corr lateral 0.030 from camera speed none') for e in m.events))



D0B_S9001 = os.environ.get('TRIM_D0B_S9001')   # the recorded run folder (required by the PostLegExecutor tests): lead 0.04, rest -0.19 m
D0B_S7 = os.environ.get('TRIM_D0B_S7')         # required: lead 0.04, rest lateral -0.14 m
D0_NEG = os.environ.get('TRIM_D0_NEG')         # required: the negative run, lead 0.20, +0.18 m
POST_FLAGS = dict(TRIM_TRANSIT_TEST='1', TRIM_TRANSIT_NOBACK='1', TRIM_SIDEWAYS_DIST='1', TRIM_SIDEWAYS_HANDOVER='1',
                  TRIM_DEST_ODO='1', TRIM_TRANSIT_POST_LEG='1', TRIM_TRANSIT_SPEEDS='-0.40')


class _Hook:
    """A stand-in for an attached standing controller (only its presence matters to the stage in these tests)."""
    def take_over(self, tick):
        pass

    def pelvis_target(self, inputs):
        return None

    def release(self, tick):
        pass


class PostLegExecutor(unittest.TestCase):
    """The post-leg stage through the real Mission.step from each recorded leg end (no physics): the rest check and the
    fits come from the recorded sensors and carry depth; the decision is the code under test. The leg end is each run's
    transit_legs.json t_end; the state at that time is the recorded state (the block tests' convention)."""

    @classmethod
    def setUpClass(cls):
        cls.model = _model()

    def run_post(self, run, leg_end_s, hook=None, floor=None, docked_hold=False):
        if not run:
            raise KeyError('set TRIM_D0B_S9001, TRIM_D0B_S7 and TRIM_D0_NEG (the D0 recording folders)')
        bus, tt, q, frames = _recorded(run, start_ms=int(round(float(leg_end_s) * 1000)))
        i = int(np.searchsorted(tt, leg_end_s))
        skill = _skill(self.model, q[i, 3:7], float(q[i, 1]), leg_end_s, x0=float(q[i, 0]))
        m = nav.Mission.__new__(nav.Mission)
        m.stage, m.skill, m.act, m.check, m.sc_log = 'post_leg', skill, None, None, None
        m.point_pool, m.start_tag, m.tag_log, m.events, m.results = False, False, [], [], []
        m.gyro_buf, m.accel_buf, m.ms, m.vis_to_active = [], [], 0, False
        m.turn_timeout_accept, m.item_joints, m._pre_stand_done = False, None, True
        m.depth_average, m.avg_log = False, None
        m.plan, m.post_hook, m.fail_reason = [], hook, None
        m.transit_floor = floor          # the carry's no-back range floor (None = no floor)
        m.docked_hold = docked_hold      # the chain: 'docked' holds standing for the take-over
        with mock.patch.dict(os.environ, dict(POST_FLAGS), clear=True), \
             mock.patch.object(nav.Mission, '_torque', lambda self, *a, **k: np.zeros(43)), \
             mock.patch.object(nav.Mission, '_start_dest', lambda self: (setattr(self, 'stage', 'dest_approach') or 'dest event')):
            t = round(float(leg_end_s), 3)
            end = min(len(bus) - 1, int(round(t * 1000)) + 7000)   # the rest timeout is 6 s
            while round(t * 1000) <= end and m.stage == 'post_leg':
                ms = int(round(t * 1000))
                _, st = m.step(t, bus[ms, :43], bus[ms, 43:86], bus[ms, 86:89], bus[ms, 89:92],
                               frames.get(ms) if ms % 20 == 0 else None, t)
                if st.get('fail'):
                    m.fail_reason = st.get('reason')
                t = round(t + 0.001, 3)
        return m

    def test_s9001_docks_with_the_hook_at_the_recorded_lateral(self):
        m = self.run_post(D0B_S9001, 28.1, hook=_Hook())
        self.assertEqual(m.stage, 'done', m.fail_reason)
        self.assertEqual(m.post_result['side'], 'in')
        self.assertAlmostEqual(m.post_result['lat'], -0.19, delta=0.02)     # the recorded rest lateral
        self.assertIsNotNone(m.post_result['target'])
        self.assertEqual(m.post_result['target_yaw'], 0.0)

    def test_s9001_without_hook_fails_on_yaw_with_the_reason(self):
        m = self.run_post(D0B_S9001, 28.1, hook=None)
        self.assertEqual(m.stage, 'failed')
        self.assertIn('hook is not attached', m.fail_reason)

    def test_s7_docks_with_the_hook(self):
        m = self.run_post(D0B_S7, 27.36, hook=_Hook())
        self.assertEqual(m.stage, 'done', m.fail_reason)
        self.assertAlmostEqual(m.post_result['lat'], -0.14, delta=0.02)

    def test_source_rack_fit_at_the_source_pose_never_docks(self):
        """Regression (reviewer): at about 1 m lateral the fit sees the source rack, which reads inside the table. The
        sideways refusal (odometry lateral above 0.60 m) must keep it out: the stage must not dock there. The frames start
        at the test's own start time, so the fits are really attempted."""
        m = self.run_post(D0B_S9001, 20.0, hook=_Hook())
        self.assertNotEqual(m.stage, 'done')
        self.assertIn('no accepted fit', m.fail_reason or '')

    def test_the_source_pose_test_bites_without_the_refusal(self):
        """The same run with the sideways refusal removed docks: the regression above depends on the refusal."""
        from trimstack import sideways as _sw
        with mock.patch.object(_sw, 'fit_refusal', lambda cam, odo: None):
            m = self.run_post(D0B_S9001, 20.0, hook=_Hook())
        self.assertEqual(m.stage, 'done')

    def test_9314_without_hook_fails_on_yaw(self):
        run = os.environ.get('TRIM_D0B_S9314')
        if not run:
            raise KeyError('set TRIM_D0B_S9314 (the transit-s9314-d0blead-r1 recording folder)')
        m = self.run_post(run, 28.54, hook=None)
        self.assertEqual(m.stage, 'failed')
        self.assertIn('hook is not attached', m.fail_reason)

    def test_9332_without_hook_fails_on_yaw(self):
        run = os.environ.get('TRIM_D0B_S9332')
        if not run:
            raise KeyError('set TRIM_D0B_S9332 (the transit-s9332-d0blead-r1 recording folder)')
        m = self.run_post(run, 27.78, hook=None)
        self.assertEqual(m.stage, 'failed')
        self.assertIn('hook is not attached', m.fail_reason)

    def test_correction_stopped_by_the_range_floor_fails_with_the_reason(self):
        """Item 7: with a correction (table stubbed), a floor stop with the lateral still off fails the stage."""
        from trimstack import post_leg as _pl
        with mock.patch.object(_pl, 'correction_for', lambda err, table=None, max_m=0.2: ((-0.3, 1.0), None)):
            m = self.run_post(D0_NEG, 26.58, hook=_Hook(), floor=0.45)
        self.assertEqual(m.stage, 'failed')
        self.assertIn('range floor during the correction', m.fail_reason)

    def test_negative_plus_018_needs_a_correction_and_the_table_is_empty(self):
        m = self.run_post(D0_NEG, 26.58, hook=_Hook())
        self.assertEqual(m.stage, 'failed')
        self.assertIn('not measured', m.fail_reason)           # out of reach: the correction table is empty by design


    def _rec(self, env_name, run_name, leg_end):
        run = os.environ.get(env_name)
        if not run:
            raise KeyError('set %s (the %s recording folder)' % (env_name, run_name))
        return self.run_post(run, leg_end, hook=_Hook())

    def test_9314_docks(self):
        m = self._rec('TRIM_D0B_S9314', 'transit-s9314-d0blead-r1', 28.54)
        self.assertEqual(m.stage, 'done', m.fail_reason)

    def test_9332_docks(self):
        m = self._rec('TRIM_D0B_S9332', 'transit-s9332-d0blead-r1', 27.78)
        self.assertEqual(m.stage, 'done', m.fail_reason)

    def test_9340_range_above_the_limit_is_refused_with_synthetic_fits(self):
        """9340 (range 0.55 to 0.57, above the 0.52 m limit). Its recording ends 2.0 s after the leg, too short for a
        decision, so the refusal is checked on the stage with synthetic fits at rest (test_post_leg holds the cases)."""
        from trimstack import post_leg as _pl
        st = _pl.PostLegStage(hook=None)
        act, why = None, None
        for k in range(12):
            act, why = st.tick(0.1 * k, leg_mean=0.0, gyro_mean=0.0, cam_change=0.0, fit_ok=True, rng=0.56,
                               lat=-0.114, yaw=0.0, frame_id=k)
            if act != 'hold':
                break
        self.assertEqual(act, 'failed')
        self.assertIn('too far from the rack', why)

    def test_9339_must_not_dock(self):
        m = self._rec('TRIM_D0B_S9339', 'transit-s9339-d0blead-r1', 25.5)
        self.assertNotEqual(m.stage, 'done')


if __name__ == '__main__':
    unittest.main()
