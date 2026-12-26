"""Run B live driver, driven from the real Continuation with a stub planner, stub sensors and an arm that follows its command exactly.
No simulation step. Every state of the flow is reached, every refusal is provoked once; after each one the legs stay on, the arm holds its
last target and the run ends with the name. Needs TRIM_ROOT. Run: python -B -m trimstack.test_run_b_live"""
import ast
import contextlib
import json
import os
import subprocess
import sys
import tempfile
import time
import unittest
from unittest import mock

import numpy as np

from . import insert_cont as IC
from . import run_b_connection as RC
from . import run_b_flow as RBF
from . import run_b_live as RL
from . import run_b_parts as RP
from .run_b_wrist import WristRefusal
from .test_insert_cont import StubBal, _real_model

MODEL = _real_model()
KP, KD, LIM = np.array([255.] * 4 + [120.] * 3 + [600.]), np.array([9.] * 4 + [2.5] * 3 + [25.]), np.full(8, 60.)
FF = np.array([1., -2., 3., -4., .5, -.5, .25, 5.])         # constant arm feedforward of the stub
Q0 = np.array([.1, -.2, .3, .4, -.1, .2, -.3, .05])         # carry posture
NO_BODY = (1e-6,) * 3
WAITS = dict(picture_after_s=1., stop_picture_after_s=.5, drift=dict(a_mm=2., b_mm_s=2., body_mm=(NO_BODY, NO_BODY), lag_mm=NO_BODY))        # start parameters of the driver; short() replaces them
SHORT = dict(REST_SLOT_S=.03, STOP_PICTURE_LATEST_S=.08, HOLD_AFTER_S=.12, STOP_STAND_S=.5, HOLD_MIN_S=.02, END_HOLD_S=.05, DOCK_SLOT_S=.3, LAW_SLOT_S=.3, CHECK_SLOT_S=.3, PLAN_SLOT_S=.4, GAP_BLEND_S=.05)


def rows(q_a, dq, s, hold=0.):
    """10 ms rows, smoothstep from q_a to q_a + dq in s seconds, then hold."""
    t = np.arange(int(round((s + hold) * 100)) + 1) / 100.
    return t, np.array(q_a, float) + np.array([RL.smoothstep(x / s) for x in t])[:, None] * np.asarray(dq, float)


HELD = None if MODEL is None else int(MODEL.joint('waist_roll_joint').qposadr[0]) - 7      # held by the carry, measured for the planner


class StubPlanner:
    """STUB with the calls of run_b_planner.make_planner. It does not plan: fixed ramps, fixed margins. Never for a live run."""
    margins = {k: 60. for k in RBF.MARGIN_KEYS}

    def __init__(self, change=None):
        self.change, self.calls = change or {}, []

    def _do(self, name):
        x = self.change.get(name)
        if isinstance(x, list):                       # one after the other
            x = x.pop(0)
        if isinstance(x, Exception):
            raise x
        if isinstance(x, float):
            time.sleep(x)
        return x if isinstance(x, dict) else {}

    def plan(self, state, W0):
        self.calls.append(('plan', state, W0))
        return dict(dict(path='nominal', planning_ticks=RBF.PLAN_TICKS, pelvis_pos=state['pelvis_pos'], pelvis_quat=state['pelvis_quat'], q=state['q_start']), **self._do('plan'))

    used = {}                                         # joint -> rad: planted, the planner calculated with another value than it was given

    def correct(self, paths, base_shift, W, t_image, leg=1, q_now=None, t_start=None, posture=None):
        self.calls.append(('correct', leg, base_shift, W, t_image, q_now, t_start, posture))
        t, q = rows(paths['q'] if leg == 1 else q_now[:8], np.full(8, .02), .2, .3)
        lat = t_start - t_image
        out = dict(dict(path=dict(t=t, q=q, stop_row=20), planning_ticks=1000, t_to_x0_s=None, t_to_stop_s=lat + .2, t_to_stop_end_s=lat + .2 + RBF.STOP_HOLD_S,
                        margins_mm=dict(self.margins)), **self._do('correct%d' % leg))
        joints = dict(posture['joints'], **self.used)                                      # as the real result: joints, waist roll of the rows and pelvis that were used
        out['path'] = dict(dict(posture=joints, lean_rows=np.full(len(q), joints['waist_roll_joint']), used_shift=np.array(base_shift)), **out['path'])
        return out


class StubRest:
    def __init__(self, final='accepted', after=.05, record_t=None):
        self.final, self.after, self.record_t, self.t_gate, self._state = final, after, record_t, None, 'waiting_gate'

    def __call__(self, t, joints, leg_done, state, feed):
        if self.final == 'raise' and self.t_gate is not None:
            raise RuntimeError('planted rest error')
        if self.t_gate is None and self.cont.wrist_req_done:
            self.t_gate = t; self._state = 'feeding'
        if self._state == 'feeding' and t - self.t_gate >= self.after and self.final != 'never':
            self._state = self.final; self.t = t

    def state(self): return self._state
    def gate_t(self): return self.t_gate
    def record(self): return dict(x=-.49, y=-.045, z=.78, yaw=15., attitude=[1., 0., 0., 0.], sigma=None, t=self.t if self.record_t is None else self.record_t)


class StubLaw:
    """Path law stand-in: another constant torque; fails at fail_at seconds after its start."""
    def __init__(self, fail_at=None, fail_seg=None, give=None, build=None, start=None, legs=None):
        self.fail_at, self.fail_seg, self.give, self.seen, self.change, self.legs = fail_at, fail_seg, give, [], (build, start, legs), None

    def _do(self, k):
        x = self.change[k]
        if isinstance(x, Exception):
            raise x
        time.sleep(x or 0.)

    def build(self, stage1, joints, imu, W):
        self._do(0); return 'one'
    def build_legs(self, built, path):
        self._do(2); return (built, path)
    def start(self, t, s, u_prev, built):
        assert built == 'one'; self._do(1); self.t0, self.u_prev = t, u_prev.copy()
    def extend(self, legs):
        assert legs == ('one', 'nominal'); self.legs = legs
    def torque(self, t, s, seg, clock, length):
        assert clock <= length + 1e-12 and length in (.2, .5) and (seg == 'stage1' or self.legs is not None); self.seen.append((t, seg, clock))
        if self.fail_at is not None and t - self.t0 >= self.fail_at and self.fail_seg in (None, seg):
            if self.give is not None:
                return self.give
            raise ValueError('planted law error')
        return self.u_prev + 3. * RL.smoothstep((t - self.t0) / .1)


class StubStill:
    """At rest `after` seconds behind the start of the measurement in the stop (None: never). start: at rest before stage 1."""
    start = True
    def __init__(self, live, after=0.): self.live, self.after, self.n = live, after, 0
    def add(self, t, joints, gyro): self.n += 1
    def clear(self): self.n = 0
    def measure(self):
        if self.live().live.conn.state == 'plan':
            return dict(ok=self.start, wrist_mm_s=[.7, .2], gyro_deg_s=.03) if self.n >= 300 else None
        w = self.live().rest_ticks()
        return dict(ok=self.after is not None and w >= self.after, wrist_mm_s=[.6, .1], gyro_deg_s=.01) if self.n > 100 else None


def boom(*a, **k):
    raise AssertionError('simulator truth was read')


class Rig:
    """Continuation + driver + stub sensors. The measured arm is the last target (plus err), the applied torque is what the arm law returned."""
    part_moved = {'part_z-': 0., 'part_y-': 0., 'part_y+': 0.}      # answer of the part `part_shift`

    def __init__(self, change=None, rest=None, wrist=None, dock=None, law=None, guard=None, err=0., arm0=None, no_frame=(), late='refuse', cap=90.,
                 feed_extra=None, shift=None, slots=None, pool=None, old_frame=(), ff=None, early=False, takeover=None, bad_W=None, bal=None, posture=None, check=None, still=0., law_late='', law_time=None, picture=None, before=None):
        self.planner, self.frames, self.no_frame, self.feed_extra, self.err = StubPlanner(change), 0, no_frame, feed_extra or {}, err
        t, q = rows(Q0, np.full(8, .03), .2)
        self.wrist_calls, self.old_frame, self.posture = [], old_frame, np.zeros(43) if posture is None else posture

        def fit(depth, joints, last, t_picture):
            self.wrist_calls.append((t_picture, last.copy()))
            r = (wrist or (lambda n: None))(len(self.wrist_calls))
            if isinstance(r, Exception):
                raise r
            W = np.eye(4); W[0, 3] = .1 + .001 * len(self.wrist_calls)
            return W if bad_W is None else bad_W

        def dock_fit(depth, joints, t_picture):
            if isinstance(dock, Exception):
                raise dock
            if isinstance(dock, float):
                time.sleep(dock)
            W = np.eye(4); W[0, 3] = .1
            return W
        def row_check(stage1, state, W):
            assert state['pelvis_pos'] is not None and W[0, 3] == (.1 if picture is None or bad_W is not None else .101)      # with the late picture: its pose, never the first one
            self.checked.append((self.k - 1, W.copy(), state))
            if isinstance(check, Exception):
                raise check
            time.sleep(check or 0.)
            return dict(part_wall=12.)
        self.rest, self.early, self.W_seen, self.anchors, self.checked = rest or StubRest(), early, [], [], []

        def feedforward(j, r, g, i, W):
            self.W_seen.append(W.copy())
            x = None if ff is None or self.live.track is None or self.live.track.clock <= .1 else ff
            if isinstance(x, Exception):
                raise x
            return FF.copy() if x is None else x
        arm_q = np.array([int(MODEL.joint(n).qposadr[0]) - 7 for n in IC.PATH_JOINTS])
        self.live = RL.RunBLive(dict(
            plan=self.planner.plan, correct=self.planner.correct, rest=self.rest, dock_fit=dock_fit, picture_fit=fit, stage1=dict(t=t, q=q, label='stub'),
            stage1_check=row_check, plan_state=lambda s1, rec, j, a: dict(q_start=s1['q'][-1], posture={}, pelvis_pos=[rec['x'], rec['y'], rec['z']], pelvis_quat=rec['attitude']),
            posture=lambda j: RP.posture_of(MODEL, j), base_shift=lambda p, j, i: (np.zeros(6) if shift is None else shift(len(self.wrist_calls)) if callable(shift) else shift) - (p['path'].get('used_shift', 0.) if isinstance(p['path'], dict) else 0.), base_anchor=lambda r, j, i: self.anchors.append((dict(r), j.copy(), i.copy())),
            part_shift=lambda p, j, b: dict(self.part_moved), late_picture=picture, turn=dict(point_m=[.15, .05, 0.]), still=StubStill(lambda: self, still), feedforward=feedforward, legs=law, guard=guard, takeover_late=lambda: law_late, takeover_law=lambda: law_time, arm_q=arm_q, arm_v=arm_q, arm_gain=(KP, KD), arm_lim=LIM, held_q=[HELD]),
            flag=True, before_stage1_s=before, slots=slots or dict(W_ESTIMATE_TICKS=100, CORRECT_TICKS=100, CORRECT_LEG2_TICKS=100), late=late, cap_s=cap, pool=pool, log=lambda *a: None, **WAITS)
        if takeover is not None:                      # the take-over law gives this torque from the start of stage 1 on
            step = self.live.step
            self.live.step = lambda t, j, r, g, i, tau, *a, **k: step(t, j, r, g, i, tau if self.live.track is None else takeover, *a, **k)
        ins = dict(module=None, arm_delay_s=2., cap_s=60., seated_hold_s=3., state_mode='own', state=boom, truth=boom, state_src=lambda: 'test', run_b=self.live)
        rig = self

        class Bal(StubBal):                           # bal: (from this many seconds after the take-over on, torque or error)
            def torque(self, t, *a):
                if bal is None or t - rig.c.t0 < bal[0] - 1e-9:
                    return StubBal.torque(self, t, *a)
                if isinstance(bal[1], Exception):
                    raise bal[1]
                return bal[1].copy()
        self.c = IC.Continuation(None, MODEL, np.zeros(12, int), lambda t, j, q: Bal(np.full(12, 2.)), (KP, KD), LIM, np.full(12, 200.), IC.feet_fn(MODEL),
                                 log=lambda *a: None, hold_s=1., insert=ins)
        self.rest.cont = self.c
        self.c.wrist_req_done = False
        self.c.tick_hook = self.live.observe
        self.arm_q, self.arm_applied, self.legs_applied, self.out, self.k = arm_q, FF.copy() if arm0 is None else arm0, np.full(12, 1.5), [], 0

    def rest_ticks(self):
        return -1. if self.live.t_rest_arm is None else (self.k - 1) * 1e-3 - self.live.t_rest_arm

    one_tick_old = ()
    moved = {}                                        # (state, time after it) -> (joint, rad)
    roll_at_stop = 0.                                 # change of the measured waist roll while the driver stands at the 0.20 m stop

    def tick(self):
        t = self.k * 1e-3; self.k += 1
        j = self.posture.copy(); j[self.arm_q] = (Q0 if self.live.track is None else self.live.track.q) + self.err
        roll = self.roll_at_stop
        j[HELD] += 0. if self.live.conn.state not in ('stop_image', 'correct_stop', 'done') else roll(len(self.wrist_calls)) if callable(roll) else roll
        for (state, after), (k, move) in self.moved.items():                                # planted movement: this long after the state was reached
            t0 = next((e[0] for e in reversed(self.live.events) if e[1] == state), None)
            if t0 is not None and t >= t0 + after: j[k] += move
        z43, imu = np.zeros(43), np.array([1., 0., 0., 0.])
        feed = dict(t=t, gyro=np.zeros(3), accel=np.zeros(3), rates=z43.copy(), joints=j.copy(), imu=imu.copy(), odometry_xy=[0., 0.], depth=None, depth_t=None, depth_joints=None)
        if getattr(self, 'ask', False):
            self.frames += 1
            if self.frames not in self.no_frame:
                feed.update(wrist_depth=np.ones((2, 2)), wrist_t=t - (.02 if self.frames in self.old_frame else .001 if self.frames in self.one_tick_old else 0.), wrist_joints=j.copy())
        if self.early and self.k == 1:
            feed.update(wrist_depth=np.zeros((2, 2)), wrist_t=t, wrist_joints=j.copy())      # nobody asked for this one
        feed.update(self.feed_extra)
        self.ask = False
        self.c.sensor_feed = feed
        legs, arm, reason = self.c.update(t, j, z43, np.zeros(3), imu, True, self.legs_applied, self.arm_applied)
        if getattr(self.c, 'wrist_request', False):
            self.c.wrist_request, self.ask = False, True
        if legs is not None:
            self.legs_applied = legs
        if arm is not None:
            self.arm_applied = arm
        self.out.append((t, legs, arm, self.live.conn.state, None if self.live.track is None else self.live.track.q.copy(), reason))
        return reason

    def run(self, t_max=12., until=None):
        while self.k * 1e-3 < t_max:
            if self.tick() or (until and self.live.conn.state == until):
                return self
        raise AssertionError('no end within %.0f s, state %s' % (t_max, self.live.conn.state))

    @property
    def states(self):
        return [e[1] for e in self.live.events if e[1] in STATES]


STATES = ('rest', 'plan', 'stage1', 'correct', 'entry', 'stop_image', 'correct_stop', 'done', 'back_out', 'refused')
DOWN = ['rest', 'plan', 'stage1', 'correct', 'entry', 'stop_image', 'correct_stop', 'done']


@unittest.skipIf(MODEL is None, 'TRIM_ROOT unset')
class Case(unittest.TestCase):
    @contextlib.contextmanager
    def short(self, waits=(.03, .03), **kw):
        """Short waits, so that a case takes seconds. The full times are used in FullTimes."""
        with contextlib.ExitStack() as st:
            st.enter_context(mock.patch.dict(WAITS, picture_after_s=waits[0], stop_picture_after_s=waits[1]))
            for k, v in dict(SHORT, **kw).items():
                st.enter_context(mock.patch.object(RL, k, v))
            st.enter_context(mock.patch.object(RBF, 'PLAN_TICKS', 400))
            st.enter_context(mock.patch.object(RBF, 'REST_WAIT_TICKS', 600))
            yield

    def always(self, r):
        """True in every run: after the take-over the legs are on at every tick, after the arm start the arm is on at every tick."""
        on = [o for o in r.out if o[0] >= r.c.t0 - 1e-9]
        self.assertTrue(on and all(o[1] is not None and np.all(np.isfinite(o[1])) and np.abs(o[1]).min() > 0. for o in on), 'legs switched off')
        first = next((i for i, o in enumerate(on) if o[2] is not None), None)
        if first is not None:
            self.assertTrue(all(o[2] is not None and np.all(np.isfinite(o[2])) for o in on[first:]), 'arm switched off')
        q = np.array([o[4] for o in on if o[4] is not None])
        if len(q) > 1:
            self.assertLess(np.abs(np.diff(q, axis=0)).max(), 1e-3, 'target jumps')
        self.assertIsNone(r.c.hook_error if 'observation error' not in r.c.reason else None)
        json.dumps(r.live.summary(), default=float)               # as the continuation writes it: an array in it would lose the whole log

    def refused(self, name, states=None, prefix='FAILED: run B refused by name', **kw):
        """The run ends by this name, after a hold of the last target with active laws."""
        with self.short():
            r = Rig(**kw).run()
        self.always(r)
        self.assertIn(name, r.c.reason)
        self.assertTrue(r.c.reason.startswith(prefix), r.c.reason)
        self.assertEqual(r.c.state, 'done')
        t_ref = next(e[0] for e in r.live.events if e[1] == 'refused')
        end = t_ref + SHORT['HOLD_AFTER_S']
        if r.live.refused_in in ('stop_image', 'correct_stop') and r.live.t_rest_arm is not None:           # 5 s from the stop on (here 0.5 s)
            end = max(r.live.t_rest_arm + min(SHORT['STOP_STAND_S'], .2 + (9. if r.live.stop_max is None else r.live.stop_max)), t_ref + SHORT['HOLD_MIN_S'])
        self.assertAlmostEqual(r.out[-1][0], end, delta=.0021)
        held = [o[4] for o in r.out if o[4] is not None and o[0] >= t_ref + RL.STOP_RAMP_S + .002]
        if held:
            self.assertEqual(np.abs(np.diff(np.array(held), axis=0)).max(), 0., 'the target moves in the hold')
        if states is not None:
            self.assertEqual(r.states, states + ['refused'])
        return r


class Down(Case):
    def test_all_states_to_the_end_of_leg_2(self):
        with self.short():
            r = Rig(law=StubLaw()); r.roll_at_stop = .0123; r.run()
        self.always(r)
        self.assertEqual(r.states, DOWN)
        self.assertEqual(SHORT['END_HOLD_S'], .05); self.assertEqual(r.c.reason, 'run B: end of leg 2 reached, 0.1 s standstill complete; fingers not opened by the program; whether the part is held was not measured; NOT released, NOT placed')      # says what the program knows; 0.1: the standstill of these short cases, 0.05 s, with one digit
        self.assertNotIn('part held', r.c.reason); self.assertNotIn('FAILED', r.c.reason)
        self.assertTrue(np.allclose(r.live.track.q, Q0 + .03 + .02 + .02))
        self.assertEqual([c[0] for c in r.planner.calls], ['plan', 'correct', 'correct'])
        _, leg, shift, W, t_image, q_now, t_start, posture = r.planner.calls[2]
        self.assertEqual(leg, 2)
        self.assertTrue(np.allclose(q_now[:8], Q0 + .05, atol=1e-12))
        self.assertEqual(q_now[8:], [.0123])                              # measured waist roll at the second picture
        self.assertIsNone(r.planner.calls[1][5])
        self.assertAlmostEqual(t_start - t_image, .1)
        self.assertEqual(W[0, 3], .1 + .002)                       # the second picture's estimate, not the first
        self.assertEqual([c[1][0, 3] for c in r.wrist_calls], [.1, .1 + .001])      # start pose: the last accepted estimate of this carry

    def test_first_arm_torque_is_the_applied_one_and_legs_are_continuous(self):
        with self.short():
            r = Rig(law=StubLaw(), err=2.5e-4, arm0=FF + KP * 2e-4).run()
        self.always(r)
        i = next(i for i, o in enumerate(r.out) if o[2] is not None)
        self.assertTrue(np.allclose(r.out[i][2], FF + KP * 2e-4, atol=1e-9))
        legs = np.array([o[1] for o in r.out if o[1] is not None])
        self.assertLess(np.abs(np.diff(legs[1:], axis=0)).max(), .1)
        self.assertEqual({x[1] for x in r.live.p['legs'].seen}, {'stage1', 'leg1', 'leg2'})

    def test_row_zero_is_commanded_at_the_end_of_the_slot(self):
        with self.short():
            r = Rig().run()
        t_image = r.planner.calls[1][4]
        moving = [o[0] for o in r.out if o[4] is not None and o[0] > t_image and np.abs(o[4] - Q0 - .03).max() > 1e-12]
        self.assertAlmostEqual(moving[0], t_image + .1, delta=.0021)
        self.assertAlmostEqual(r.planner.calls[1][6], t_image + .1)

    def test_one_new_picture_after_a_refused_or_missing_one(self):
        for kw in (dict(wrist=lambda n: WristRefusal('planted') if n == 1 else None), dict(no_frame=(2,))):
            with self.short():
                r = Rig(**kw).run()
            self.always(r)
            self.assertEqual(r.states, DOWN)

    def test_a_picture_taken_before_the_request_is_not_used(self):
        with self.short():
            r = Rig(old_frame=(2,)).run()
        self.always(r)
        self.assertEqual((r.states, len(r.wrist_calls)), (DOWN, 2))
        self.assertEqual([e[1] for e in r.live.events if 'no wrist picture' in e[1]], ['no wrist picture within 0.1 s'])

    def test_alarm_in_the_entry_goes_back_and_once_more_down(self):
        seen = []

        def guard(t, s, tau, q):
            if live[0].conn.state == 'entry' and live[0].track.clock > .1 and not seen:
                seen.append(q.copy()); return True
            return False
        live = [None]
        with self.short():
            r = Rig(guard=guard, law=StubLaw()); live[0] = r.live; r.run()
        self.always(r)
        self.assertEqual(r.states, DOWN[:5] + ['back_out'] + DOWN[2:])
        i = [o[3] for o in r.out].index('back_out')
        j = next(k for k in range(i, len(r.out)) if r.out[k][3] == 'stage1')
        self.assertTrue(np.allclose(r.out[j][4], Q0 + .03, atol=1e-9), 'the way back ends at the waiting point')
        self.assertGreater(r.out[j][0] - r.out[i][0], .2)                       # half speed

    def test_the_mark_stays_when_the_late_estimate_was_also_refused(self):
        def wrist(n):
            if n == 1:
                time.sleep(.15)
                return WristRefusal('planted')
        with self.short():
            r = Rig(late='mark', wrist=wrist).run()
        self.assertEqual((r.states, len(r.wrist_calls)), (DOWN, 3))
        self.assertIn(RL.TIME_MARK, r.c.reason)

    def test_mechanism_test_goes_on_with_the_mark(self):
        with self.short():
            r = Rig(change=dict(correct1=.15), late='mark').run()
        self.assertEqual(r.states, DOWN)
        self.assertIn('COMPUTING TIME EXCEEDED: does not count as a successful insertion', r.c.reason)


class StartOfStageOne(Case):
    """Plan, row check and leg table are as old as the plan slot: the robot has to stand still in the 0.3 s before the arm starts."""

    def test_not_at_rest_is_refused_by_name(self):
        with mock.patch.object(StubStill, 'start', False):
            r = self.refused('start of stage 1: the robot is not at rest: wrist against the feet 0.70 / 0.20 mm/s, mean gyro 0.030 deg/s', ['rest', 'plan'])
        self.assertIsNone(r.live.track); self.assertEqual((r.live.played, r.live.stage1_start), ([], None))          # the arm has not moved
        with mock.patch.object(StubStill, 'measure', lambda self: None):
            self.refused('start of stage 1: no rest measurement of the last 0.3 s', ['rest', 'plan'])

    def test_real_rule_sees_the_last_moment(self):
        """Real rest rule, planted turning of 0.15 deg/s (limit 0.10): in the last 0.3 s it is refused, before them it is not."""
        from .run_b_parts import StandStill
        class Still(StandStill):
            off = 0
            def add(self, t, joints, gyro):
                live = self.rig.live; due = max([j.due for j in (live.job, live.law_job, live.check_job) if j is not None], default=None)       # tick of the start
                k = None if live.conn.state != 'plan' or due is None else due - round(1e3 * t)
                super().add(t, joints, np.zeros(3) if k is None or not self.lo < k <= self.hi else np.radians([.15, 0., 0.]))
        for lo, hi, ok in ((0, 300, False), (302, 1000, True)):
            with mock.patch.multiple(Still, create=True, lo=lo, hi=hi), self.short(LAW_SLOT_S=.6, CHECK_SLOT_S=.6):
                r = Rig(); r.live.p['still'] = Still(MODEL); r.live.p['still'].rig = r; r.run()
            self.assertEqual(r.states[:3], ['rest', 'plan', 'stage1' if ok else 'refused'], r.c.reason)
            if not ok:
                self.assertIn('start of stage 1: the robot is not at rest', r.c.reason); self.assertIn('mean gyro 0.150 deg/s', r.c.reason)

    def test_record_of_the_start(self):
        with self.short():
            r = Rig(); still = r.live.p['still']; seen = []; still.clear = lambda: (seen.append((r.live.conn.state, still.n)), type(still).clear(still)); r.run()
        self.assertEqual(len(seen), 1); self.assertGreaterEqual(seen[0][1], 300)                    # the values of this standstill are not used for the next one
        s = r.live.summary()['stage1_start']; at = {e[1]: e[0] for e in r.live.events}
        self.assertEqual(r.states, DOWN); self.assertAlmostEqual(s['t'], at['stage1'], delta=.0011)
        self.assertAlmostEqual(s['wrist_estimate_age_s'], s['t'] - r.live.dock_job.rec['t_start'], places=9); self.assertGreater(s['wrist_estimate_age_s'], .6)
        self.assertEqual(s['rest']['wrist_mm_s'], [.7, .2]); self.assertEqual(len(s['base_shift']), 6)


class LatePicture(Case):
    """The late picture before stage 1. Slots here: plan 0.7 s, leg table 0.3 s, estimate 0.1 s, row check 0.2 s; so the picture is asked for 0.398 s after the start of the plan."""
    RULE = dict(check_s=.2, shift_mm=5., turn_deg=6.)

    @contextlib.contextmanager
    def slots(self, **kw):
        with self.short(**dict(dict(PLAN_SLOT_S=.7), **kw)), mock.patch.object(RBF, 'PLAN_TICKS', 700): yield

    def ends(self, name, slots=None, **kw):
        """The run ends by this name before the arm has moved; no way back to the first pose: no row check with it, no arm target."""
        with self.slots(**(slots or {})): r = Rig(picture=self.RULE, **kw).run()
        self.always(r); self.assertIn(name, r.c.reason); self.assertTrue(r.c.reason.startswith('FAILED: run B refused by name'), r.c.reason)
        self.assertEqual(r.states, ['rest', 'plan', 'refused']); self.assertIsNone(r.live.track); self.assertEqual((r.live.played, r.live.stage1_start, r.W_seen), ([], None, [])); return r

    def test_time_line_and_which_pose_is_used_where(self):
        with self.slots(): r = Rig(picture=self.RULE, law=StubLaw()).run()
        self.assertEqual(r.states, DOWN, r.c.reason); at = {e[1]: e[0] for e in reversed(r.live.events)}; seen = r.live.summary()['late_picture']; x = lambda W: float(np.asarray(W)[0][3])
        job = {j['name']: j for j in r.live.summary()['jobs']}; self.assertAlmostEqual(seen['t_request'], job['nominal plan']['t_start'] + .398, delta=.0011); self.assertAlmostEqual(seen['t_picture'], seen['t_request'] + .001, delta=.0011); self.assertAlmostEqual(seen['t'], seen['t_picture'] + .1, delta=.0011)
        self.assertAlmostEqual(job['stage 1 row check']['t_start'], seen['t'], places=9); self.assertEqual(job['stage 1 row check']['slot_s'], .2); self.assertEqual(job['wrist estimate, late picture']['t_start'], seen['t_picture'])
        self.assertAlmostEqual(at['stage1'], job['nominal plan']['t_start'] + .7, delta=.0021)                                 # the run does not get longer
        self.assertEqual((x(r.planner.calls[0][2]), x(r.wrist_calls[0][1]), x(seen['W_first'])), (.1, .1, .1))                 # plan and start of the late estimate: first pose
        self.assertEqual((x(r.checked[0][1]), x(seen['W']), x(r.W_seen[0]), x(r.live.summary()['first_estimate']), x(r.wrist_calls[1][1])), (.101,) * 5)      # row check, weight of the part, start of the next estimate: late pose
        self.assertEqual(len(r.checked), 1); self.assertAlmostEqual(r.checked[0][0] * 1e-3, seen['t'], delta=.0011); self.assertAlmostEqual(seen['shift_mm'], 1., places=6); self.assertAlmostEqual(seen['turn_deg'], 0., places=6); self.assertEqual(seen['setting'], self.RULE)
        self.assertAlmostEqual(r.live.stage1_start['wrist_estimate_age_s'], at['stage1'] - seen['t_picture'], delta=.0011); self.assertLess(r.live.stage1_start['wrist_estimate_age_s'], .305)
        self.assertEqual([k['name'] for k in seen['times']], list(RL.BEFORE_STAGE_1)); self.assertTrue(all(k['done_s'] >= k['wall_s'] >= 0. for k in seen['times']))

    def test_counts_back_from_the_later_of_plan_and_leg_table(self):
        """Stage 1 waits for both. With unequal slots the pose must not be older than with equal ones."""
        for plan, law in ((.5, .7), (.7, .5), (.3, .7)):
            with self.subTest(plan=plan, law=law):
                with self.slots(PLAN_SLOT_S=plan, LAW_SLOT_S=law): r = Rig(picture=self.RULE, law=StubLaw()).run(until='stage1')
                begin = next(j.rec for j in r.live.jobs if j.name == 'nominal plan')['t_start']; at = {e[1]: e[0] for e in reversed(r.live.events)}['stage1']
                self.assertAlmostEqual(r.live.late_seen['t_request'], begin + .398, delta=.0011); self.assertAlmostEqual(at, begin + .7, delta=.0021); self.assertLess(r.live.stage1_start['wrist_estimate_age_s'], .305)

    def test_second_try_for_leg_1_starts_from_the_late_pose(self):
        with self.slots(): r = Rig(picture=self.RULE, wrist=lambda n: WristRefusal('W refused: planted') if n == 2 else None).run()
        self.assertEqual(r.states[-1], 'done', r.c.reason); self.assertTrue(np.allclose([W[0][3] for _, W in r.wrist_calls], (.1, .101, .101, .103))); self.assertEqual(r.live.errors, [])      # late picture, leg 1 refused (a rule, no error of the program), leg 1 again, leg 2

    def test_new_picture_for_leg_1_after_a_refused_correction_starts_from_the_late_pose(self):
        with self.slots(): r = Rig(picture=self.RULE, change=dict(correct1=[RBF.PathRefusal('part_wall', 'planted'), {}])).run()
        self.assertEqual(r.states[-1], 'done', r.c.reason); self.assertTrue(np.allclose([W[0][3] for _, W in r.wrist_calls], (.1, .101, .101, .103)), r.wrist_calls)      # late picture, leg 1, leg 1 again: the pose of the refused correction is not its start, leg 2

    def test_the_rack_check_never_gets_the_late_picture(self):
        with self.slots():
            r = Rig(picture=self.RULE); got = []; r.live.p['rack_check'] = lambda leg, picture, W, result: got.append((leg, picture['t'])) or dict(rule=0, text=''); r.run()
        self.assertEqual([x[0] for x in got], [1, 2]); self.assertEqual([x[1] for x in got], [e['t_picture'] for e in r.live.estimates]); self.assertNotIn(r.live.late_seen['t_picture'], [x[1] for x in got])

    def test_stand_of_the_picture_goes_to_the_row_check(self):
        with self.slots():
            r = Rig(picture=self.RULE); r.live.p['plan_state'] = lambda s1, rec, j, a: dict(q_start=s1['q'][-1], posture={}, pelvis_pos=[r.k, 0., 0.], pelvis_quat=[1., 0., 0., 0.]); r.run()
        self.assertAlmostEqual((r.checked[0][2]['pelvis_pos'][0] - 1) * 1e-3, r.live.late_seen['t_picture'], places=9)

    def test_off_is_the_program_without_it(self):
        with self.short(): r = Rig().run()
        self.assertEqual(r.states, DOWN); self.assertEqual(r.live.summary()['late_picture'], dict(setting='off')); self.assertEqual([j.name for j in r.live.jobs if 'late' in j.name], []); self.assertEqual([j.name for j in r.live.jobs][2:4], ['stage 1 row check', 'nominal plan'])

    def test_every_failure_ends_the_run_by_name(self):
        with mock.patch.object(StubStill, 'start', False): r = self.ends('late picture before stage 1: the robot is not at rest: wrist against the feet 0.70 / 0.20 mm/s'); self.assertEqual(r.wrist_calls, [])
        with mock.patch.object(StubStill, 'measure', lambda self: None): self.ends('late picture before stage 1: no rest measurement of the last 0.3 s')
        r = self.ends('late picture before stage 1: no wrist picture within 0.1 s', no_frame=(2,)); self.assertEqual(r.wrist_calls, [])
        r = self.ends('wrist estimate of the late picture: W refused: planted', wrist=lambda n: WristRefusal('W refused: planted')); self.assertEqual((len(r.wrist_calls), r.checked, r.live.end_kind), (1, [], 'rule'))      # no second late picture
        r = self.ends('wrist estimate of the late picture: RuntimeError: planted', wrist=lambda n: RuntimeError('planted')); self.assertEqual(r.live.end_kind, 'error')
        r = self.ends('row check of stage 1: planted wall', check=RBF.PathRefusal('planted wall', 'pair')); self.assertEqual(len(r.checked), 1)

    def test_the_name_says_which_calculation_was_late_and_gives_all_times(self):
        """One processor, the nearest end of a slot first: a slow plan is interrupted for the late estimate, so it makes the row check late, never the estimate."""
        r = self.ends('wrist estimate of the late picture: wrist estimate, late picture late: computing time 0.1', law=StubLaw(), wrist=lambda n: time.sleep(.13)); self.assertEqual((r.checked, r.live.end_kind), ([], 'rule'))
        for part in ('; computing times: nominal plan 0.0', 'slot 0.7 s, leg law table of stage 1 0.0', 'wrist estimate, late picture 0.1'): self.assertIn(part, r.c.reason)
        r = self.ends('stage 1 row check late: computing time 0.2', law=StubLaw(), check=.25); self.assertIn('computing times: nominal plan 0.0', r.c.reason); self.assertEqual([x['name'] for x in r.live.late_seen['times']], list(RL.BEFORE_STAGE_1))
        
        with self.slots(LAW_SLOT_S=.7): r = Rig(picture=self.RULE, law=StubLaw(build=.3), change=dict(plan=.3), check=.12).run()
        self.always(r); self.assertEqual(r.states[-1], 'refused'); self.assertIsNone(r.live.track); self.assertEqual((r.live.played, r.live.end_kind), ([], 'rule')); self.assertIn('because of others at the same time, slot 0.', r.c.reason)
        self.assertRegex(r.c.reason, 'stage 1 (row check )?late: .*; computing times: nominal plan 0.3')      # plan, table and row check together too slow: their slots end at the same time, so the last of them is the late one
        with self.slots(LAW_SLOT_S=.7): r = Rig(picture=self.RULE, law=StubLaw(build=.2), change=dict(plan=.3)).run(until='stage1')      # still running when the picture came: not late
        times = {x['name']: x for x in r.live.late_seen['times']}; self.assertGreater(times['leg law table of stage 1']['done_s'], .49); self.assertLess(times['wrist estimate, late picture']['done_s'], .02)

    def test_shift_and_turn_between_two_poses(self):
        """Against scipy, which the driver does not load: angles from none to half a turn, and the sign does not matter."""
        from scipy.spatial.transform import Rotation
        rng = np.random.default_rng(4); g = [.15, .05, -.01]
        for deg in (0., 1e-4, .5, 2.9, 6., 90., 179.9, -6.):
            u = rng.normal(size=3); A, M = np.eye(4), np.eye(4); A[:3, :3], A[:3, 3] = Rotation.from_rotvec(rng.normal(size=3)).as_matrix(), rng.normal(size=3) * .1
            M[:3, :3], M[:3, 3] = Rotation.from_rotvec(np.radians(deg) * u / np.linalg.norm(u)).as_matrix(), rng.normal(size=3) * .004; mm, turn = RL.part_moved(A, M @ A, g)
            self.assertAlmostEqual(turn, abs(deg), 7); self.assertAlmostEqual(turn, np.degrees(Rotation.from_matrix(M[:3, :3]).magnitude()), 7); self.assertAlmostEqual(mm, 1e3 * np.linalg.norm(M[:3, :3] @ g + M[:3, 3] - g), 9)

    def test_part_moved_too_far_since_the_first_picture(self):
        from scipy.spatial.transform import Rotation
        g = np.array([.15, .05, 0.])
        def pose(mm, deg): W = np.eye(4); W[:3, :3] = Rotation.from_rotvec([0., np.radians(deg), 0.]).as_matrix(); W[:3, 3] = g + W[:3, :3] @ (np.array([.1, 0., 0.]) - g) + [0., 0., 1e-3 * mm]; return W      # first pose: moved by .1 m in x
        for mm, deg, ok in ((4.99, 0., True), (5.01, 0., False), (0., 5.99, True), (0., 6.01, False), (4.9, 5.9, True)):
            with self.subTest(mm=mm, deg=deg):
                if ok:
                    with self.slots(): r = Rig(picture=self.RULE, bad_W=pose(mm, deg)).run(until='stage1')
                    self.assertAlmostEqual(r.live.late_seen['shift_mm'], mm, places=6); self.assertAlmostEqual(r.live.late_seen['turn_deg'], deg, places=5)
                else: r = self.ends('late picture before stage 1: part since the first picture: grip point %.2f mm (limit 5.0), turn %.2f deg (limit 6.0)' % (mm, deg), bad_W=pose(mm, deg)); self.assertEqual(r.checked, []); self.assertEqual(r.live.end_kind, 'rule')

    def test_only_the_picture_that_was_asked_for(self):
        self.ends('late picture before stage 1: no wrist picture within 0.1 s', old_frame=(2,))                                   # taken before the request
        with self.slots():                                                                                                   # delivered one tick after it was taken
            r = Rig(picture=self.RULE); take = r.live.observe
            def held_back(t, joints, leg_done, state, feed):
                if feed is not None and feed.get('wrist_depth') is not None and r.frames == 2: r.kept = dict({k: v for k, v in feed.items() if k.startswith('wrist')}); feed = {k: v for k, v in feed.items() if not k.startswith('wrist')}
                elif getattr(r, 'kept', None): feed, r.kept = dict(feed, **r.kept), None
                return take(t, joints, leg_done, state, feed)
            r.c.tick_hook = held_back; r.run()
        self.assertIn('its joints and the stand would be of different moments', r.c.reason); self.assertEqual((r.wrist_calls, r.live.played), ([], []))

    def test_time_line_with_the_real_slots(self):
        """Slot before stage 1 of 6.0 s and of 7.0 s, nothing shortened: request of the picture, row check and start of stage 1 are counted back from the END of the slot, and everything after it moves with it.
        The rig delivers a picture one tick after its request: estimate, row check and age are 1 ms off the numbers of the rule."""
        rule, seen, flow = dict(check_s=2.5, shift_mm=5., turn_deg=6.), {}, dict(W_ESTIMATE_TICKS=1000, CORRECT_TICKS=1500, CORRECT_LEG2_TICKS=1000)
        for slot in (6., 7.):
            r = Rig(law=StubLaw(), picture=rule, slots=flow, before=slot).run(t_max=20., until='correct'); jobs = {j['name']: j for j in r.live.summary()['jobs']}; t0 = jobs['nominal plan']['t_start']
            self.assertEqual({n: (round(jobs[n]['t_start'] - t0, 3), jobs[n]['slot_s']) for n in ('nominal plan', 'leg law table of stage 1', 'wrist estimate, late picture', 'stage 1 row check')},
                             {'nominal plan': (0., slot), 'leg law table of stage 1': (0., slot), 'wrist estimate, late picture': (round(slot - 3.501, 3), 1.), 'stage 1 row check': (round(slot - 2.501, 3), 2.5)})
            self.assertAlmostEqual(r.live.late_seen['t_request'] - t0, slot - 3.502, 6); self.assertAlmostEqual(r.live.stage1_start['t'] - t0, slot, 6); self.assertAlmostEqual(r.live.stage1_start['wrist_estimate_age_s'], 3.501, 6); self.assertEqual(r.live.summary()['before_stage1_s'], slot)
            seen[slot] = [round(x[0] - t0, 3) for x in r.live.events if x[1] in ('stage1', 'correct')] + [jobs['leg law table of the legs']['t_start'] - t0, jobs['wrist estimate, picture 1']['t_start'] - t0, jobs['correction, leg 1']['t_start'] - t0]
            self.assertEqual((jobs['leg law table of the legs']['slot_s'], jobs['correction, leg 1']['slot_s']), (6., 1.5))                              # the leg table of the legs keeps its own slot
            jobs = {j['name']: j for j in Rig(law=StubLaw(), slots=flow, before=slot).run(t_max=20., until='stage1').live.summary()['jobs']}      # without the late picture: all three start together
            self.assertEqual({n: (jobs[n]['t_start'] - jobs['nominal plan']['t_start'], jobs[n]['slot_s']) for n in ('nominal plan', 'leg law table of stage 1', 'stage 1 row check')}, dict.fromkeys(('nominal plan', 'leg law table of stage 1', 'stage 1 row check'), (0., slot)))
        self.assertEqual(len(seen[6.]), 5); self.assertTrue(np.allclose(np.array(seen[7.]) - seen[6.], 1., atol=1e-6), seen)

    def test_no_time_for_the_picture_is_refused_at_the_start(self):
        with self.slots(PLAN_SLOT_S=.6), self.assertRaisesRegex(ValueError, 'no time for the late picture: slot of plan and leg table 0.6 s, estimate 0.1 s, row check 0.2 s'): Rig(picture=self.RULE)
        with self.slots(PLAN_SLOT_S=.3, LAW_SLOT_S=.7):                                                                       # stage 1 waits for the leg table, too: with it there is time
            Rig(picture=self.RULE, law=StubLaw())
            with self.assertRaisesRegex(ValueError, 'slot of plan and leg table 0.3 s'): Rig(picture=self.RULE)
        real = dict(W_ESTIMATE_TICKS=1000, CORRECT_TICKS=1000, CORRECT_LEG2_TICKS=1000)
        for x, ok in ((2.5, True), (4., True), (4.7, False)):                                                                 # with the real slots: 6.0 - 1.0 - x
            with self.subTest(x), contextlib.nullcontext() if ok else self.assertRaises(ValueError): Rig(picture=dict(self.RULE, check_s=x), slots=real)

    def test_setting(self):
        good = dict(Start.GOOD)
        for v, want in (('off', None), ('2.5;5.0,6.0', dict(check_s=2.5, shift_mm=5., turn_deg=6.)), ('0.1;35,0.5', dict(check_s=.1, shift_mm=35., turn_deg=.5))): self.assertEqual(RL.start_rules(dict(good, TRIM_RUN_B_LATE_PICTURE=v))['late_picture'], want)
        for v in ('on', '1', '2.0', '2.0;5.0', '2.0;5.0,6.0;1', '2.0,5.0,6.0', '0.05;5,6', '4.1;5,6', '2;0,6', '2;35.1,6', '2;5,0', '2;5,6.01', 'nan;5,6', '2;nan,6', '2;5,inf', '-2;5,6'):
            with self.subTest(v), self.assertRaisesRegex(ValueError, 'TRIM_RUN_B_LATE_PICTURE must be'): RL.start_rules(dict(good, TRIM_RUN_B_LATE_PICTURE=v))
        for v in ('', None):
            with self.assertRaisesRegex(ValueError, 'needs TRIM_RUN_B_LATE_PICTURE'): RL.start_rules({k: x for k, x in dict(good, TRIM_RUN_B_LATE_PICTURE=v).items() if x is not None})


class OneProcessor(Case):
    """What runs at the same simulated time shares one processor, although the simulated clock stands still while the program calculates."""

    def test_pause_of_a_finished_hook_is_no_fit(self):
        """The system may interrupt the rest hook at any head picture. Before the acceptance this is computing time of the rest pose; after it the hook does nothing more, and the rest pose must not become late in the record."""
        class Slow(StubRest):
            def __call__(self, t, joints, leg_done, state, feed):
                super().__call__(t, joints, leg_done, state, feed)
                if feed is not None and feed.get('depth') is not None and self.t_gate is not None and (t == self.t_gate or getattr(self, 't', None) is not None and .2 <= t - self.t < .2015): time.sleep(.001)
        with self.short(): r = Rig(rest=Slow(), feed_extra=dict(depth=np.zeros((4, 4)), depth_t=0.)).run()
        s = r.live.summary(); accepted = next(j for j in s['jobs'] if j['name'] == RL.REST_JOB); self.assertEqual(s['state'], 'done')
        self.assertTrue(s['rest_fits']); self.assertTrue(all(t <= accepted['t_start'] + 1e-9 for t, _ in s['rest_fits']), s['rest_fits'])
        done, _ = RL.timetable(s['jobs'], s['rest_fits'], s['takeover_law']); self.assertTrue(all(d <= j['slot_s'] for j, d in zip(s['jobs'], done)))

    def test_order_and_ends(self):
        f = RL.on_one_processor
        for work, end in (([], []), ([(1., 9., 2.)], [3.]), ([(1., 9., 2.), (1., 9., 3.)], [3., 6.]), ([(1., 9., 2.), (1., 5., 3.)], [6., 4.]),      # equal ends of the slot: in the order given; otherwise the nearest first
                          ([(0., 9., 4.), (1., 2., .5)], [4.5, 1.5]), ([(0., 9., 1.), (5., 9., 1.)], [1., 6.]), ([(0., 9., 2.), (1., 9., 1.)], [2., 3.]),  # interrupted for a shorter slot; a gap; not interrupted for an equal one
                          ([(0., 9., 0.), (0., 9., 1.)], [0., 1.]), ([(5., 9., 1.), (0., float('inf'), 7.)], [6., 8.])):
            self.assertTrue(np.allclose(f(work), end), (work, f(work)))
        for place in range(3):                                                                  # no number: named, before the loop that would not end with it
            for bad in (float('nan'), None, '1', [1.]) + ((float('inf'), -float('inf')) if place != 1 else ()):
                w = [0., 9., 1.]; w[place] = bad
                with self.subTest(place=place, bad=bad), self.assertRaisesRegex(ValueError, 'without a number'): f([(0., 9., 1.), tuple(w)])
        rng = np.random.default_rng(3)
        for _ in range(200):                                                                    # the processor does nothing twice and never waits while there is work
            w = [(a, a + b, c) for a, b, c in zip(rng.uniform(0, 5, 6), rng.uniform(.1, 5, 6), rng.uniform(0, 1, 6))]; e = f(w)
            self.assertTrue(all(x - k[0] >= k[2] - 1e-6 for x, k in zip(e, w)))
            t = min(k[0] for k in w)
            for a, _, c in sorted(w): t = max(t, a) + c
            self.assertAlmostEqual(max(e), t, places=6)

    def test_table_of_a_run(self):
        rec = lambda name, t, slot, wall: dict(name=name, t_start=t, slot_s=slot, wall_s=wall)
        jobs = [rec('dock', 30.561, 4., 1.5), rec(RL.REST_JOB, 32., .1, .05), rec('a', 34.6, 6., 1.), rec('b', 34.6, 6., 2.), rec('running', 34.6, 6., None)]
        out, law = RL.timetable(jobs, [(30.6, .3), (30.7, .05), (32., .05)], (30.56, .5, .2))
        self.assertAlmostEqual(law, .2); self.assertAlmostEqual(out[1], .05); self.assertAlmostEqual(out[0], .2 - .001 + .3 + .05 + .05 + 1.5)            # law, pictures and part pose together; the last picture interrupts the part pose
        self.assertTrue(np.allclose(out[2:4], (1., 3.))); self.assertIsNone(out[4])
        self.assertAlmostEqual(RL.timetable(jobs, [(30.6, 1.6)], (30.56, .5, .2))[0][1], 30.76 + 1.6 - 32.)                                               # a slow picture makes the rest pose later
        self.assertIsNone(RL.timetable(jobs[:1], [(30.6, 9.)], None)[1])

    def test_together_over_the_slot(self):
        """Each of the three calculations before stage 1 fits into its slot, the sum does not."""
        for name, slot, a, b, c in (('leg law of stage 1: leg law table of stage 1', '0.300', .2, 0., .13), ('nominal plan', '0.400', .12, .18, .12)):      # row check, plan, leg table: the slots are 0.3, 0.4 and 0.3 s
            kw = lambda f: dict(check=f * a, change=dict(plan=f * b), law=StubLaw(build=f * c))
            for late in ('refuse', 'mark'):
                with self.short():
                    r = Rig(late=late, **kw(1.)).run()
                rec = [j.rec for j in r.live.jobs if j.rec['name'] in ('stage 1 row check', 'nominal plan', 'leg law table of stage 1')]
                self.assertTrue(all(j['wall_s'] < .28 for j in rec)); self.assertEqual(sum(j['late'] for j in rec), 1)
                if late == 'refuse':
                    self.assertRegex(r.c.reason, name + r' late: computing time 0\.[12]\d* s, done 0\.\d* s after its start because of others at the same time, slot %s s' % slot); self.assertIsNone(r.live.track); self.assertEqual(r.live.summary()['end_kind'], 'rule')
                else:
                    self.assertEqual(r.states, DOWN); self.assertIn(RL.TIME_MARK, r.c.reason)
            with self.short():
                r = Rig(**kw(.4)).run()
            self.assertEqual(r.states, DOWN, r.c.reason)

    def test_law_of_the_take_over(self):
        """Its time takes room from the estimate of the walk-end picture; a law that is itself too long is late."""
        t0 = 10.05                                                                               # feet gate and picture of the rig
        with self.short():
            r = Rig(dock=.1).run(); start = r.live.dock_job.rec['t_start']; self.assertEqual(r.states, DOWN)
            r = Rig(dock=.1, law_time=(start, .28, .25)).run(); self.assertIn('dock wrist estimate late: computing time 0.10', r.c.reason); self.assertIn('because of others at the same time', r.c.reason)
            r = Rig(dock=.1, law_time=(start - 5., .5, .25)).run(); self.assertEqual(r.states, DOWN)
            r = Rig(law_time=(start - 5., .5, .6)).run(); self.assertIn('leg law of the take-over late: computing time 0.600 s', r.c.reason); self.assertIsNone(r.live.track)


class FullTimes(Case):
    def test_time_line_with_the_real_slots(self):
        """The real constants: 6 s for plan, row check and leg table, 1.0 s from the stop to the picture, 1.0 s wrist slot, 1.0 s correction slot, 1.0 s standstill at full depth."""
        self.assertEqual((RC.RUN_SLOTS, RL.DOCK_SLOT_S), (dict(W_ESTIMATE_TICKS=1000, CORRECT_TICKS=1000, CORRECT_LEG2_TICKS=1000), 3.5)); self.assertLessEqual(RL.PLAN_SLOT_S, RBF.PLAN_TICKS / RBF.TICK_HZ)
        r = Rig(slots=RC.RUN_SLOTS).run(t_max=50.)
        self.always(r)
        at = {e[1]: e[0] for e in r.live.events}
        self.assertEqual(r.states, DOWN)
        self.assertAlmostEqual(at['stage1'] - at['plan'], RL.DOCK_SLOT_S + RL.PLAN_SLOT_S, delta=.6)      # the dock slot starts at the feet gate
        self.assertAlmostEqual(at['correct'] - at['stage1'], .2 + 1. + 1., delta=.01)
        self.assertAlmostEqual(at['entry'] - at['correct'], 1., delta=.002)
        self.assertAlmostEqual(at['correct_stop'] - at['stop_image'], .5 + 1., delta=.01)
        self.assertAlmostEqual(r.live.rest_at_stop['waited_s'], .5, delta=.002)
        self.assertAlmostEqual(at['done'] - at['correct_stop'], 1., delta=.002)
        self.assertAlmostEqual(r.out[-1][0] - at['done'], .5 + 1.0, delta=.01)
        s = r.live.summary(); self.assertEqual([p['seg'] for p in s['played']], ['stage1', 'leg1', 'leg2'])      # the record is enough to repeat the target
        for p, name in zip(s['played'], ('stage1', 'entry', 'done')):
            self.assertAlmostEqual(p['t0'], at[name], delta=.0011)
            last = next(o for o in r.out if o[0] >= p['t0'] + p['t'][-1] - 1e-9)
            self.assertLess(np.abs(np.array(p['q'][-1]) - last[4]).max(), 1e-6)
        self.assertEqual([(e['leg'], e['W'][0][3]) for e in s['estimates']], [(1, .1 + .001), (2, .1 + .002)])
        self.assertTrue(s['first_estimate'] is not None and s['rest_record']['x'] is not None and s['played'][1]['margins_mm'] and s['row_check'] is not None)


class Waits(Case):
    def test_each_picture_has_its_own_waiting_time(self):
        for a, b in ((.03, .06), (.09, .03)):
            with self.short(waits=(a, b)):
                r = Rig().run()
            at = {e[1]: e[0] for e in r.live.events}; self.assertEqual(r.states, DOWN); self.assertEqual(r.live.summary()['waits'], dict(picture_after_s=a, stop_picture_after_s=b))
            self.assertAlmostEqual(r.wrist_calls[0][0] - (at['stage1'] + .2), a, delta=.0041); self.assertAlmostEqual(r.wrist_calls[1][0] - at['stop_image'], b, delta=.0041)


class StateNames(Case):
    def test_each_new_state_is_told_once(self):
        """The names for the evaluation rows: every state once, in the tick in which it is entered; other events are not told."""
        with self.short():
            r, told = Rig(), []
            while True:
                end = r.tick()
                if r.live.conn.state == 'stage1' and len(r.live.events) == 3:
                    r.live.events.append((r.live.events[-1][0], 'another event'))
                names = r.live.new_events(); told += [(r.live.events[-1][0], n) for n in names]
                self.assertLessEqual(len(names), 2)
                if end:
                    break
        self.assertEqual([n for _, n in told], [e[1] for e in r.live.events if e[1] in RL.EVENT_STATES]); self.assertEqual([n for _, n in told], DOWN); self.assertIn('another event', [e[1] for e in r.live.events])
        self.assertEqual(r.live.new_events(), [])


class LateLeg(Case):
    def test_one_more_leg_after_the_feet_gate(self):
        """The gate had opened, picture and rest record belong to the stand before the further leg: the end by name, nothing of it is used."""
        with self.short():
            r = Rig(); update = r.c.update; at = lambda k: 100 <= k < 600 or k >= 1500
            r.c.update = lambda t, j, z, g, i, leg_done, *a: update(t, j, z, g, i, at(int(round(t * 1000))), *a)
            r.c.takeover_h, r.c._h_gate = True, lambda *a: (False, '')                      # the feet gate is open, the leg law of the take-over is not ready yet
            with contextlib.suppress(AssertionError):
                r.run(t_max=2.)
        self.assertIn('one more leg at 0.600 s, after the feet gate', r.c.reason); self.assertEqual(r.live.conn.state, 'wait_gate')

    def test_no_picture_between_two_legs(self):
        """The third leg ends, the fourth is appended one tick later: no picture in between, and after the fourth one the feet must stand flat for
        the full time again before the picture is asked for."""
        from .foot_flat import HOLD_S
        for gap in (1, 150):                          # signal of the end of the walk for 1 tick and for 150 ms, then one more leg
            with self.short():
                r = Rig(); asked, update = [], r.c.update
                done = lambda k: 100 <= k < 100 + gap or k >= 600
                r.c.update = lambda t, j, z, g, i, leg_done, *a: update(t, j, z, g, i, done(int(round(t * 1000))), *a)
                for _ in range(1000):
                    r.tick(); asked.append(r.ask)
            self.assertEqual(sum(asked), 1)
            self.assertAlmostEqual(asked.index(True) * 1e-3, .6 + HOLD_S, delta=.0021)


class Fingers(Case):
    """The fingers are held by the carry (Carry._pick_law): target and feed-forward of the end of the posture ramp, gains of the arm model. Run B replaces
    12 leg torques and 8 torques of waist roll and right arm in the torque vector, nothing else."""
    KP, KD = 10., .12                                 # motion.py, joints with "_hand_" in the name

    def carry(self, seed=0):
        import pathlib
        from types import SimpleNamespace as NS
        from . import carry, motion
        rng = np.random.default_rng(seed); arm = motion._Arm(pathlib.Path(os.environ['TRIM_ROOT']))
        c = NS(pick=NS(arm=arm), target=rng.uniform(-.3, .3, 43), ff=rng.uniform(-.05, .05, 43), grip=None, hand_trace=None, ticks=0, idx=carry.held_indices(arm.m))
        return c, (lambda j, r: carry.Carry._pick_law(c, j, r)), arm

    def test_same_hold_law_from_the_waiting_point_to_the_end(self):
        from .unloaded import sonic
        wall, seen = RBF.PathRefusal('part_wall', 'planted'), set()
        for change in (None, dict(correct1=wall), dict(correct2=wall)):
            with self.short():
                r = Rig(change=change); c, law, arm = self.carry()
                legs_at = [int(arm.m.actuator(n).id) for n in sonic.NAMES[:12]]
                names = [arm.m.joint(j).name for j in arm.motor]; hand = [i for i, n in enumerate(names) if '_hand_' in n and n.startswith('right_')]
                self.assertEqual(len(hand), 7); self.assertTrue(set(hand) <= set(c.idx.tolist())); self.assertFalse(set(hand) & (set(r.c.arm_ids.tolist()) | set(legs_at)))
                self.assertEqual(sorted(names[i] for i in r.c.arm_ids), sorted(IC.PATH_JOINTS))
                target, ff, kp, kd = c.target.copy(), c.ff.copy(), arm.kp.copy(), arm.kd.copy(); rng = np.random.default_rng(1)
                self.assertEqual((set(kp[hand]), set(kd[hand])), ({self.KP}, {self.KD}))
                while not r.tick():
                    q, dq = target[np.argsort(arm.order)] + rng.uniform(-.02, .02, 43), rng.uniform(-.1, .1, 43); tau = np.zeros(43)
                    tau[c.idx] = law(q, dq)[c.idx]                                     # the lines of the control tick of the carry, in their order
                    _, legs, arm_t, state = r.out[-1][:4]
                    if legs is not None:
                        self.assertEqual(np.shape(legs), (12,)); tau[legs_at] = legs
                        if arm_t is not None:
                            self.assertEqual(np.shape(arm_t), (8,)); tau[r.c.arm_ids] = arm_t
                    want = ff + self.KP * (target - q[arm.order]) - self.KD * dq[arm.order]
                    self.assertTrue(np.allclose(tau[hand], np.clip(want, -arm.limit, arm.limit)[hand], rtol=0, atol=1e-12), state)
                    seen.add(state)
                for have, first in ((c.target, target), (c.ff, ff), (arm.kp, kp), (arm.kd, kd)):
                    self.assertTrue(np.array_equal(have, first))
        self.assertTrue(set(DOWN) | {'refused'} <= seen, seen)

    def test_record_of_the_finger_hold(self):
        with self.short():
            for change in (0., .02):
                r = Rig(); c, _, arm = self.carry(); c.m = arm.m; c.hand_idx = np.array([i for i in c.idx if '_hand_' in arm.m.joint(arm.motor[i]).name]); target, ff = c.target.copy(), c.ff.copy()
                while not r.tick():
                    away = change if r.live.conn.state == 'stop_image' else 0.                       # away for a while and back again: still in the record
                    c.target, c.ff = target.copy(), ff.copy(); c.target[c.hand_idx[2]] -= away; c.ff[c.hand_idx[4]] += .5 * away
                    r.live.note_fingers(c)
                f = r.live.summary()['fingers']; self.assertEqual(len(f['names']), 7); self.assertTrue(all(n.startswith('right_hand_') for n in f['names'])); self.assertGreater(f['ticks'], 100)
                self.assertTrue(np.array_equal(f['target_rad'], target[c.hand_idx]) and np.array_equal(f['feed_forward_nm'], ff[c.hand_idx]))
                self.assertAlmostEqual(f['largest_target_change_rad'], change, places=9); self.assertAlmostEqual(f['largest_feed_forward_change_nm'], .5 * change, places=9)
        r.live.note_fingers(None); self.assertIn('AttributeError', r.live.summary()['fingers']['error']); r.live.note_fingers(c); self.assertEqual(list(r.live.fingers), ['error'])      # an error is noted and stays

    def test_nothing_else_writes_target_feed_forward_gains_or_finger_torques(self):
        """In the source: target and feed-forward of the carry change at the end of the posture ramp only (before the walk), gains in no module of the run,
        and after the hold law the control tick writes the torques of the legs and of run B only."""
        import ast
        from . import carry as CA
        folder = os.path.dirname(os.path.abspath(CA.__file__)); writes, tau = [], []
        def targets(n):
            out = n.targets if isinstance(n, ast.Assign) else [n.target] if isinstance(n, (ast.AugAssign, ast.AnnAssign)) else []
            for x in out:
                yield from x.elts if isinstance(x, (ast.Tuple, ast.List)) else [x]
        for name in ['carry.py', 'insert_cont.py', 'policy.py'] + sorted(x for x in os.listdir(folder) if x.startswith('run_b_') and x.endswith('.py')):
            with open(os.path.join(folder, name)) as f:
                tree = ast.parse(f.read())
            for fn in [x for x in ast.walk(tree) if isinstance(x, ast.FunctionDef)]:
                for n in ast.walk(fn):
                    for x in targets(n):
                        text = ast.unparse(x); base = x.value if isinstance(x, ast.Subscript) else x
                        if isinstance(base, ast.Attribute) and (base.attr in ('kp', 'kd') or (name == 'carry.py' and ast.unparse(base) in ('self.target', 'self.ff'))):
                            writes.append((name, fn.name, text))
                        if name == 'carry.py' and isinstance(x, ast.Subscript) and ast.unparse(base) == 'tau':
                            tau.append((fn.name, ast.unparse(x.slice)))
        self.assertEqual(sorted(writes), [('carry.py', '__init__', 'self.ff'), ('carry.py', '__init__', 'self.target'), ('carry.py', 'tick', 'self.ff'), ('carry.py', 'tick', 'self.target'),
                                               ('run_b_live.py', '__init__', 'self.kd'), ('run_b_live.py', '__init__', 'self.kp')])      # the last two: the arm law, 8 joints
        self.assertEqual(sorted(set(tau)), sorted({('tick', x) for x in ('self.idx', 'self._leg_ids', 'other', 'self._cont.arm_ids')} | {('_waist_apply', 'ids')}))   # the waist law (TRIM_WAIST_LAW=diff, default off) writes waist roll and pitch only
        with open(os.path.join(folder, 'carry.py')) as f:
            text = f.read()
        self.assertEqual(text.count('self.target, self.ff = '), 1); self.assertIn("if u >= POSTURE_S:\n                    self.target, self.ff = self._squeeze(tgt), ff\n                    self.phase = 'walk'", text)


class Values(Case):
    """Which values the driver passes on, and what the arm law returns."""
    def test_a_long_step_between_two_ticks_is_a_named_fault(self):
        """Below 2.5 ms the speed of the target is the difference over the step; from 2.5 ms on there is no speed, and the run ends by name with active laws. Before, the speed was zero without a word."""
        rows, q = np.array([0., 1.]), np.array([np.zeros(8), np.full(8, .1)])
        def moving():
            tr = RL.Track(np.zeros(8)); tr.update(0.); tr.play(0., rows, q, 'stage1'); tr.update(.001); return tr
        for dt in (1e-4, 1e-3, 2e-3, 2.49e-3): v = moving().update(.001 + dt)[1]; np.testing.assert_allclose(v, .1, atol=1e-9)
        for dt in (2.5e-3, 2.51e-3, 4e-3, 1.):
            with self.subTest(dt):
                tr = moving(); before = tr.q.copy()
                with self.assertRaisesRegex(ValueError, 'step of %.2f ms between two ticks, it has to be below 2.5 ms' % (1e3 * dt)): tr.update(.001 + dt)
                self.assertTrue(np.array_equal(tr.q, before)); self.assertTrue(np.isfinite(tr.update(.002 + dt)[1]).all())      # the next step is a normal one again
        self.assertEqual(moving().update(.001)[1].tolist(), [0.] * 8)      # the same time once more: no speed, no fault
        for left_out, ends in ((1, False), (2, True), (5, True)):      # ticks left out in the middle of leg 1: a step of 2 ms, 3 ms, 6 ms
            with self.subTest(left_out), self.short():
                r = Rig().run(until='entry'); [r.tick() for _ in range(20)]; q0 = r.live.track.q.copy(); self.assertGreater(np.abs(r.live.track.v).max(), 0.); r.k += left_out; r.tick()
                if ends:
                    self.assertEqual((r.live.conn.state, r.live.conn.reason), ('refused', 'arm target: ValueError: step of %.2f ms between two ticks, it has to be below 2.5 ms' % (1. + left_out))); self.assertTrue(np.array_equal(r.live.track.q, q0)); self.assertIsNotNone(r.out[-1][1]); self.assertIsNotNone(r.out[-1][2])
                    r.run(); self.assertEqual(r.live.end_kind, 'error'); self.assertIn('step of ', r.c.reason)
                else: self.assertNotEqual(r.live.conn.state, 'refused'); self.assertGreater(np.abs(r.live.track.v).max(), 0.)

    def test_arm_torque_formula(self):
        """feedforward + kp (target + offset + fading gap - q) + kd (target speed - rate), clipped; first torque = the applied one."""
        rng = np.random.default_rng(3); u = lambda s: rng.uniform(-s, s, 8); ff = [FF + u(1.)]
        a = RL.ArmLaw(KP, KD, LIM, lambda *s: ff[0]); row0, q, qd = Q0, Q0 + u(5e-4), u(.01)
        applied = ff[0] - KD * qd + KP * u(4e-4)
        self.assertEqual(a.start(5., row0, q, qd, (), applied), '')
        self.assertTrue(np.allclose(a.torque(5., row0, np.zeros(8), q, qd, ()), applied, atol=1e-12))
        off, gap = (applied - ff[0] + KD * qd) / KP, q - row0
        for t in (5.3, 6., 6.6, 9.):
            ff[0], qc, vc, q2, v2 = FF + u(3.), Q0 + u(.01), u(.1), Q0 + u(.01), u(.1); x = min((t - 5.) / RL.GAP_BLEND_S, 1.)
            want = ff[0] + KP * (qc + off + gap * (1 - x * x * (3 - 2 * x)) - q2) + KD * (vc - v2)
            self.assertTrue(np.allclose(a.torque(t, qc, vc, q2, v2, ()), np.clip(want, -LIM, LIM), atol=1e-12))
        self.assertTrue(np.array_equal(a.torque(9., Q0 + 1., np.zeros(8), Q0, np.zeros(8), ()), LIM))

    def test_shift_weight_and_stand_reach_the_right_place(self):
        shift = np.array([.001, -.002, .0005, .001, .002, -.003])
        with self.short():
            r = Rig(shift=shift).run()
        self.assertEqual(r.states, DOWN)
        cor = [c for c in r.planner.calls if c[0] == 'correct']
        self.assertTrue(len(cor) == 2 and all(np.array_equal(c[2], shift) for c in cor))
        self.assertEqual([round(float(c[3][0, 3]), 4) for c in cor], [.101, .102])                # each correction gets the estimate of its own picture
        self.assertEqual({round(float(W[0, 3]), 4) for W in r.W_seen}, {.1})                      # the part weight stays with the first one
        self.assertEqual((len(r.anchors), r.anchors[0][0]['x']), (1, -.49))

    def test_stand_is_tied_to_the_tick_of_the_rest_record(self):
        """Gate and rest record come before the take-over (the build of the take-over law): joints and attitude are those of the record."""
        with self.short():
            r = Rig(); r.c.wrist_req_done, tau = True, np.full(12, 2.)
            for k in range(400):
                t, j, a = k * 1e-3, np.full(43, k * 1e-5), np.array([1., k * 1e-6, 0., 0.])
                f = dict(t=t, imu=a, joints=j)
                if k == 1:
                    f.update(wrist_depth=np.ones((2, 2)), wrist_t=t, wrist_joints=j)
                r.live.observe(t, j, True, None, f)
                if k >= 300:
                    r.live.step(t, j, np.zeros(43), np.zeros(3), a, tau, tau, FF)
        self.assertEqual(r.live.conn.state, 'plan')
        self.assertTrue(np.allclose(r.anchors[0][1], 50e-5, atol=1e-12) and abs(r.anchors[0][2][1] - 50e-6) < 1e-12)

    def test_leg_torques_stay_inside_the_motor_limits(self):
        """Path law with finite but far too large torques: applied are the limits (200 N m here), on both sides."""
        with self.short():
            r = Rig(law=StubLaw(fail_at=.1, give=np.r_[np.full(6, 500.), np.full(6, -500.)])).run(until='correct')
        self.assertTrue(np.array_equal(r.out[-1][1], np.r_[np.full(6, 200.), np.full(6, -200.)]))

    def test_offset_of_a_corrected_path_leaves_without_a_jump(self):
        t, q = rows(Q0 + .03 + .0004, np.full(8, .02), .2, .3)
        with self.short():
            r = Rig(change=dict(correct1=dict(path=dict(t=t, q=q, stop_row=20)), correct2=RBF.PathRefusal('planted rule', None))).run()
        i = [o[3] for o in r.out].index('entry')
        a = np.array([o[4] for o in r.out[i - 2:i + 60]])
        self.assertLess(np.abs(np.diff(a, axis=0))[:6].max(), 5e-5)
        self.assertTrue(np.allclose(r.live.track.q, Q0 + .0504, atol=1e-9))

    def test_picture_nobody_asked_for_is_not_the_dock_picture(self):
        with self.short():
            r = Rig(early=True).run()
        self.assertEqual(r.states, DOWN)
        self.assertIn('wrist picture of 0.000 s not used', r.live.events[0][1])
        self.assertGreater(r.live.jobs[0].t, 0.)


class Refusals(Case):
    P = RBF.PathRefusal('planted rule', ('part', 'wall'))

    def test_rest(self):
        for st in ('not_measured', 'start_failed', 'feeder_error'):
            r = self.refused('rest pose: ' + st, ['rest'], rest=StubRest(st)); self.assertEqual(r.live.end_kind, 'rule' if st == 'not_measured' else 'error')
        for st, why, name, kind in (('no_leg_load', 'both feet below 50 N in 1 blocks, normal is 0', 'leg load: no position at the gate: both feet below 50 N in 1 blocks, normal is 0', 'rule'),      # designed refusal, no error of the program
                                    ('start_failed', 'leg load: 1 commands not usable, normal is 0', 'rest pose: start_failed; leg load: 1 commands not usable, normal is 0', 'error')):
            missing = StubRest(st); missing.why = lambda why=why: why; r = self.refused(name, ['rest'], rest=missing); self.assertEqual(r.live.end_kind, kind)
        self.refused('rest pose missing', ['rest'], rest=StubRest('never'))
        self.refused('rest record outside its window', ['rest'], rest=StubRest(record_t=99.))
        self.refused('observation error: RuntimeError: planted rest error', rest=StubRest('raise'))

    def test_dock_estimate(self):
        self.refused('no wrist picture at the feet gate', ['rest', 'plan'], no_frame=(1,))
        self.refused('wrist estimate of the dock picture: planted', ['rest', 'plan'], dock=WristRefusal('planted'))
        self.refused('dock wrist estimate late: computing time', ['rest', 'plan'], dock=.35)
        for bad in (None, np.eye(3), np.full((4, 4), np.nan), np.nan, np.diag([1., 1., 1., 2.])):
            r = Rig(); r.live.p['dock_fit'] = lambda *a, bad=bad: bad
            with self.short():
                r.run()
            self.assertIn('wrist estimate of the dock picture: ValueError: result: no finite 4x4 pose', r.c.reason)

    def test_dock_picture_only_in_the_time_of_the_gate(self):
        for late_ms, ok in ((0, True), (1, False)):
            with self.short():
                r = Rig(rest=StubRest('never')); j = np.zeros(43); k0 = 10; tp = (k0 + RL.tick(RL.FRAME_WAIT_S) + late_ms) * 1e-3
                r.live.p['rest'].gate_t, r.live.p['rest'].cont = (lambda: k0 * 1e-3), r.c
                r.live.observe(tp, j, True, None, dict(t=tp, imu=np.array([1., 0., 0., 0.]), joints=j, wrist_depth=np.ones((2, 2)), wrist_t=tp, wrist_joints=j))
            self.assertEqual(r.live.dock_job is not None, ok)

    def test_rest_record_without_its_joints(self):
        with self.short():
            r = Rig(); obs = r.live.observe
            def observe(*a):
                obs(*a); r.live.rest_seen = None
            r.c.tick_hook = observe
            r.run()
        self.always(r); self.assertIn('rest pose: encoders and attitude of its tick missing', r.c.reason); self.assertEqual(r.states, ['rest', 'refused'])

    def test_plan(self):
        self.refused('planted rule', ['rest', 'plan'], change=dict(plan=self.P))
        self.refused('nominal plan late: computing time', ['rest', 'plan'], change=dict(plan=.45))
        self.refused('no valid pelvis_pos', ['rest', 'plan'], change=dict(plan=dict(pelvis_pos=None)))

    def test_arm_start(self):
        self.refused('measured joints 1.50 mrad from row 0', ['rest', 'plan'], err=1.5e-3)
        self.refused('command minus state 0.60 mrad', ['rest', 'plan'], arm0=FF + KP * 6e-4)
        self.refused('not finite', ['rest', 'plan'], arm0=np.full(8, np.nan))
        r = Rig(); r.live.p['stage1']['q'][10] = np.nan
        with self.short():
            r.run()
        self.always(r); self.assertIn('stage 1: rows invalid', r.c.reason); self.assertIsNone(r.live.track)

    def test_stage_1_waits_for_its_leg_table(self):
        """The table has its own slot; when it is longer than that of the plan, the arm starts at its end."""
        law = StubLaw(); law.grip_moved = .0087
        with self.short(LAW_SLOT_S=.7):
            r = Rig(law=law).run(until='stage1')
        job = next(j.rec for j in r.live.jobs if j.rec['name'] == 'leg law table of stage 1')
        self.assertAlmostEqual(next(e[0] for e in r.live.events if e[1] == 'stage1') - job['t_start'], .7, delta=.0021)
        self.assertIn('fingers of the grip moved 8.7 mrad since the leg table was made', [e[1] for e in r.live.events])      # in the record of the run

    def test_row_check_of_stage_1(self):
        self.refused('row check of stage 1: stage 1 row check late: computing time', ['rest', 'plan'], check=.35)
        r = self.refused('row check of stage 1: stage 1 at the measured stand: part_wall 4.0 mm', ['rest', 'plan'],
                         check=RBF.PathRefusal('stage 1 at the measured stand: part_wall 4.0 mm', ('part', 'wall')))
        self.assertIsNone(r.live.track)                                          # the arm was never started

    def test_leg_law_jobs(self):
        for kw, text in ((dict(build=.35), 'leg law table of stage 1 late: computing time'), (dict(build=ValueError('planted')), 'leg law of stage 1: ValueError: planted'),
                         (dict(start=RuntimeError('take-over check failed')), 'leg law of stage 1: RuntimeError: take-over check failed')):
            r = self.refused(text, ['rest', 'plan'], law=StubLaw(**kw))
            self.assertIsNone(r.live.track)                                       # the arm was never started
        self.refused('leg law table of the legs late: computing time', DOWN[:3], law=StubLaw(legs=.35))
        self.refused('leg law table of the legs: ValueError: planted', DOWN[:3], law=StubLaw(legs=ValueError('planted')))
        with mock.patch.dict(SHORT, LAW_SLOT_S=1.5):
            self.refused('leg law table of the legs: its slot has not ended', DOWN[:4], law=StubLaw())

    def test_arm_feedforward(self):
        for bad in (ZeroDivisionError('planted'), np.full(8, np.nan), np.zeros(3)):
            r = self.refused('arm feedforward: ', DOWN[:3], ff=bad)               # always(): the arm torque is finite at every tick
            self.assertLess(np.abs(np.diff([o[2] for o in r.out if o[2] is not None], axis=0)).max(), 5.)

    def test_arm_feedforward_that_reuses_its_array(self):
        with self.short():
            r = Rig(); buf = np.empty(8)
            def ff(*a):
                buf[:] = np.nan if r.live.track is not None and r.live.track.clock > .1 else FF
                return buf
            r.live.p['feedforward'] = ff
            r.run()
        self.always(r); self.assertIn('arm feedforward: ValueError', r.c.reason)

    def test_arm_target(self):
        with self.short():
            r = Rig().run(until='stage1')
            for _ in range(100):
                r.tick()
            r.live.track.q_rows[:] = np.nan; q = r.live.track.q.copy(); r.run()
        self.always(r); self.assertIn('FAILED: run B refused by name: arm target: ', r.c.reason)
        self.assertTrue(np.array_equal(r.live.track.q, q))

    def test_leg_torque(self):
        for bad in (np.full(12, np.nan), np.zeros(12), np.ones(11)):
            r = self.refused('path law: ValueError: torque: not 12 finite values, or all zero', DOWN[:3], law=StubLaw(fail_at=.1, give=bad))
            self.assertTrue(np.allclose(r.out[-1][1], 2., atol=1e-6))
            r = self.refused('take-over law: not 12 finite values, or all zero', DOWN[:3], takeover=bad)
            self.assertTrue(np.allclose(r.out[-1][1], 2.))

    def test_error_inside_the_take_over_law(self):
        """Planted in the law itself, in front of the torque limits: inf must not become the largest torque."""
        inf = np.full(12, 2.); inf[3] = np.inf
        for bad in (inf, np.full(12, np.nan), np.ones(11), ValueError('planted')):
            for law in (None, StubLaw()):
                r = self.refused('take-over law: not 12 finite values, or all zero', law=law, bal=(.75, bad))
                self.assertIsNotNone(r.live.track)
                self.assertLess(max(np.abs(o[1]).max() for o in r.out if o[1] is not None), 5.01)      # path law of the stub: 5 N m
                self.assertIsNotNone(r.c.run_b_law_error)
        r = self.refused('take-over law: not 12 finite values, or all zero', ['rest'], bal=(0., inf))
        self.assertTrue(np.allclose(r.out[-1][1], 1.5), 'the last applied torque goes on')

    def test_error_at_the_start_of_the_path_law(self):
        class Bad(StubLaw):
            def start(self, *a): raise RuntimeError('planted start')
        r = self.refused('leg law of stage 1: RuntimeError: planted start', ['rest', 'plan'], law=Bad())
        self.assertIsNone(r.live.track)

    def test_refusal_before_the_target_update_has_no_notch(self):
        """Hook error while the arm moves: the target speed goes to zero over the ramp, never to zero and back."""
        for st, clock in (('stage1', .1), ('entry', .1)):
            with self.short():
                r = Rig().run(until=st)
                while r.live.track.clock < clock:
                    r.tick()
                r.feed_extra = dict(truth=1); r.run()
            self.always(r)
            self.assertIn('FAILED: run B refused by name: observation error', r.c.reason)
            v = np.diff([o[4][0] for o in r.out if o[4] is not None]) / 1e-3
            self.assertLess(np.abs(np.diff(v)).max(), .06)                         # the 10 ms rows alone give .04; a notch would give .2

    def test_refusal_on_the_way_back(self):
        live = [None]

        def guard(t, s, tau, q):
            if live[0].live.conn.state == 'back_out' and live[0].live.track.mode == 'back':
                live[0].feed_extra = dict(truth=1)
            return live[0].live.conn.state == 'entry' and live[0].live.track.clock > .1
        for mode in ('back', 'ramp'):                 # during the way back, and already in the ramp in front of it
            with self.short():
                r = Rig(guard=guard); live[0] = r
                r.run(until='back_out')
                if mode == 'ramp':
                    r.feed_extra = dict(truth=1)
                r.run()
            self.always(r)
            t_ref = next(e[0] for e in r.live.events if e[1] == 'refused')
            held = np.array([o[4] for o in r.out if o[4] is not None and o[0] >= t_ref + RL.STOP_RAMP_S + .002])
            self.assertEqual(np.abs(np.diff(held, axis=0)).max(), 0.)
            self.assertGreater(np.abs(held[-1] - Q0 - .03).max(), 1e-4)            # it stays where it is, not at the waiting point

    def test_picture_at_the_waiting_point(self):
        r = self.refused('W refused at the image', DOWN[:3], wrist=lambda n: WristRefusal('planted'))
        self.assertEqual(len(r.wrist_calls), 2)                                        # exactly one more picture
        self.assertIn('last wrist estimate: planted', r.c.reason)
        self.refused('last wrist estimate: ValueError: result: no finite 4x4 pose', DOWN[:3], bad_W=np.full((4, 4), np.nan))
        r = self.refused('wrist estimate, picture 1 late: computing time', DOWN[:3], wrist=lambda n: time.sleep(.15))
        self.assertEqual(len(r.wrist_calls), 1)                                        # late is not a reason for one more picture
        self.refused('W refused at the image', DOWN[:3], no_frame=(2, 3))
        self.refused('base_shift of this image', DOWN[:3], shift=np.full(6, np.nan))

    def test_correction_leg_1(self):
        w = DOWN[:4]
        self.refused('planted rule', w, change=dict(correct1=self.P))
        self.refused('correction, leg 1 late: computing time', w, change=dict(correct1=.15))
        self.refused('drift rule (leg 1): part_y- free distance', w + ['stage1', 'correct'], change=dict(correct1=dict(margins_mm=dict(StubPlanner.margins, **{'part_y-': 5.}))))
        t, q = rows(Q0 + .03 + .0006, np.zeros(8), .2, .3)
        self.refused('starts 0.60 mrad from the held target', w, change=dict(correct1=dict(path=dict(t=t, q=q, stop_row=20))))
        self.refused('rows invalid', w, change=dict(correct1=dict(path=dict(t=t, q=q * np.nan, stop_row=20))))
        t, q = rows(Q0 + .03, np.full(8, .02), .2, .3)
        for n in (0, len(t)):
            self.refused('stop_row %d of %d rows' % (n, len(t)), w, change=dict(correct1=dict(path=dict(t=t, q=q, stop_row=n))))
        self.refused('stop_row is reached 0.250 s after the estimate, the planner says 0.3', w, change=dict(correct1=dict(path=dict(t=t, q=q, stop_row=15))))

    def test_finished_result_for_other_inputs(self):
        with self.short():
            r = Rig().run(until='correct')
            j = r.live.job; j.args = (j.args[0], [1.] * 6) + j.args[2:]
            r.run()
        self.assertIn('calculated for other inputs', r.c.reason)

    def test_unfinished_result_is_never_waited_for(self):
        """A job that never ends (no executor thread): refused at the slot end, also with late='mark'."""
        class Never:
            def submit(self, fn, *a):
                if a[0].__name__ != 'correct':
                    fn(*a)
        for late in ('refuse', 'mark'):
            r = self.refused('correction, leg 1 late: not finished', DOWN[:4], pool=Never(), late=late)
            self.assertNotIn(RL.TIME_MARK, r.c.reason)

    def test_leg_2_stops_by_name_at_the_stop(self):
        p = 'run B stopped by name in the slot; fingers not opened by the program; whether the part is held was not measured; NOT released, NOT placed (at the 0.20 m stop): '
        self.refused('drift rule (leg 2): part_y- free distance', DOWN[:7] + ['stop_image', 'correct_stop'], p,      # after one new picture
                     change=dict(correct2=dict(margins_mm=dict(StubPlanner.margins, **{'part_y-': 5.}))))
        self.refused('planted rule', DOWN[:7], p, change=dict(correct2=self.P))
        r = self.refused('W refused at the stop image', DOWN[:6], p, wrist=lambda n: WristRefusal('planted') if n > 1 else None)
        self.assertEqual(len(r.wrist_calls), 3)
        self.assertTrue(np.allclose(r.live.track.q, Q0 + .05, atol=1e-9), 'the part stays at the stop')
        t, q = rows(Q0 + .05, np.full(8, .02), .2, .3)
        self.refused('corrected path of leg 2: rows invalid', DOWN[:7], change=dict(correct2=dict(path=dict(t=t, q=q[:-1], stop_row=20))))
        self.refused('corrected path of leg 2 starts 0.60 mrad', DOWN[:7], p, change=dict(correct2=dict(path=dict(t=t, q=q + 6e-4, stop_row=20))))

    def test_held_part_in_front_of_the_name_of_the_planner(self):
        """The body in the planner's model is called part_S15 whatever is held. An end text with this name says first what is held; the start of the text stays, the evaluation reads it. With the part of S15, or without the name, nothing is added."""
        both, first = RBF.PathRefusal('own_links', ('part_S15', 'torso_link')), 'held part: part_S13; planner model: '
        for change, begin in ((dict(correct1=both), 'FAILED: run B refused by name: '), (dict(correct2=both), 'run B stopped by name in the slot; %s (at the 0.20 m stop): ' % RL.HOLD_SAID), (dict(plan=both), 'FAILED: run B refused by name: ')):
            ends = {}
            for held in ('part_S13', 'part_S15', None):
                with self.short(): r = Rig(change=change); r.live.held = held; r.run()
                self.always(r); ends[held] = r.c.reason; self.assertEqual(r.live.summary()['held_part'], held); self.assertIn('part_S15', r.live.conn.reason)
            self.assertEqual(ends['part_S15'], ends[None]); self.assertTrue(ends[None].startswith(begin) and 'held part' not in ends[None], ends); self.assertEqual(ends['part_S13'], begin + first + ends[None][len(begin):])
        with self.short(): r = Rig(change=dict(correct1=self.P)); r.live.held = 'part_S13'; r.run()
        self.assertNotIn('held part', r.c.reason)
        self.assertEqual([RL.held_part(x) for x in RL.SOURCES], ['part_S13', 'part_S15'])
        for x in ('S14', 'S16', 'S01', 'S25', 'D01', 'part_S13', 's13', '', None, 13):
            with self.assertRaisesRegex(ValueError, 'built for the part of S13 or S15'): RL.held_part(x)

    def test_second_picture_only_at_rest(self):
        p = 'run B stopped by name'
        with self.short():
            r = Rig(still=.05).run()
        self.assertEqual(r.states, DOWN); self.assertAlmostEqual(r.live.rest_at_stop['waited_s'], .05, delta=.0011)
        r = self.refused('not at rest for the second picture 0.08 s after the stop: wrist against the feet 0.60 / 0.10 mm/s, mean gyro 0.010 deg/s', DOWN[:6], p, still=None)
        self.assertEqual(len(r.wrist_calls), 1)                                        # no picture was asked for
        self.refused('second picture 0.030 s after the stop, leg 1 is planned for 0.020 s', DOWN[:6], p, change=dict(correct1=dict(picture_max_s=.02)))

    def test_refused_correction_gets_one_new_picture(self):
        """A rule that depends on the part pose: one new picture and one new correction, then the end by name. Other refusals end at once."""
        AGAIN = DOWN[:7] + ['stop_image', 'correct_stop']
        near = dict(margins_mm=dict.fromkeys(RBF.MARGIN_KEYS, 5.5))
        for first, name in ((RBF.PathRefusal('leg 2 starts at the stop', 'planted'), 'leg 2 starts at the stop (planted)'), (RBF.PathRefusal('grasp_contact', 'planted'), 'grasp_contact (planted)'), (near, 'part_y+ free distance 2.50 mm')):
            with self.short():
                r = Rig(change=dict(correct2=[first, {}])).run()                             # the second correction is accepted
            self.always(r); self.assertEqual(r.states, AGAIN + ['done']); self.assertEqual((len(r.wrist_calls), len(r.planner.calls)), (3, 4))
            self.assertNotIn('refused', r.c.reason)
            a, b = r.planner.calls[2:]; self.assertGreater(b[4], a[4] + .2); self.assertEqual(b[3][0, 3], .1 + .003)      # its own picture, estimate and time
            r = self.refused(name, AGAIN, 'run B stopped by name in the slot; ' + RL.HOLD_SAID, change=dict(correct2=first))
            for x in ('after the one new picture', 'first refusal of leg 2: '):
                self.assertIn(x, r.c.reason)
            r = self.refused(name, DOWN[:7], 'run B stopped by name in the slot', change=dict(correct2=first), wrist=lambda n: WristRefusal('x') if n == 2 else None)
            self.assertEqual(len(r.wrist_calls), 3)                                            # the refused estimate was the one repetition
        for rule in ('path solve', 'missing input', 'waist roll not wired'):
            self.assertEqual(len(self.refused(rule, DOWN[:7], 'run B stopped by name', change=dict(correct2=RBF.PathRefusal(rule, 'planted'))).wrist_calls), 2)
            self.assertEqual(len(self.refused(rule, DOWN[:4], change=dict(correct1=RBF.PathRefusal(rule, 'planted'))).wrist_calls), 1)

    def test_refused_correction_at_the_waiting_point_gets_one_new_picture(self):
        AGAIN = DOWN[:4] + ['stage1', 'correct']
        for first, name in ((RBF.PathRefusal('grasp_contact', 'planted'), 'grasp_contact (planted)'), (RBF.PathRefusal('correction outside the slot', 'planted'), 'correction outside the slot (planted)'), (dict(margins_mm=dict.fromkeys(RBF.MARGIN_KEYS, 5.5)), 'part_y+ free distance 2.50 mm')):
            with self.short():
                r = Rig(change=dict(correct1=[first, {}]), law=StubLaw()).run()
            self.always(r); self.assertEqual(r.states, AGAIN + DOWN[4:]); self.assertEqual((len(r.wrist_calls), len(r.planner.calls)), (3, 4))
            a, b = r.planner.calls[1:3]; self.assertEqual((a[1], b[1], b[3][0, 3]), (1, 1, .1 + .002)); self.assertGreater(b[4], a[4] + .2)
            r = self.refused(name, AGAIN, change=dict(correct1=first))
            for x in ('after the one new picture', 'first refusal of leg 1: '):
                self.assertIn(x, r.c.reason)
            r = self.refused(name, DOWN[:4], change=dict(correct1=first), wrist=lambda n: WristRefusal('x') if n == 1 else None)
            self.assertEqual(len(r.wrist_calls), 2)
        with self.short():                                                                     # one new picture at each place; the end names the leg that was refused
            r = Rig(change=dict(correct1=[first, {}], correct2=RBF.PathRefusal('grasp_contact', 'planted'))).run()
        self.assertEqual(r.states, AGAIN + DOWN[4:7] + ['stop_image', 'correct_stop', 'refused']); self.assertEqual(len(r.wrist_calls), 4)
        self.assertNotIn('first refusal of leg 1', r.c.reason)

    def test_stage_1_waits_for_the_slot_of_its_row_check(self):
        with self.short(CHECK_SLOT_S=.7):
            r = Rig().run(until='stage1')
        job = next(j.rec for j in r.live.jobs if j.rec['name'] == 'stage 1 row check')
        self.assertAlmostEqual(next(e[0] for e in r.live.events if e[1] == 'stage1') - job['t_start'], .7, delta=.0021)

    def test_time_of_the_new_picture_and_end_of_the_standstill(self):
        """Counted from the stop: picture at 0.05 s, refusal at 0.25 s, new picture at once. The plan of leg 1 covers longest + 0.2 s, the run ends after 0.5 s."""
        R = RBF.PathRefusal('part_wall', 'planted')
        for longest, pictures, end in ((None, 3, .5), (1., 3, .5), (.27, 3, .47), (.2, 2, .4), (.055, 2, .27)):
            with self.short(waits=(.03, .05)):
                r = Rig(change=dict(correct1=dict(picture_max_s=longest), correct2=R)).run()
            self.always(r); self.assertEqual(len(r.wrist_calls), pictures, longest); self.assertIn('stopped by name in the slot', r.c.reason)
            self.assertAlmostEqual(r.out[-1][0] - r.live.t_rest_arm, end, delta=.0041, msg=str(longest))
            if pictures == 2:
                self.assertIn('leg 1 is planned for %.3f s at the most; first refusal of leg 2: ' % longest, r.c.reason)
        for bad in (np.nan, -1., 'x'):
            self.refused('is not a time', DOWN[:4], change=dict(correct1=dict(picture_max_s=bad)))

    def test_computing_time_of_the_rest_pose(self):
        """The fit of the head pictures runs one after the other. What is not finished in the slot after the last one makes the rest pose late."""
        class Rest(StubRest):
            slow = {}
            def __call__(self, t, *a):
                super().__call__(t, *a)
                if self.t_gate is not None:
                    time.sleep(self.slow.get(round(1e3 * (t - self.t_gate)), 0.))
        for slow, late, name in (({10: .02, 50: .001}, 'refuse', None), ({10: .15}, 'refuse', 'late'), ({50: .06}, 'refuse', 'late'), ({50: .06}, 'mark', 'mark')):
            rest = Rest(); rest.slow = slow
            with self.short():
                r = Rig(rest=rest, late=late, feed_extra=dict(depth=np.ones((2, 2)))).run()
            job = r.live.rest_job; self.assertTrue(any(j is job for j in r.live.jobs))
            if name == 'late':
                self.assertEqual(r.states, ['rest', 'refused']); self.assertRegex(r.c.reason, r'rest pose: rest pose .* late: computing time 0\.')
            else:
                self.assertEqual(r.states, DOWN); self.assertEqual(RL.TIME_MARK in r.c.reason, name == 'mark')
                plan = next(e[0] for e in r.live.events if e[1] == 'plan'); self.assertAlmostEqual(plan - rest.t, .03, delta=.0021)      # used only after the slot

    def test_new_picture_at_the_stop_with_the_real_rest_rule_and_times(self):
        """Nothing replaced but planner and sensors: the rest rule has measured on during the correction, so the new picture is asked for at once."""
        from .run_b_parts import StandStill
        self.assertEqual((RL.STOP_STAND_S, RL.HOLD_MIN_S, RL.HOLD_AFTER_S, RL.END_HOLD_S, RL.STOP_PICTURE_LATEST_S), (5., .5, 3., 1., 1.49))
        wall = RBF.PathRefusal('part_wall', 'planted'); real = RC.RUN_SLOTS
        for second, longest, end in (({}, 3.6, None), (wall, 3.6, 5.01), (wall, 2.6, 5.01), (wall, 2.4, 4.4)):
            r = Rig(slots=real, change=dict(correct1=dict(picture_max_s=longest), correct2=[wall, second])); r.live.p['still'] = StandStill(MODEL)
            r.run(t_max=60.); self.always(r); L = r.live
            if longest > 2.5:
                self.assertEqual((r.states, len(r.wrist_calls)), (DOWN[:7] + ['stop_image', 'correct_stop'] + (['refused'] if end else ['done']), 3), r.c.reason)
                self.assertAlmostEqual(r.wrist_calls[2][0] - r.wrist_calls[1][0], 2., delta=.005)      # one estimate and one correction later
            else:
                self.assertEqual(len(r.wrist_calls), 2); self.assertIn('leg 1 is planned for 2.400 s at the most', r.c.reason)
            if end:
                self.assertAlmostEqual(r.out[-1][0] - next(o[0] for o in r.out if o[3] == 'stop_image'), end, delta=.012)
                self.assertGreater(r.out[-1][0] - L.hold_from, .499)

    def test_each_attempt_has_its_own_values(self):
        """Second picture at the same place: its own time, base shift, waist roll and start pose; nothing of the refused attempt is used again."""
        wall = RBF.PathRefusal('part_wall', 'planted')
        with self.short(), mock.patch.object(Rig, 'roll_at_stop', staticmethod(lambda n: 1e-4 * n)):
            r = Rig(change=dict(correct1=[wall, {}], correct2=[wall, {}]), shift=lambda n: np.full(6, 1e-4 * n)).run()
        self.assertEqual(r.live.conn.state, 'done'); f, calls = r.live.conn.flow, r.planner.calls[1:]
        self.assertEqual([c[1] for c in calls], [1, 1, 2, 2])
        self.assertEqual([round(c[2][0], 6) for c in calls], [0., .0001, .0002, .0003]); self.assertEqual([round(c[3][0, 3], 6) for c in calls], [.101, .102, .103, .104])
        self.assertEqual([round(last[0, 3], 6) for _, last in r.wrist_calls], [.1, .1, .102, .102])               # start pose: the last one whose correction was accepted
        self.assertEqual([None if c[5] is None else round(c[5][8] - r.posture[HELD], 6) for c in calls], [None, None, 2e-4, 3e-4])
        self.assertEqual([round(c[7]['joints']['waist_roll_joint'] - r.posture[HELD], 6) for c in calls], [0., 0., 2e-4, 3e-4]); self.assertEqual([c[7]['t'] for c in calls], [tp for tp, _ in r.wrist_calls])      # joints of its own picture
        for (tp, _), c in zip(r.wrist_calls, calls):
            self.assertAlmostEqual(c[4] - tp, .1, delta=1e-6)                                    # end of the estimate slot of this picture
            self.assertAlmostEqual(c[6] - c[4], .1, delta=.0101)
        self.assertEqual((f.t_picture, f.t_stop_picture), (r.wrist_calls[1][0], r.wrist_calls[3][0])); self.assertEqual((f.t_image, f.t_stop_image), (calls[1][4], calls[3][4]))

    def test_second_attempt_waits_for_rest_until_the_plan_ends(self):
        """After a refused estimate or correction the first limit of the wait has passed; a robot that comes to rest a little later still gets its picture."""
        wall = RBF.PathRefusal('part_wall', 'planted')
        class Still(StubStill):                       # moves again from 0.10 to 0.45 s after the stop
            def measure(self): w = self.live().rest_ticks(); return dict(super().measure() or dict(wrist_mm_s=[1., 1.], gyro_deg_s=.2), ok=not .1 <= w < .45)
        for kw, name in ((dict(change=dict(correct1=dict(picture_max_s=.6), correct2=[wall, {}])), 'done'), (dict(change=dict(correct1=dict(picture_max_s=.6)), wrist=lambda n: WristRefusal('x') if n == 2 else None), 'done'),
                         (dict(change=dict(correct1=dict(picture_max_s=.4), correct2=[wall, {}])), 'refused')):
            with self.short(waits=(.03, .05), STOP_PICTURE_LATEST_S=.09):
                r = Rig(**kw); r.live.p['still'] = Still(lambda r=r: r); r.run()
            self.assertEqual(r.live.conn.state, name, r.c.reason); self.assertEqual(len(r.wrist_calls), 3 if name == 'done' else 2)
        self.assertIn('not at rest for the second picture 0.398 s after the stop', r.c.reason.replace('0.40 s', '0.398 s'))

    def test_error_in_the_rest_rule(self):
        for where, text in (('plan', 'rest rule before stage 1'), ('stop_image', 'rest rule at the 0.20 m stop')):
            with self.short():
                r = Rig(); add = r.live.p['still'].add
                def bad(*a):
                    if r.live.conn.state == where: raise RuntimeError('planted')
                    return add(*a)
                r.live.p['still'].add = bad; r.run()
            self.always(r); self.assertIn(text + ': RuntimeError: planted', r.c.reason); self.assertTrue(r.c.reason.startswith('FAILED: run B refused by name'))

    def test_late_leg_law_of_the_take_over(self):
        """Built by the continuation in a slot of its own (0.5 s). Late: refused by name with the hold; in the mechanism test the end carries the mark."""
        r = self.refused('leg law of the take-over late: wall 0.8 s', [], law_late='wall 0.8 s'); self.assertIsNone(r.live.track); self.assertEqual(r.live.summary()['takeover_late'], 'wall 0.8 s')
        with self.short():
            r = Rig(law_late='wall 0.8 s', late='mark').run()
        self.assertEqual(r.states, DOWN); self.assertIn(RL.TIME_MARK, r.c.reason)

    # ---- time of a corrected leg: what run_b_planner.correct says about it (leg_time), and a leg that lasts longer
    TIME = dict(leg=1, planned_s=.2, first_s=.15, asked_s=.2, returned_s=.2, calls=2, acceleration_first=.819, acceleration=.46, limit=.8)
    LINE = 'leg 1 lengthened from 0.15 to 0.20 s: acceleration limit (planned 0.20 s; 0.819 rad/s2 for the reaction of the arm, now 0.460, limit 0.80; 2 calls of the planner)'

    def leg_run(self, planner=StubPlanner, **kw):
        with self.short(), mock.patch(__name__ + '.StubPlanner', planner): return Rig(**kw).run()

    @staticmethod
    def times_of(run): return [{k: v for k, v in y.items() if k not in ('t_asked', 't_start')} for y in run.live.summary()['leg_times']]

    @staticmethod
    def lines_of(run): return [e[1] for e in run.live.events if 'lengthened' in e[1]]

    @staticmethod
    def longer_by(leg, s):
        class Longer(StubPlanner):                     # this leg lasts s seconds longer than that of the stand-in, with all its times
            def correct(self, paths, base_shift, W, t_image, leg=1, q_now=None, t_start=None, posture=None):
                out = super().correct(paths, base_shift, W, t_image, leg, q_now, t_start, posture)
                if leg == self.which: t, q = rows(paths['q'] if leg == 1 else q_now[:8], np.full(8, .02), .2 + s, .3); out.update(t_to_stop_s=out['t_to_stop_s'] + s, t_to_stop_end_s=out['t_to_stop_end_s'] + s, path=dict(out['path'], t=t, q=q, stop_row=int(round(100 * (.2 + s))), lean_rows=np.full(len(q), out['path']['lean_rows'][0])))
                return out
            which = leg
        return Longer

    def test_time_of_a_leg_is_recorded(self):
        """One entry per correction, before any rule of the flow; the line only when the planner was asked again."""
        two = dict(self.TIME, leg=2, calls=1); run = self.leg_run(change=dict(correct1=dict(leg_time=self.TIME), correct2=dict(leg_time=two))); u = run.live.summary(); have = u['leg_times']
        self.assertEqual((run.states, self.times_of(run), self.lines_of(run)), (DOWN, [self.TIME, two], [self.LINE])); self.assertEqual([round(y['t_start'], 3) for y in have], [round(p['t0'], 3) for p in u['played'][1:]])
        self.assertTrue(all(e['t_picture'] < y['t_asked'] < y['t_start'] for e, y in zip(u['estimates'], have))); self.assertEqual(next(e[0] for e in run.live.events if 'lengthened' in e[1]), round(have[0]['t_start'], 3))

    def test_time_of_a_leg_that_is_not_played(self):
        """Refused by the planner side, refused by the drift rule because the longer leg needs more room, or too late: the record has the time in every case, the line stands there when a longer time came back."""
        none = dict(self.TIME, returned_s=None, acceleration=None); no = RBF.PathRefusal('acceleration limit', 'x'); no.leg_time = none
        run = self.leg_run(change=dict(correct1=no)); self.assertIn('acceleration limit', run.c.reason); self.assertEqual((run.states[-1], self.times_of(run), self.lines_of(run)), ('refused', [none], []))
        run = self.leg_run(change=dict(correct1=dict(margins_mm={k: 2. for k in RBF.MARGIN_KEYS}, leg_time=self.TIME))); n = len(run.live.summary()['estimates']); self.assertIn('free distance', run.c.reason); self.assertEqual((run.states[-1], self.times_of(run), self.lines_of(run)), ('refused', [self.TIME] * n, [self.LINE] * n))
        class TooLate(StubPlanner):
            def correct(planner, *a, **k): time.sleep(.15); return dict(super().correct(*a, **k), leg_time=self.TIME)
        run = self.leg_run(TooLate); self.assertIn('late', run.c.reason); self.assertEqual((run.states[-1], self.times_of(run), self.lines_of(run)), ('refused', [self.TIME], [self.LINE]))

    def test_longer_leg_that_breaks_a_distance(self):
        """It has the name of this rule, so there is one new picture and one new correction, as for this rule without a longer leg; the record has both corrections."""
        none = dict(self.TIME, returned_s=None, acceleration=None); wall = RBF.PathRefusal('part_wall', 'x'); wall.leg_time = none
        run = self.leg_run(change=dict(correct1=[wall, dict(leg_time=self.TIME)])); self.assertEqual((run.states[-1], self.times_of(run), [e['leg'] for e in run.live.summary()['estimates']]), ('done', [none, self.TIME], [1, 1, 2]), run.c.reason)
        run = self.leg_run(change=dict(correct1=[wall, wall])); self.assertIn('part_wall', run.c.reason); self.assertEqual((run.states[-1], self.times_of(run)), ('refused', [none, none]))

    def test_everything_after_a_longer_leg_comes_later(self):
        """A leg 1 that lasts .3 s longer: states, row 0 of leg 2, picture 2 and the end come .3 s later, nothing goes by the time of the shorter leg; what was before its start stays."""
        seen = []
        for planner in (StubPlanner, self.longer_by(1, .3)):
            run = self.leg_run(planner); u = run.live.summary(); start = next(p['t0'] for p in u['played'] if p['seg'] == 'leg1'); self.assertEqual(run.states, DOWN, run.c.reason)
            seen.append([(e[1], e[0] - start) for e in run.live.events] + [('row 0 of ' + p['seg'], p['t0'] - start) for p in u['played']] + [('picture %d' % e['leg'], e['t_picture'] - start) for e in u['estimates']] + [('end', run.out[-1][0] - start)])
        self.assertEqual([n for n, _ in seen[0]], [n for n, _ in seen[1]]); later = {n for n, t in seen[0] if t > 1e-6}; self.assertTrue({'stop_image', 'row 0 of leg2', 'picture 2', 'done', 'end'} <= later, later)
        for (n, a), (_, b) in zip(*seen): self.assertAlmostEqual(b - a, .3 if a > 1e-6 else 0., delta=.0021, msg=n)

    def test_time_limit_counts_the_longer_leg(self):
        """The run without a longer leg fits into the time limit, the one with a leg 2 that lasts .3 s longer does not."""
        end = {}
        for name, planner in (('short', StubPlanner), ('long', self.longer_by(2, .3))): run = self.leg_run(planner, cap=90.); self.assertEqual(run.states[-1], 'done', run.c.reason); end[name] = run.out[-1][0] - run.live.t0
        self.assertAlmostEqual(end['long'] - end['short'], .3, delta=.02); cap = (end['short'] + end['long']) / 2
        run = self.leg_run(cap=cap); self.assertEqual(run.states[-1], 'done', run.c.reason); run = self.leg_run(self.longer_by(2, .3), cap=cap); self.assertEqual(run.states[-1], 'refused'); self.assertIn('time limit', run.c.reason)

    def test_error_and_rule_are_told_apart_in_the_record(self):
        """end_kind of the record: a named limit is a rule, an exception of the program is an error wherever it comes up, and its type is in the text. The evaluation lets only a rule pass as a named end."""
        from .run_b_wrist import WristError, refusal
        from .run_b_parts import StandLost
        def kind(text, want, t_max=12., **kw):
            with self.subTest(text, **{k: str(v) for k, v in kw.items() if k in ('change', 'dock', 'check')}), self.short() if t_max == 12. else contextlib.nullcontext():
                r = Rig(**kw).run(t_max=t_max); self.assertIn(text, r.c.reason); self.assertEqual((r.live.summary()['state'], r.live.summary()['end_kind']), ('refused', want), r.c.reason)
        with self.short(): s = Rig().run().live.summary(); self.assertIsNone(s['end_kind']); self.assertIsNone(s['leg_law'])
        law = StubLaw(); law.record = lambda: dict(forces='off', largest_nm=dict(stage1=None, leg1=None, leg2=None))                      # what the leg law says about its setting goes into the log
        with self.short(): self.assertEqual(Rig(law=law).run().live.summary()['leg_law'], dict(forces='off', largest_nm=dict(stage1=None, leg1=None, leg2=None)))
        for n in (1, 2):                                                                                       # the law says of one corrected leg that it is too short: this leg does not start
            asked, law = [], StubLaw(); law.leg_high = lambda seg, length: asked.append((seg, length)) or ('too short: planted' if seg == 'leg%d' % n else '')
            with self.short(): r = Rig(law=law).run(); x = r.live.summary(); self.assertIn('leg %d not started: too short: planted' % n, r.c.reason); self.assertEqual((x['state'], x['end_kind'], [p['seg'] for p in x['played']]), ('refused', 'rule', ['stage1', 'leg1'][:n]))
            self.assertEqual([a[0] for a in asked], ['leg1', 'leg2'][:n]); self.assertTrue(all(abs(a[1] - w) < 1e-9 for a, w in zip(asked, (.2, .5))), asked)
        high = 'forces of the planned movement: leg torque 0.360 Nm at 1.2 s, limit 0.35 Nm'      # a table above its limit is an orderly refusal, any other fault in making it an error
        kind('leg law of stage 1: ' + high, 'rule', law=StubLaw(build=RBF.RuleRefusal(high))); kind('leg law table of the legs: ' + high, 'rule', law=StubLaw(legs=RBF.RuleRefusal(high))); kind('ValueError: forces of the planned movement: leg torque not finite', 'error', law=StubLaw(build=ValueError('forces of the planned movement: leg torque not finite')))
        self.assertEqual(s['processors'], sorted(os.sched_getaffinity(0))); json.dumps(s['processors']); self.assertEqual((s['numpy_huge_pages'], s['nice']), (False, os.nice(0)))
        kind('W refused: planted', 'rule', dock=refusal('planted')); kind('leg law of the take-over late: wall 0.8 s', 'rule', law_late='wall 0.8 s'); kind('nominal plan late: computing time', 'rule', change=dict(plan=.45))
        kind('fingers moved: planted', 'rule', law=StubLaw(start=StandLost('fingers moved: planted'))); kind('leg law table of stage 1 late', 'rule', law=StubLaw(build=.35)); kind('leg law table of the legs late', 'rule', law=StubLaw(legs=.35))
        kind('planted rule', 'rule', change=dict(plan=self.P)); kind('stage 1 at the measured stand: x', 'rule', check=RBF.PathRefusal('stage 1 at the measured stand: x', ('part', 'wall'))); kind('time limit: 1 s after the take-over', 'rule', cap=1.)
        kind('last wrist estimate: planted', 'rule', wrist=lambda n: WristRefusal('planted')); kind('no time for one more picture', 'rule', slots=RC.RUN_SLOTS, wrist=lambda n: WristRefusal('planted') if n > 1 else None, t_max=50.)
        ix = IndexError('list index out of range')
        for kw in (dict(dock=ix), dict(check=ix), dict(change=dict(plan=ix)), dict(change=dict(correct1=ix)), dict(change=dict(correct2=ix)), dict(wrist=lambda n: ix), dict(wrist=lambda n: ix if n > 1 else None), dict(law=StubLaw(build=ix)), dict(law=StubLaw(start=ix)), dict(law=StubLaw(legs=ix))):
            kind('IndexError: list index out of range', 'error', **kw)
        kind('W refused: walk_end failed: IndexError: x', 'error', dock=refusal('walk_end failed: IndexError: x')); self.assertIsInstance(refusal('waiting_point failed: KeyError: x'), WristError); self.assertIsInstance(refusal('picture failed: x'), WristRefusal)
        kind('no time for one more picture', 'error', slots=RC.RUN_SLOTS, wrist=lambda n: ix if n > 1 else None, t_max=50.)
        kind('observation error: RuntimeError: planted rest error', 'error', rest=StubRest('raise'))
        kind('missing input (t_start)', 'error', change=dict(correct1=RBF.PathRefusal('missing input', 't_start'))); kind('missing input (posture)', 'error', change=dict(plan=RBF.PathRefusal('missing input', 'posture')))      # the planner names wrong inputs like a rule
        plan, correct = StubPlanner.plan, StubPlanner.correct
        def result(f, drop=None, **new):
            return lambda self, *a, **k: {x: v for x, v in dict(f(self, *a, **k), **new).items() if x != drop}
        for text, broken in (('result without a path', dict(correct=result(correct, 'path'))), ('margins_mm is not a dict', dict(correct=result(correct, margins_mm=[1, 2]))), ('distance missing or not a number', dict(correct=result(correct, margins_mm={}))),
                             ('stop times not finite', dict(correct=result(correct, t_to_stop_s=float('nan')))), ('no planning_ticks', dict(correct=result(correct, 'planning_ticks'))), ("'x' is not a time", dict(correct=result(correct, picture_max_s='x'))),
                             ('result without a path', dict(correct=lambda self, *a, **k: None)), ('no valid pelvis_pos', dict(plan=result(plan, pelvis_pos=[float('nan')] * 3))), ('no planning_ticks', dict(plan=result(plan, 'planning_ticks')))):
            with mock.patch.multiple(StubPlanner, **broken): kind(text, 'error')

    def test_failed_fit_stays_in_the_record(self):
        """An error at the first picture is not covered by a good second one, nor by a refusal by rule after it."""
        ix = IndexError('list index out of range')
        for wrist, state, end, n in ((lambda k: ix if k == 1 else None, 'done', None, 1), (lambda k: ix if k == 1 else WristRefusal('planted'), 'refused', 'error', 1), (lambda k: WristRefusal('planted') if k == 1 else None, 'done', None, 0), (lambda k: WristRefusal('planted'), 'refused', 'rule', 0)):
            with self.short(): s = Rig(wrist=wrist).run().live.summary()
            self.assertEqual((s['state'], s['end_kind'], len(s['errors'])), (state, end, n)); self.assertTrue(all('IndexError' in e[1] for e in s['errors']))
        with self.short(): s = Rig(no_frame=(2,)).run().live.summary()
        self.assertEqual(len(s['errors']), 1); self.assertIn('no wrist picture within', s['errors'][0][1])

    def test_a_record_that_cannot_be_written_does_not_take_the_log_with_it(self):
        with self.short(), tempfile.TemporaryDirectory() as folder, mock.patch.object(IC, 'balance_record', lambda c: None):
            for bad in (False, True):
                r = Rig(); r.c.log_file = os.path.join(folder, '%s.json' % bad); real = r.live.summary
                if bad:
                    r.live.summary = lambda real=real: dict(real(), rest_at_stop=np.zeros(3))
                r.run()
                with open(r.c.log_file) as f:
                    log = json.load(f)
                self.assertEqual(log['reason'], r.c.reason); self.assertEqual('error' in log['run_b'], bad); self.assertEqual('played' in log['run_b'], not bad)

    def test_wrist_pictures_are_written_behind_the_log(self):
        """At the end of the run: log first, then the file with the pictures. A picture file that cannot be written is a line in the log text; the log itself and the end of the run stay."""
        from .run_b_wrist import keep_picture, picture_checksum
        with self.short(), tempfile.TemporaryDirectory() as top, mock.patch.object(IC, 'balance_record', lambda c: None):
            for bad in (False, True):
                folder = os.path.join(top, str(bad)); lines = []                                              # the folder does not exist before the end of the run
                r = Rig(); r.c.log_file = os.path.join(folder, 'insert_log.json'); say = r.c.log; r.c.log = lambda s, say=say: (lines.append(s), say(s)); real = r.live.save_pictures
                for k in (1, 2): keep_picture(r.live.shots, 'later', np.full((3, 4), k, np.float32), np.arange(43.), float(k))

                def save(where, bad=bad, real=real, log=r.c.log_file):
                    self.assertGreater(os.path.getsize(log), 0)
                    if bad: raise OSError('planted: disk full')
                    return real(where)
                r.live.save_pictures = save; r.run(); self.assertEqual(r.states, DOWN)
                with open(r.c.log_file) as f: kept = json.load(f)['run_b']['wrist_pictures']
                self.assertEqual([x['t_picture'] for x in kept], [1., 2.]); self.assertEqual(any('run_b_pictures.npz not written: OSError: planted: disk full' in s for s in lines), bad)
                p = os.path.join(folder, 'run_b_pictures.npz'); self.assertEqual(os.path.isfile(p), not bad)
                if not bad:
                    with np.load(p) as z: self.assertEqual([picture_checksum(z['depth_%d' % i], z['joints_%d' % i]) for i in (0, 1)], [x['sha256'] for x in kept])

    def test_row_0_on_time(self):
        """A correction that is taken up later than its slot is refused for both legs."""
        real = RL.SlotJob.ready
        for leg, extra, ok in ((1, .009, True), (1, .012, False), (2, .009, True), (2, .012, False)):
            late = lambda j, t: real(j, t - extra) if j.rec['name'] == 'correction, leg %d' % leg else real(j, t)
            with self.short(), mock.patch.object(RL.SlotJob, 'ready', late):
                r = Rig().run()
            self.assertEqual(r.live.conn.state == 'done', ok, (leg, extra, r.c.reason))
            if not ok:
                self.assertIn('row 0 of leg %d comes 0.012 s after the end of its slot' % leg, r.c.reason)

    def test_an_error_behind_the_stop_is_a_failure(self):
        """Only decisions of planner and estimate are 'stopped by name'; an error in leg 2 says FAILED (default of refused())."""
        self.refused('path law: ValueError', DOWN, law=StubLaw(fail_at=0., fail_seg='leg2'))

    def test_no_second_picture_when_its_time_is_over(self):
        """Real slots: a second estimate at the stop would come after the planned standstill, so the first refusal ends the run with its reason."""
        r = Rig(slots=RC.RUN_SLOTS, wrist=lambda n: WristRefusal('planted') if n > 1 else None).run(t_max=50.)
        self.always(r)
        self.assertEqual((r.states, len(r.wrist_calls)), (DOWN[:6] + ['refused'], 2))
        for x in ('run B stopped by name', 'no time for one more picture', 'last wrist estimate: planted'):
            self.assertIn(x, r.c.reason)

    def test_time_for_a_second_picture_is_counted_to_the_tick(self):
        """Request in the next tick, picture one tick later: a slot of 1233 ticks still fits into the standstill, 1234 does not
        (2.5 s = 0.03 s before the first picture + 2 slots + the ticks of the requests)."""
        n = {}
        for slot in (1233, 1234):
            with self.short():
                r = Rig(slots=dict(W_ESTIMATE_TICKS=slot, CORRECT_TICKS=100, CORRECT_LEG2_TICKS=100), wrist=lambda k: WristRefusal('planted') if k == 2 else None).run(t_max=20.)
            self.always(r); n[slot] = (len(r.wrist_calls), r.states[-1])
        self.assertEqual(n, {1233: (3, 'done'), 1234: (2, 'refused')})

    def test_end_text_names_no_old_estimate(self):
        with self.short():
            r = Rig(wrist=lambda n: WristRefusal('planted') if n == 1 else None, no_frame=(4, 5)).run()
        self.assertEqual(r.states, DOWN[:6] + ['refused'])
        self.assertNotIn('last wrist estimate', r.c.reason)

    def test_late_estimate_and_missing_stand_at_the_stop(self):
        p = 'run B stopped by name'
        self.refused('wrist estimate, picture 2 late: computing time', DOWN[:6], p, wrist=lambda n: time.sleep(.15) if n == 2 else None)
        with self.short():
            r = Rig().run(until='stop_image'); r.live.p['base_shift'] = lambda *a: np.full(6, np.nan); r.run()
        self.always(r); self.assertIn('base_shift of the stop image', r.c.reason); self.assertTrue(r.c.reason.startswith(p), r.c.reason)

    def test_guard(self):
        at = lambda st, c: (lambda t, s, tau, q: live[0].conn.state == st and live[0].track.clock > c)
        live = [None]
        real = Rig.run

        def run(rig, *a, **k):
            live[0] = rig.live
            return real(rig, *a, **k)
        with mock.patch.object(Rig, 'run', run):
            self.refused('guard alarm', DOWN[:3], guard=at('stage1', .1))
            self.refused('guard alarm', DOWN[:5] + ['back_out'] + DOWN[2:5], guard=at('entry', .1))             # the second alarm ends the run
            self.refused('guard alarm', DOWN, guard=at('done', .1))
            for n in (3, 5, 6):                                                                                      # standing: correct, stop_image, correct_stop
                self.refused('guard alarm', DOWN[:n + 1], guard=at(DOWN[n], .1))
            self.refused('guard error: ZeroDivisionError', DOWN[:3], guard=lambda *a: 1 / 0)

    def test_leg_law_error_gives_the_legs_back_without_a_step(self):
        r = self.refused('path law: ValueError: planted law error', DOWN[:3], law=StubLaw(fail_at=.15))
        legs = np.array([o[1] for o in r.out if o[1] is not None])
        self.assertLess(np.abs(np.diff(legs[1:], axis=0)).max(), .15)
        self.assertTrue(np.allclose(legs[-1], 2., atol=1e-6), 'the take-over law drives the legs again')

    def test_time_limit(self):
        self.refused('time limit', cap=.3)
        r = self.refused('time limit', cap=.9)
        self.assertEqual(r.live.refused_in, 'stage1')                                  # while the arm moves

    def test_errors_in_the_parts(self):
        for part, st in (('base_anchor', 'plan'), ('plan_state', 'plan')):
            r = Rig(); r.live.p[part] = lambda *a: 1 / 0
            with self.short():
                r.run()
            self.always(r); self.assertIn('FAILED: run B refused by name: driver error in state %s: ZeroDivisionError' % st, r.c.reason)

    def test_driver_error(self):
        with self.short():
            r = Rig().run(until='stage1')
            r.live.p['base_shift'] = lambda *a: 1 / 0
            r.run()
        self.always(r)
        self.assertIn('driver error in state stage1: ZeroDivisionError', r.c.reason)


END = {1: 'FAILED: run B refused by name', 2: 'run B stopped by name in the slot'}


class Posture(Case):
    """What the planner calculates with, against the robot at the moment when the arm starts."""
    def joint(self, n): return int(MODEL.joint(n).qposadr[0]) - 7

    def test_every_joint_has_a_limit(self):
        names = set(RP.posture_of(MODEL, np.zeros(43))); self.assertEqual(len(names), 43 - 8)
        groups = {n: RL.joint_group(n) for n in names}; self.assertEqual(set(groups.values()), set(RL.MOVED_RAD)); self.assertNotIn(None, groups.values())
        self.assertEqual(sorted(n for n, g in groups.items() if g == 'waist'), ['waist_pitch_joint', 'waist_roll_joint']); self.assertEqual({n for n in groups if groups[n] == 'left'}, {n for n in names if n.startswith('left_') and not any(k in n for k in ('hip', 'knee', 'ankle'))})

    def test_correction_gets_the_joints_of_the_picture_tick(self):
        """Waist pitch sinks between plan and picture 1 and again on the way in: each correction gets the value of its picture, not one of the plan."""
        k = self.joint('waist_pitch_joint')
        with self.short(), mock.patch.object(Rig, 'moved', {('stage1', .1): (k, .0047), ('entry', .1): (k, .0035)}):
            r = Rig().run()
        self.assertEqual(r.live.conn.state, 'done'); self.assertEqual([round(c[7]['joints']['waist_pitch_joint'], 6) for c in r.planner.calls[1:]], [.0047, .0082])
        self.assertEqual([round(e['posture']['joints']['waist_pitch_joint'], 6) for e in r.live.summary()['estimates']], [.0047, .0082]); self.assertEqual([e['posture']['t'] for e in r.live.estimates], [tp for tp, _ in r.wrist_calls])

    def test_robot_moved_between_picture_and_start(self):
        for n, limit in (('waist_pitch_joint', 1e-3), ('waist_roll_joint', 1e-3), ('left_elbow_joint', 1e-3), ('left_hand_thumb_1_joint', 1e-3), ('left_knee_joint', 5e-3), ('right_hand_index_0_joint', 5e-3)):
            for state, leg, before in (('correct', 1, DOWN[:4]), ('correct_stop', 2, DOWN[:7])):
                with mock.patch.object(Rig, 'moved', {(state, .02): (self.joint(n), 1.05 * limit)}):
                    self.refused('leg %d not started: the robot does not stand as the planner took it: %s %.2f mrad (limit %.1f)' % (leg, n, 1050 * limit, 1e3 * limit), before, prefix=END[leg])
                with self.short(), mock.patch.object(Rig, 'moved', {(state, .02): (self.joint(n), -.95 * limit)}): self.assertEqual(Rig().run().live.conn.state, 'done')

    def test_planner_calculated_with_another_joint(self):
        """The fault of run r2, planted in the planner itself: its result names a waist pitch that is 8 mrad (leg 2) or 4.7 mrad (leg 1) off."""
        for off, change, before, leg in ((.008, 'correct2', DOWN[:7], 2), (.0047, 'correct1', DOWN[:4], 1)):
            class Old(StubPlanner):
                def correct(self, *a, leg=1, base=StubPlanner, **k):
                    self.used = {'waist_pitch_joint': k['posture']['joints']['waist_pitch_joint'] - off} if 'correct%d' % leg == change else {}; return base.correct(self, *a, leg=leg, **k)
            with mock.patch.object(sys.modules[__name__], 'StubPlanner', Old): self.refused('leg %d not started: the robot does not stand as the planner took it: waist_pitch_joint %.2f mrad (limit 1.0)' % (leg, 1e3 * off), before, prefix=END[leg])

    def test_pelvis(self):
        for mm, deg, bad in ((.95, 0., False), (1.05, 0., True), (0., .19, False), (0., .21, True), (np.nan, 0., True)):
            now = np.array([mm * 1e-3, 0., 0., 0., np.radians(deg), 0.]); p = RP.posture_of(MODEL, np.zeros(43)); text = RL.moved_since(dict(posture=p, lean_rows=[0.]), p, now); self.assertEqual(bool(text), bad); self.assertEqual('pelvis' in text, bad)

    def test_result_without_the_joints_it_used(self):
        p = RP.posture_of(MODEL, np.zeros(43)); short = {n: v for n, v in p.items() if n != 'left_knee_joint'}
        for path in (dict(posture={}, lean_rows=[0.]), dict(posture=short, lean_rows=[0.])):
            with self.assertRaisesRegex(ValueError, 'does not name the joints'): RL.moved_since(path, p, np.zeros(6))
        self.assertIn('waist_pitch_joint', RL.moved_since(dict(posture=dict(p, waist_pitch_joint=np.nan), lean_rows=[0.]), p, np.zeros(6))); self.assertIn('waist_roll_joint', RL.moved_since(dict(posture=p, lean_rows=[np.nan]), p, np.zeros(6)))
        with self.assertRaisesRegex(ValueError, 'a joint without a limit: neck'): RL.moved_since(dict(posture=dict(p, neck=0.), lean_rows=[0.]), dict(p, neck=0.), np.zeros(6))
        t, q = rows(Q0 + .03, np.full(8, .02), .2, .3)
        self.refused('does not name the joints', DOWN[:4], prefix='FAILED', change=dict(correct1=dict(path=dict(t=t, q=q, stop_row=20, posture={}))))

    def test_picture_of_an_earlier_tick(self):
        """Joints and body pose are read at this tick; a picture that was taken earlier does not belong to them."""
        with mock.patch.object(Rig, 'one_tick_old', (2,)):
            r = self.refused('its joints and the body pose would be of different moments', DOWN[:3], prefix='FAILED')
        self.assertEqual(r.planner.calls[1:], [])

    def test_body_motion_in_the_rule(self):
        """1 mm of room above the rule without body motion: passes with 0.5 mm, is refused with 3.0 mm, for part and hand."""
        need = RBF.PART_OFFSET_MM + 2. + 2. * 5.
        for key in ('part_z-', 'hand'):
            d = need + 1. if key != 'hand' else RBF.HAND_OFFSET_MM + RBF.HAND_ERR_MM + 1.
            for body, ok in ((.5, True), (3., False)):
                with self.short(), mock.patch.dict(WAITS, drift=dict(WAITS['drift'], body_mm=(NO_BODY, (body, 1e-6, 1e-6)))):
                    margins = dict(StubPlanner.margins, **{key: d}); same = dict(margins_mm=margins, t_to_stop_s=.3, t_to_stop_end_s=5. - .1)
                    r = Rig(change=dict(correct2=[same, same])).run()
                self.assertEqual(r.live.conn.state == 'done', ok, (key, body, r.c.reason)); self.assertEqual(r.live.summary()['drift_rule'], dict(a_mm=2., b_mm_s=2., body_mm=(NO_BODY, (body, 1e-6, 1e-6)), lag_mm=NO_BODY))
                if not ok: self.assertIn('+ 3.00 mm body motion', r.c.reason)


    part = staticmethod(lambda **kw: dict({'part_z-': 0., 'part_y-': 0., 'part_y+': 0.}, **{'part_' + k: v for k, v in kw.items()}))

    def test_shift_before_row_0_against_the_reserve(self):
        """Body motion of a side is allowed for once, from the picture on. What the part has moved before row 0 beyond it must fit into the reserve of the drift rule on that side; each side and leg alone."""
        drift = dict(a_mm=1.5, b_mm_s=2., body_mm=((1.6, .5, .5), (2.3, .3, 1.7)), lag_mm=(.6, .1, .8)); words = ('the shelf', 'the divider', 'the opposite wall')
        def flow(leg, side, reserve=.8, longest=None):
            f = RBF.RunBFlow(None, None, drift=drift); need = {k: RBF.PART_OFFSET_MM + 1.5 + 2. * (f.w_ticks / RBF.TICK_HZ + 4.5) + drift['body_mm'][leg - 1][i] + drift['lag_mm'][i] for i, k in enumerate(RBF.SIDES)}
            f.correct_result = dict(margins_mm=dict({k: need[k] + (reserve if k == side else 5.) for k in RBF.SIDES}, hand=60.), t_to_stop_s=2., t_to_stop_end_s=4.5, picture_max_s=longest); f.stop_image_due = 50.
            self.assertEqual(f._drift_rule(f.correct_result, leg), (True, '')); return f
        for leg in (1, 2):
            for i, side in enumerate(RBF.SIDES):
                body = drift['body_mm'][leg - 1][i]; shift = lambda v: dict(dict.fromkeys(RBF.SIDES, 0.), **{side: v})
                for v, left in ((0., .8), (-3., .8), (body, .8), (body + .3, .5), (body + .79, .01), (body + .81, -.01), (float('nan'), None), (float('inf'), None)):
                    with self.subTest(leg=leg, side=side, v=v):
                        room, why = flow(leg, side).moved_before_row_0(leg, shift(v)); self.assertAlmostEqual(room['reserve_mm'][side], .8, places=6); self.assertAlmostEqual(room['body_mm'][side], body)
                        if left is not None: self.assertAlmostEqual(room['left_mm'][side], left, places=6)
                        if left is not None and left > 0.: self.assertEqual(why, '')
                        else: self.assertIn('towards %s' % words[i], why); self.assertIn('reserve of the drift rule 0.80 mm', why)
        for leg, k, v, longest, want, why in ((1, 'part_z-', 1.6 + .4, 2., 1.8, ''), (1, 'part_z-', 1.6, 2., 2., ''), (1, 'part_y-', .5 + .4, 2., 2., ''), (2, 'part_z-', 2.3 + .4, 2., 2., ''), (1, 'part_z-', 1.6 + .4, .1, -.1, 'no time is left for the picture at the stop')):      # the wait at the stop: only the smallest side, only leg 1
            f = flow(leg, 'part_z-', longest=longest); f.correct_result['margins_mm'].update({'part_y-': 40., 'part_y+': 40.}); f._drift_rule(f.correct_result, leg); got = f.moved_before_row_0(leg, dict(dict.fromkeys(RBF.SIDES, 0.), **{k: v}))[1]
            self.assertEqual(got, why); self.assertAlmostEqual(f.correct_result['picture_max_s'], want, places=6); self.assertAlmostEqual(f.stop_image_due, 50. + want - longest, places=6)

    def test_shift_before_row_0_in_the_run(self):
        """0.95 mm towards the divider, 0.1 mm allowed for: with 0.8 mm of reserve in leg 2 the run ends by name before row 0, with 0.9 mm it goes on. The values by side are in the log and in the record."""
        drift = dict(WAITS['drift'], body_mm=(NO_BODY, (1e-6, .1, 1e-6))); need = RBF.PART_OFFSET_MM + 2. + 2. * 5. + .1 + NO_BODY[1]
        for reserve, end in ((.8, 'refused'), (.9, 'done')):
            same = dict(margins_mm=dict(StubPlanner.margins, **{'part_y-': need + reserve}), t_to_stop_s=.3, t_to_stop_end_s=5. - .1); lines = []
            with self.short(), mock.patch.dict(WAITS, drift=drift), mock.patch.object(Rig, 'part_moved', self.part(**{'y-': .95})): r = Rig(change=dict(correct2=[same, same])); r.live.log = lines.append; r.run()
            self.assertEqual(r.live.conn.state, end, r.c.reason); self.always(r); x = r.live.summary()['moved_before_row_0'][1]; self.assertEqual((x['leg'], x['part_mm']['part_y-'], x['body_mm']['part_y-']), (2, .95, .1)); self.assertAlmostEqual(x['reserve_mm']['part_y-'], reserve, places=6); self.assertAlmostEqual(x['left_mm']['part_y-'], reserve - .85, places=6)
            if end == 'refused': self.assertIn('leg 2 not started: the robot does not stand as the planner took it: part 0.95 mm towards the divider, 0.85 mm more than the body motion allowed for, reserve of the drift rule 0.80 mm', r.c.reason); self.assertEqual(r.live.summary()['end_kind'], 'rule')
            told = [y for y in lines if ': leg 2, part since its picture towards shelf / divider / opposite wall 0.00 / 0.95 / 0.00 mm; body motion allowed for 0.00 / 0.10 / 0.00; reserve of the drift rule ' in y]; self.assertEqual(len(told), 1, lines); self.assertIn(' / %.2f / ' % reserve, told[0].split('left')[0].split('rule')[1])

    def test_shift_of_the_part_and_joints_of_the_path(self):
        """Each side of the part alone at 1.05 mm and a path joint 0.31 mrad from its command refuse leg 1 by name; 0.95 mm and 0.29 mrad pass, and the log names what was measured. The setting makes the limit smaller."""
        for side, word in (('z-', 'the shelf'), ('y-', 'the divider'), ('y+', 'the opposite wall')):
            with mock.patch.object(Rig, 'part_moved', self.part(**{side: 1.05})):
                self.refused('leg 1 not started: the robot does not stand as the planner took it: part 1.05 mm towards %s (limit 1.0)' % word, DOWN[:4], prefix=END[1])
            with self.short(), mock.patch.object(Rig, 'part_moved', self.part(**{side: .95})): r = Rig().run()
            self.assertEqual(r.live.conn.state, 'done'); got = r.live.summary()['moved_before_row_0']; self.assertEqual([x['leg'] for x in got], [1, 2]); self.assertEqual([x['part_mm']['part_' + side] for x in got], [.95, .95])
        with self.short(), mock.patch.object(Rig, 'part_moved', self.part(**{'z-': .95})):
            r = Rig(); r.live.p['part_mm'] = .9; r.run(); self.assertIn('part 0.95 mm towards the shelf (limit 0.9)', r.c.reason); self.assertEqual(r.live.summary()['part_limit_mm'], .9)
        with self.short(): r = Rig(err=2.9e-4).run(); self.assertEqual(r.live.conn.state, 'done', r.c.reason); self.assertAlmostEqual(r.live.moved_parts[0]['arm_mrad'], .29, places=6)
        self.refused('leg 1 not started: the robot does not stand as the planner took it: joint of the path 0.31 mrad from its command (limit 0.3)', DOWN[:4], prefix=END[1], err=3.1e-4)
        for bad in (self.part(**{'z-': np.nan}), {'part_z-': 0.}):
            if len(bad) == 3: self.assertIn('part nan mm', RL.part_and_arm_moved(bad, 0., 1.))
            else:
                with self.assertRaisesRegex(ValueError, 'three sides'): RL.part_and_arm_moved(bad, 0., 1.)
        self.assertIn('joint of the path nan', RL.part_and_arm_moved(self.part(), np.nan, 1.))


class NoTruth(Case):
    def test_a_field_outside_the_input_list_ends_the_run(self):
        for name in ('truth', 'qpos', 'part_pose', 'pelvis_pos', 'digit_force'):
            self.refused('fields that are not in the input list: ' + name, feed_extra={name: np.zeros(7)})

    def test_truth_and_state_channel_of_the_continuation_are_never_read(self):
        """insert['truth'] and insert['state'] raise when called (Rig): a complete run down reads neither."""
        with self.short():
            r = Rig(law=StubLaw(), guard=lambda *a: False).run()
        self.assertEqual(r.states, DOWN)

    def test_no_simulator_name_in_the_driver(self):
        """No identifier or key of the driver names a simulator field (texts in docstrings and in the input list are not code)."""
        bad = ('truth', 'digit_force', 'carry_eval', 'contactforce', 'contact_force', 'qpos', 'qvel', 'xpos', 'xquat', 'xmat', 'mujoco', 'mjdata', 'part_pos', 'evaluation', 'trajectory')
        with open(RL.__file__) as f:
            tree = ast.parse(f.read())
        docs = {id(n.body[0].value) for n in ast.walk(tree) if isinstance(n, (ast.Module, ast.ClassDef, ast.FunctionDef)) and n.body
                and isinstance(n.body[0], ast.Expr) and isinstance(n.body[0].value, ast.Constant)}
        used = [getattr(n, 'id', None) or getattr(n, 'attr', None) or getattr(n, 'arg', None) or (n.value if isinstance(n, ast.Constant) and id(n) not in docs else None)
                or ' '.join(a.name for a in getattr(n, 'names', []) if hasattr(a, 'name')) for n in ast.walk(tree)]
        hits = [u for u in used if isinstance(u, str) and any(b in u.lower() for b in bad)]
        self.assertEqual(hits, [])


class Off(Case):
    def test_left_arm_term_in_the_log_of_a_run(self):
        """The setting that the parts bring stands in the log of the run; against a registration that says off the settings differ."""
        for on, differ in ((True, 'left_arm_term: log True, registration False'), (False, '')):
            with self.subTest(on), self.short():
                r = Rig(); r.live.p['left_arm_term'] = on; s = r.run().live.summary(); self.assertIs(s['left_arm_term'], on); ran = RL.logged(s); self.assertEqual(RL.differences(dict(ran, left_arm_term=False), ran), differ)

    def test_leg_forces_in_the_log_of_a_run(self):
        """The word that the parts bring stands in the log of the run; against a registration that says off the settings differ. A driver whose parts bring none says off."""
        for word, differ in (('stage1', 'leg_forces: log stage1, registration off'), ('all', 'leg_forces: log all, registration off'), ('off', ''), (None, '')):
            with self.subTest(word), self.short():
                r = Rig()
                if word is not None: r.live.p['leg_forces'] = word
                s = r.run().live.summary(); self.assertEqual(s['leg_forces'], word or 'off'); ran = RL.logged(s); self.assertEqual(RL.differences(dict(ran, leg_forces='off'), ran), differ)
        empty = dict(s['leg_law'] or {}, forces='off', reason='no part'); self.assertEqual(RL.leg_forces_logged(dict(leg_forces='all', leg_law=empty)), 'setting all, law off (no part)'); self.assertEqual(RL.leg_forces_logged(dict(leg_forces='off', leg_law=empty)), 'off')      # a law without the part plays the path: not what was ordered

    def test_flag_off_refuses_the_driver_and_the_continuation_has_no_new_key(self):
        with self.assertRaisesRegex(RuntimeError, 'flag off'):
            RL.RunBLive(dict.fromkeys(RL.RunBLive.PARTS, 1), flag=False, **WAITS)
        with self.assertRaisesRegex(ValueError, 'parts missing: plan'):
            RL.RunBLive({}, flag=True, **WAITS)
        with self.assertRaisesRegex(ValueError, 'late must be'):
            RL.RunBLive(dict.fromkeys(RL.RunBLive.PARTS, 1), flag=True, late='wait', **WAITS)
        for bad in (dict(picture_after_s=1.), dict(stop_picture_after_s=.5), dict(WAITS, picture_after_s=np.nan), dict(WAITS, stop_picture_after_s=0.)):
            with self.assertRaisesRegex(ValueError, 'missing or not a time'):
                RL.RunBLive(dict.fromkeys(RL.RunBLive.PARTS, 1), flag=True, **bad)
        for bad in (None, dict(WAITS['drift'], a_mm=0.)):
            with self.assertRaisesRegex(ValueError, 'drift rule: '): RL.RunBLive(dict.fromkeys(RL.RunBLive.PARTS, 1), flag=True, **dict(WAITS, drift=bad))


    def test_flag_off_imports_nothing_of_run_b(self):
        """A fresh process with TRIM_RUN_B unset imports the modules of the released flow: no module of run B and no wrist fit comes with them."""
        code = ('import sys, trimstack.carry, trimstack.policy, trimstack.engine, trimstack.insert_cont, trimstack.launch_check\n'
                'print("MODULES", *sorted(n.split(".")[1] for n in sys.modules if n.startswith(("trimstack.run_b", "trimstack.wrist_fit", "trimstack.slot_plan"))))')
        env = {k: v for k, v in os.environ.items() if k not in ('TRIM_RUN_B', 'TRIM_WRIST_FIT')}
        import trimstack
        code = 'import trimstack; trimstack.__path__[:] = %r\n' % list(trimstack.__path__) + code; env['PYTHONPATH'] = os.path.dirname(trimstack.__path__[-1])      # the package of this test, wherever the test file lies
        out = subprocess.run([sys.executable, '-B', '-c', code], env=env, capture_output=True, text=True, timeout=120)
        self.assertEqual(out.returncode, 0, out.stderr[-800:])
        self.assertEqual([l for l in out.stdout.splitlines() if l.startswith('MODULES')], ['MODULES'])


class Clock(unittest.TestCase):
    def test_reading_the_clocks_is_not_judged(self):
        """The reading of the waiting times made slow (0.15 s): it is in no judged time, with and without a second thread, and not in that of the picture check."""
        import concurrent.futures, types
        def slow(): time.sleep(.15); return {}
        with mock.patch.object(RL, 'cpu_waited', slow), concurrent.futures.ThreadPoolExecutor(1) as pool:
            for p in (None, pool):
                j = RL.SlotJob('x', 1., .1, lambda: 7, pool=p)
                while not j.finished: time.sleep(.01)
                self.assertEqual(j.value, 7); self.assertLess(j.rec['wall_s'], .1); self.assertIsNone(j.rec['cpu_wait_s']); self.assertIsNotNone(j.rec['cpu_all_s'])
            d = types.SimpleNamespace(p=dict(rack_check=lambda *a: dict(rule=0, text='')), rack_checks=[], log=lambda *a: None); d._timed = lambda *a: RL.RunBLive._timed(d, *a); RL.RunBLive._rack_check(d, 2., 1, dict(t=1.), np.eye(4), types.SimpleNamespace(finished=True, error=None, value=None, rec=dict(wall_s=.01), slot_s=.1))
            x, = d.rack_checks; self.assertEqual((x['rule'], x['late']), (0, False), x); self.assertLess(x['wall_s'], .1)


class Start(unittest.TestCase):
    GOOD = dict(TRIM_RUN_B='1', TRIM_LEG_LOAD='1', TRIM_INSERT_CONT='insert', TRIM_INSERT_STATE='own', TRIM_INSERT_ARM_PATH='constant', TRIM_INSERT_NO_RETARGET='1',
                TRIM_INSERT_TAKEOVER_H='1', TRIM_DEST_FIT_IMU_YAW='1', TRIM_WRIST_FIT='1', TRIM_RUN_B_PICTURE_AFTER_S='2.5', TRIM_RUN_B_STOP_PICTURE_AFTER_S='0.8', TRIM_RUN_B_BODY_MOTION_MM='5.2,0.1,1.9;1.5,0.2,0.9', TRIM_RUN_B_ARM_LAG_MM='0.5,0.1,0.8', TRIM_RUN_B_DRIFT_A_MM='2.5', TRIM_RUN_B_DRIFT_B_MM_S='2.5',
                TRIM_RUN_B_TURN='0.0445259,0.4237139,0.9047011;0.155479,0.058087,-0.004057;2.91634,6.0;-0.0008735', TRIM_RUN_B_TURN_SOURCE='own_pictures:42a56e6821eba9bb7a46b65cdb569ea950c1a42ee7a845011d7fc753199e88f9',
                TRIM_RUN_B_LATE_PICTURE='2.5;5.0,6.0', TRIM_RUN_B_SLOTS_S='1.5,1.0,7.0')
    CPUS = ','.join(str(k) for k in sorted(os.sched_getaffinity(0)))

    def test_processors(self):
        """Read from the system: another set, a part of it, one more, no value or nonsense is refused."""
        with mock.patch.object(os, 'sched_getaffinity', return_value={0, 1, 2, 3, 6}):
            for good in ('0-3,6', '0,1,2,3,6'): self.assertEqual(RL.cpu_rule(dict(TRIM_RUN_B_CPUS=good)), good)
            for bad in ('0-3', '0-6', '0-3,7'):
                with self.assertRaisesRegex(ValueError, 'process not pinned to the processors of the timing measurement: TRIM_RUN_B_CPUS=%s, this process may use .0, 1, 2, 3, 6.' % bad): RL.cpu_rule(dict(TRIM_RUN_B_CPUS=bad))
            for bad in ({}, dict(TRIM_RUN_B_CPUS=''), dict(TRIM_RUN_B_CPUS='all'), dict(TRIM_RUN_B_CPUS='0-')):
                with self.assertRaisesRegex(ValueError, 'TRIM_RUN_B_CPUS must name'): RL.cpu_rule(bad)

    def test_memory_setting(self):
        """The variable and the state of numpy itself; numpy reads the variable only once, at its start."""
        np_ = np._core.multiarray; self.addCleanup(np_._set_madvise_hugepage, np_._get_madvise_hugepage())
        np_._set_madvise_hugepage(False); RL.memory_rule(dict(NUMPY_MADVISE_HUGEPAGE='0'))
        for bad in ({}, dict(NUMPY_MADVISE_HUGEPAGE='1'), dict(NUMPY_MADVISE_HUGEPAGE='')):
            with self.assertRaisesRegex(ValueError, 'needs NUMPY_MADVISE_HUGEPAGE=0'): RL.memory_rule(bad)
        np_._set_madvise_hugepage(True)
        with self.assertRaisesRegex(ValueError, 'numpy uses huge memory pages in this process'): RL.memory_rule(dict(NUMPY_MADVISE_HUGEPAGE='0'))
        for off, text in (('0', 'np = 0'), ('1', 'np = 1')):      # a new process as the start script makes it
            out = subprocess.run([sys.executable, '-B', '-I', '-c', "import numpy as np; print('np = %d' % np._core.multiarray._get_madvise_hugepage())"], env=dict(os.environ, NUMPY_MADVISE_HUGEPAGE=off), capture_output=True, text=True).stdout
            self.assertIn(text, out)

    def test_each_setting_is_refused_by_its_name(self):
        r = RL.start_rules(self.GOOD)
        self.assertEqual((r['cap_s'], r['late'], r['run_s'], r['picture_after_s'], r['stop_picture_after_s'], r['drift']), (90., 'refuse', 96., 2.5, .8, dict(a_mm=2.5, b_mm_s=2.5, body_mm=((5.2, .1, 1.9), (1.5, .2, .9)), lag_mm=(.5, .1, .8))))
        for k, form, largest in (('TRIM_RUN_B_DRIFT_A_MM', '%s', 10), ('TRIM_RUN_B_DRIFT_B_MM_S', '%s', 10), ('TRIM_RUN_B_BODY_MOTION_MM', '1,1,%s;1,1,1', 20), ('TRIM_RUN_B_BODY_MOTION_MM', '1,1,1;%s,1,1', 20), ('TRIM_RUN_B_ARM_LAG_MM', '1,%s,1', 5)):
            RL.start_rules(dict(self.GOOD, **{k: form % largest}))
            for bad in ('0', '0.0', '-1', 'nan', 'inf', str(largest + .1), 'OPEN', '', '1,1', '1;1'):
                with self.assertRaisesRegex(ValueError, k): RL.start_rules(dict(self.GOOD, **{k: form % bad}))
        for bad in ('1', '1,1,1', '1,1;1,1', '1,1,1;1,1,1;1,1,1'):
            with self.assertRaisesRegex(ValueError, 'three numbers for each of two legs'): RL.start_rules(dict(self.GOOD, TRIM_RUN_B_BODY_MOTION_MM=bad))
        for bad in ('1', '1,1', '1,1,1,1', '1,1,1;1,1,1'):
            with self.assertRaisesRegex(ValueError, 'TRIM_RUN_B_ARM_LAG_MM must be three numbers a,b,c'): RL.start_rules(dict(self.GOOD, TRIM_RUN_B_ARM_LAG_MM=bad))
        self.assertEqual(r['part_mm'], 1.); self.assertEqual(RL.start_rules(dict(self.GOOD, TRIM_RUN_B_MOVED_PART_MM='0.4'))['part_mm'], .4)      # this limit can only be made smaller
        for bad in ('0', '-1', '1.01', 'nan', 'OPEN'):
            with self.assertRaisesRegex(ValueError, 'TRIM_RUN_B_MOVED_PART_MM must be above 0 and at most 1.0 mm'): RL.start_rules(dict(self.GOOD, TRIM_RUN_B_MOVED_PART_MM=bad))
        for k, largest in (('TRIM_RUN_B_PICTURE_AFTER_S', '15'), ('TRIM_RUN_B_STOP_PICTURE_AFTER_S', '1.49')):
            RL.start_rules(dict(self.GOOD, **{k: largest}))
            for bad in ('0.29', 'nan', 'OPEN', str(float(largest) + .01)):
                with self.assertRaisesRegex(ValueError, k + ' must be 0.30 to'):
                    RL.start_rules(dict(self.GOOD, **{k: bad}))
        self.assertEqual(RL.start_rules(dict(self.GOOD, TRIM_RUN_B_LATE='mark'))['late'], 'mark')
        for k in self.GOOD:
            if k != 'TRIM_RUN_B':
                with self.assertRaisesRegex(ValueError, 'needs ' + k):
                    RL.start_rules({a: b for a, b in self.GOOD.items() if a != k})
        for k, v in (('LQR_ROUTE', 'x.npz'), ('PUSH_N', '20'), ('PUSH_T', '1'), ('TRIM_INSERT_RETARGET_FN', 'a:b'), ('TRIM_INSERT_STATE', 'truth'), ('TRIM_CARRY_GRIP_EFFORT', '1'), ('TRIM_INSERT_KI_ATT', '0.5'), ('TRIM_RUN_B_DEPTH', 'half'), ('TRIM_SENSOR_NOISE', 'medium'), ('TRIM_WAIST_AFTER_WALK', 'a1'), ('TRIM_HOLD_GAINS', 'a2'), ('TRIM_RUN_B_LATE', 'wait'), ('TRIM_LEG_LOAD', '2'), ('TRIM_LEG_LOAD', ''),
                     ('TRIM_RUN_B_CAP_S', '20'), ('TRIM_RUN_B_CAP_S', 'nan'), ('TRIM_RUN_B_CAP_S', 'x')):
            with self.assertRaisesRegex(ValueError, k):
                RL.start_rules(dict(self.GOOD, **{k: v}))

    def test_settings_block_of_the_registration(self):
        """Only whole lines between the two marks count. What the text says elsewhere is not read, and nothing inside the block is overlooked."""
        lines = [k + '=' + self.GOOD[k] for k in RL.REGISTERED if k in self.GOOD] + ['TRIM_RUN_B_MOVED_PART_MM=1.0', 'TRIM_RUN_B_RACK_CHECK=log', 'TRIM_RUN_B_GOAL_BODY=1', 'TRIM_RUN_B_STOP_LIFT_MM=6', 'TRIM_WAIST_LAW=diff', 'TRIM_RUN_B_REST_HEIGHT=legs', 'TRIM_RUN_B_REST_STILL=1', 'TRIM_RUN_B_CPUS=0-3,8', 'TRIM_RUN_B_CAP_S=85', 'TRIM_RUN_B_LATE=refuse']; block = '\n'.join((RL.SETTINGS_BLOCK[0], *lines, RL.SETTINGS_BLOCK[1])) + '\n'
        want = dict(drift=RL.drift_rules(self.GOOD), part_limit_mm=1., rack_check='log', goal_choice=dict(body=True, lift_mm=6.), waist_law='diff', rest_rules=dict(height='legs', still=True, wait_s=5.), waits=dict(picture_after_s=2.5, stop_picture_after_s=.8), processors=[0, 1, 2, 3, 8], cap_s=85., late='refuse', leg_load='1', left_arm_term=False, leg_forces='off', edge_window='floor', grip_watch=False, grip_moved='', turn=dict(axis=[.0445259, .4237139, .9047011], point_m=[.155479, .058087, -.004057], deg=[2.91634, 6.], shift_m=-.0008735, source='own_pictures:42a56e6821eba9bb7a46b65cdb569ea950c1a42ee7a845011d7fc753199e88f9'), late_picture=dict(check_s=2.5, shift_mm=5., turn_deg=6.), slots=dict(W_ESTIMATE_TICKS=1000, CORRECT_TICKS=1500, CORRECT_LEG2_TICKS=1000, before_stage1_s=7.))
        env = dict(x.split('=') for x in lines); self.assertEqual(RL.settings_of(env), want); self.assertEqual(RL.differences(want, RL.settings_of(env)), '')      # a start with these settings is the registered one
        other = {'TRIM_REST_EDGE_WINDOW': 'pelvis', 'TRIM_LEG_LOAD': '0', 'TRIM_LEFT_ARM_TERM': '1', 'TRIM_LEG_FORCES': 'stage1', 'TRIM_RUN_B_GRIP_WATCH': '1', 'TRIM_RUN_B_GRIP_MOVED': 'print', 'TRIM_RUN_B_DRIFT_A_MM': '1.9', 'TRIM_RUN_B_DRIFT_B_MM_S': '2.1', 'TRIM_RUN_B_BODY_MOTION_MM': '5.2,0.1,1.9;1.5,0.2,1.0', 'TRIM_RUN_B_ARM_LAG_MM': '0.5,0.1,0.7', 'TRIM_RUN_B_MOVED_PART_MM': '0.9', 'TRIM_RUN_B_RACK_CHECK': 'off', 'TRIM_RUN_B_GOAL_BODY': '0', 'TRIM_RUN_B_STOP_LIFT_MM': '5',
                 'TRIM_WAIST_LAW': 'off', 'TRIM_RUN_B_REST_HEIGHT': 'fixed', 'TRIM_RUN_B_REST_STILL': '0', 'TRIM_RUN_B_PICTURE_AFTER_S': '2.4', 'TRIM_RUN_B_STOP_PICTURE_AFTER_S': '0.7', 'TRIM_RUN_B_CPUS': '0-3', 'TRIM_RUN_B_CAP_S': '90', 'TRIM_RUN_B_LATE': 'mark', 'TRIM_RUN_B_TURN': '-0.259,0.598,0.758;0.150,0.056,0.008;2.7,6.0;0.0', 'TRIM_RUN_B_TURN_SOURCE': 'own_pictures:' + '0' * 64, 'TRIM_RUN_B_LATE_PICTURE': 'off', 'TRIM_RUN_B_SLOTS_S': '1.5,1.0,6.0'}; self.assertEqual(set(other), set(RL.REGISTERED))
        for k, v in other.items():
            with self.subTest('start with another ' + k): self.assertRegex(RL.differences(want, RL.settings_of(dict(env, **({k: v} if k != RL.REST_STILL else {k: v, RL.REST_HEIGHT: 'fixed'}))), 'start'), '^[a-z_0-9]+: start .*, registration [^;]*$')
        for text in (block, 'Up to r2 TRIM_RUN_B_DRIFT_A_MM=3.0 was used.\nWITHDRAWN: TRIM_RUN_B_DRIFT_A_MM=9\n' + block + 'TRIM_RUN_B_DRIFT_A_MM=7.0\n'): self.assertEqual(RL.registered(text), want)
        a = lines[1]; self.assertEqual(a, 'TRIM_RUN_B_DRIFT_A_MM=2.5')
        for v, on in (('0', False), ('1', True)): self.assertEqual(RL.registered(block.replace(a, a + '\nTRIM_LEFT_ARM_TERM=' + v)), dict(want, left_arm_term=on))
        self.assertNotIn('LEFT_ARM', block); self.assertEqual(RL.differences(RL.registered(block), dict(want, left_arm_term=RL.left_arm_logged(dict(left_arm_term=True, leg_law=dict(left_arm_term=True))))), 'left_arm_term: log True, registration False')      # a run with the term against a registration without the line: the settings differ
        self.assertEqual(RL.differences(RL.registered(block), RL.settings_of(dict(env, TRIM_LEFT_ARM_TERM='1')), 'start'), 'left_arm_term: start True, registration False')
        old = RL.registered(block.replace(lines[0] + '\n', '')); self.assertEqual(old, dict(want, leg_load=None)); self.assertRegex(RL.differences(old, want), '^leg_load: log 1, registration None$')      # registrations up to f1 do not name it: a run with the setting is another run
        for new in (a + ' ', ' ' + a, a + '   (source x)', a + '.', 'export ' + a, '# ' + a, 'TRIM_RUN_B_DRIFT_A_MM = 2.0', 'TRIM_RUN_B_DRIFT_A_MM=', 'TRIM_RUN_B_DRIFT_A_MM=\n2.0', 'TRIM_RUN_B_DRIFT_A_MM=2,0', 'TRIM_RUN_B_DRIFT_A_MM=1_0', 'TRIM_RUN_B_DRIFT_A_MM=2.0mm', 'TRIM_RUN_B_DRIFT_A_MM="2.0"',
                    'TRIM_RUN_B_DRIFT_A_MM=2e0', 'TRIM_RUN_B_DRIFT_A_MM=+2.0', 'TRIM_RUN_B_DRIFT_A_MM=2.0-2.5', 'TRIM_RUN_B_DRIFT_A_MM=OPEN', 'TRIM_RUN_B_DRIFT_A_MM=\u0662', a + '\n', a + '\nTRIM_RUN_B_OTHER=1', a + '\nnot used'):
            with self.subTest(new), self.assertRaisesRegex(ValueError, 'is not NAME=value of a setting'): RL.registered(block.replace(a, new))
        for bad, why in ((block.replace(a, a + '\n' + a), 'A_MM stands there twice'), (block.replace(a + '\n', ''), 'without TRIM_RUN_B_DRIFT_A_MM'), (block + block, 'exactly one settings block'), ('\n'.join(lines), 'exactly one settings block'), (block.replace(RL.SETTINGS_BLOCK[1], ''), 'exactly one settings block'),
                         ('\n'.join((RL.SETTINGS_BLOCK[1], *lines, RL.SETTINGS_BLOCK[0])), 'exactly one settings block'), (block.replace('A_MM=2.5', 'A_MM=0'), 'must be one number'), (block.replace('PART_MM=1.0', 'PART_MM=1.5'), 'at most 1.0 mm')):
            with self.subTest(why), self.assertRaisesRegex(ValueError, why): RL.registered(bad)
        t, s = ('%s=%s\n' % (k, self.GOOD[k]) for k in (RL.TURN, RL.TURN_SOURCE)); before = RL.registered(block.replace(t, '').replace(s, ''))         # a registration up to f1: no turn in it, everything else as always
        self.assertIsNone(before.pop('turn')); self.assertEqual(before, {k: v for k, v in want.items() if k != 'turn'}); self.assertRegex(RL.differences(dict(before, turn=None), RL.settings_of(env), 'start'), "^turn: start {'axis'.*registration None$")
        with self.assertRaisesRegex(ValueError, 'TRIM_RUN_B_TURN_SOURCE'): RL.registered(block.replace(s, 'TRIM_RUN_B_TURN_SOURCE=truth:%s\n' % ('0' * 64)))
        for x, why in ((t, 'without TRIM_RUN_B_TURN$'), (s, 'without TRIM_RUN_B_TURN_SOURCE$')):
            with self.subTest(why), self.assertRaisesRegex(ValueError, why): RL.registered(block.replace(x, ''))

    def test_left_arm_term_is_a_setting_of_the_run(self):
        """TRIM_LEFT_ARM_TERM: read at the start, in the log, in the registration (0, 1, or not named: off). A run with the term is another one than a run that is registered without it; a law that says something else than the setting agrees with none."""
        self.assertEqual([RL.start_rules(dict(self.GOOD, **x))['left_arm_term'] for x in ({}, dict(TRIM_LEFT_ARM_TERM='0'), dict(TRIM_LEFT_ARM_TERM='1'))], [False, False, True])
        with self.assertRaisesRegex(ValueError, 'TRIM_LEFT_ARM_TERM must be 0 or 1'): RL.start_rules(dict(self.GOOD, TRIM_LEFT_ARM_TERM='on'))
        ran = lambda on: dict(left_arm_term=on, leg_law=dict(left_arm_term=on))      # the two laws of the take-over speak for themselves in the record of the balance
        for on, balance, want in ((True, dict(left_arm_term=True, hold_law_left_arm_term=True), True), (False, dict(left_arm_term=False, hold_law_left_arm_term=None), False), (True, dict(left_arm_term=False), 'setting True, law True, laws of the take-over [False]'),
                                  (False, dict(left_arm_term=False, hold_law_left_arm_term=True), 'setting False, law False, laws of the take-over [False, True]'), (True, dict(h_law=True, left_arm_term=None, hold_law_left_arm_term=None), 'setting True, law True, laws of the take-over [None]'), (False, dict(h_law=True, left_arm_term=None), 'setting False, law False, laws of the take-over [None]'), (True, dict(left_arm_term='yes'), "setting True, law True, laws of the take-over ['yes']")):
            with self.subTest(on=on, balance=balance): self.assertEqual(RL.left_arm_logged(ran(on), balance), want)
        for live, want in (({}, False), (dict(left_arm_term=False, leg_law=None), False), (dict(left_arm_term=True, leg_law=dict(left_arm_term=None)), True), (dict(left_arm_term=True, leg_law=dict(left_arm_term=True)), True), (dict(leg_law=dict(left_arm_term=False)), False), (dict(left_arm_term=None), 'setting None, law None'), (dict(left_arm_term=float('nan'), leg_law=dict(left_arm_term=False)), 'setting nan, law False'), (dict(left_arm_term=0), 'setting 0, law None'),
                           (dict(left_arm_term=True, leg_law=dict(left_arm_term=False)), 'setting True, law False'), (dict(left_arm_term=False, leg_law=dict(left_arm_term=True)), 'setting False, law True')):
            with self.subTest(live): self.assertEqual((RL.left_arm_logged(live), RL.left_arm_logged(live, {}), RL.left_arm_logged(live, dict(h_law=True))), (want,) * 3); self.assertEqual(RL.differences(dict(left_arm_term=False), dict(left_arm_term=RL.left_arm_logged(live))) == '', want is False)

    def test_edge_window_is_a_setting_of_the_run(self):
        """TRIM_REST_EDGE_WINDOW: not named and floor are the same everywhere; pelvis has to be registered. The log names the setting and the window that the program really had; two different ones, or no word, agree with no registration."""
        RP = RL.rest_pose; words = ({}, dict(TRIM_REST_EDGE_WINDOW='floor'), dict(TRIM_REST_EDGE_WINDOW='pelvis')); self.assertEqual([RL.start_rules(dict(self.GOOD, **x))['edge_window'] for x in words], ['floor', 'floor', 'pelvis'])
        block = '\n'.join((RL.SETTINGS_BLOCK[0], *(k + '=' + self.GOOD[k] for k in RL.REGISTERED if k in self.GOOD), 'TRIM_RUN_B_MOVED_PART_MM=1.0', 'TRIM_RUN_B_RACK_CHECK=log', 'TRIM_RUN_B_GOAL_BODY=1', 'TRIM_RUN_B_STOP_LIFT_MM=6', 'TRIM_WAIST_LAW=diff', 'TRIM_RUN_B_REST_HEIGHT=legs', 'TRIM_RUN_B_REST_STILL=1', 'TRIM_RUN_B_CPUS=0-3,8', 'TRIM_RUN_B_CAP_S=85', 'TRIM_RUN_B_LATE=refuse', RL.SETTINGS_BLOCK[1])) + '\n'
        named = lambda v: block.replace(RL.SETTINGS_BLOCK[0], RL.SETTINGS_BLOCK[0] + '\nTRIM_REST_EDGE_WINDOW=' + v); self.assertEqual([RL.registered(x)['edge_window'] for x in (block, named('floor'), named('pelvis'))], ['floor', 'floor', 'pelvis'])
        for v in ('', 'Pelvis', 'on', 'pelvis '):
            with self.subTest(v): self.assertRaisesRegex(ValueError, 'TRIM_REST_EDGE_WINDOW must be unset, floor or pelvis', RL.start_rules, dict(self.GOOD, TRIM_REST_EDGE_WINDOW=v)); self.assertRaisesRegex(ValueError, 'is not NAME=value of a setting', RL.registered, named(v))
        env = {k: v for k, v in (x.split('=', 1) for x in block.splitlines()[1:-1])}
        for reg, word, why in ((block, {}, ''), (block, words[1], ''), (named('floor'), {}, ''), (named('pelvis'), words[2], ''), (block, words[2], 'edge_window: start pelvis, registration floor'), (named('floor'), words[2], 'edge_window: start pelvis, registration floor'), (named('pelvis'), {}, 'edge_window: start floor, registration pelvis')):
            with self.subTest(reg=reg == block, word=word): self.assertEqual(RL.differences(RL.registered(reg), RL.settings_of(dict(env, **word)), 'start'), why)
        both = lambda a, b: dict(edge_window=dict(setting=a, used=b))
        for live, want in (({}, 'floor'), (both('floor', 'floor'), 'floor'), (both('pelvis', 'pelvis'), 'pelvis'), (both('pelvis', 'floor'), 'setting pelvis, window of the program floor'), (both('floor', 'pelvis'), 'setting floor, window of the program pelvis'), (both('on', 'on'), 'setting on, window of the program on'),
                           (dict(edge_window=None), 'setting None, window of the program None'), (dict(edge_window='pelvis'), 'setting None, window of the program None'), (dict(edge_window=dict(setting='pelvis')), 'setting pelvis, window of the program None'), (both(['floor'], ['floor']), "setting ['floor'], window of the program ['floor']")):
            with self.subTest(live): self.assertEqual(RL.edge_window_logged(live), want)
        for word, used, ok in (({}, 'floor', True), (words[1], 'floor', True), (words[2], 'pelvis', True), ({}, 'pelvis', False), (words[2], 'floor', False)):
            with self.subTest(word=word, used=used), mock.patch.object(RP, 'EDGE_WINDOW', used):
                if ok: self.assertEqual(RL.edge_window_used(word), used)
                else: self.assertRaisesRegex(ValueError, 'TRIM_REST_EDGE_WINDOW: %s in the settings of the start, but this program has read %s when it was loaded' % (word.get('TRIM_REST_EDGE_WINDOW', 'floor'), used), RL.edge_window_used, word)

    def test_leg_forces_are_a_setting_of_the_run(self):
        """TRIM_LEG_FORCES: read at the start, in the log, in the registration (off, stage1, all, or not named: off). A run with the forces is another one than a run that is registered without them; a law that says something else than the setting agrees with none. Empty text is no word."""
        self.assertEqual([RL.start_rules(dict(self.GOOD, **x))['leg_forces'] for x in ({}, *(dict(TRIM_LEG_FORCES=v) for v in ('off', 'stage1', 'all')))], ['off', 'off', 'stage1', 'all'])
        block = '\n'.join((RL.SETTINGS_BLOCK[0], *(k + '=' + self.GOOD[k] for k in RL.REGISTERED if k in self.GOOD), 'TRIM_RUN_B_MOVED_PART_MM=1.0', 'TRIM_RUN_B_RACK_CHECK=log', 'TRIM_RUN_B_GOAL_BODY=1', 'TRIM_RUN_B_STOP_LIFT_MM=6', 'TRIM_WAIST_LAW=diff', 'TRIM_RUN_B_REST_HEIGHT=legs', 'TRIM_RUN_B_REST_STILL=1', 'TRIM_RUN_B_CPUS=0-3,8', 'TRIM_RUN_B_CAP_S=85', 'TRIM_RUN_B_LATE=refuse', RL.SETTINGS_BLOCK[1])) + '\n'; named = lambda v: block.replace(RL.SETTINGS_BLOCK[1], 'TRIM_LEG_FORCES=%s\n' % v + RL.SETTINGS_BLOCK[1])
        self.assertEqual([RL.registered(x)['leg_forces'] for x in (block, named('off'), named('stage1'), named('all'))], ['off', 'off', 'stage1', 'all'])
        for v in ('', 'on', ' stage1', 'Stage1', '1', 'legs'):
            with self.subTest(v): self.assertRaisesRegex(ValueError, 'TRIM_LEG_FORCES must be off, stage1 or all', RL.start_rules, dict(self.GOOD, TRIM_LEG_FORCES=v)); self.assertRaisesRegex(ValueError, 'is not NAME=value of a setting', RL.registered, named(v))
        for live, want in (({}, 'off'), (dict(leg_law=dict(forces=False, largest_nm=[None, None])), 'off'), (dict(leg_forces='off', leg_law=None), 'off'), (dict(leg_forces='stage1', leg_law=dict(forces='stage1')), 'stage1'), (dict(leg_forces='all', leg_law=dict(forces='all')), 'all'), (dict(leg_forces='stage1', leg_law=dict(forces=None)), 'stage1'),
                           (dict(leg_forces='stage1', leg_law=dict(forces='all')), 'setting stage1, law all'), (dict(leg_forces='off', leg_law=dict(forces='stage1')), 'setting off, law stage1'), (dict(leg_forces='off', leg_law=dict(forces=False)), 'setting off, law False'), (dict(leg_law=dict(forces=True)), 'setting off, law True'),
                           (dict(leg_law=dict(forces='all')), 'setting off, law all'), (dict(leg_forces=None), 'setting None, law None'), (dict(leg_forces=''), 'setting , law None'), (dict(leg_forces=float('nan')), 'setting nan, law None'), (dict(leg_forces=['off']), "setting ['off'], law None")):
            with self.subTest(live): self.assertEqual(RL.leg_forces_logged(live), want); self.assertEqual(RL.differences(dict(leg_forces='off'), dict(leg_forces=RL.leg_forces_logged(live))) == '', want == 'off')

    def test_slots_of_the_corrections(self):
        for v, a, b, c in (('1.5,1.0,7.0', 1500, 1000, 7.), ('1,1,6', 1000, 1000, 6.), ('3,0.5,8.0', 3000, 500, 8.), ('1.234,1.233,6.789', 1234, 1233, 6.789)):
            self.assertEqual(RL.start_rules(dict(self.GOOD, TRIM_RUN_B_SLOTS_S=v))['slots'], dict(flow=dict(W_ESTIMATE_TICKS=1000, CORRECT_TICKS=a, CORRECT_LEG2_TICKS=b), before_stage1_s=c))
        for v in ('1.5', '1.5,1.0', '1.5,1.0,7.0,1', '1.0,1.5,7', '1.5;1.0;7', '3.1,1,7', '1.5,0.4,7', '1.5,nan,7', 'inf,1,7', '1.5005,1.00005,7', '-1,-1,7', 'x', '1.5,1.0, ', '1.5,1.0,8.001', '1.5,1.0,0.999', '1.5,1.0,nan', '1.5,1.0,inf', '1.5,1.0,-7', '1.5,1.0,6.0005'):
            with self.subTest(v), self.assertRaisesRegex(ValueError, 'TRIM_RUN_B_SLOTS_S must be'): RL.start_rules(dict(self.GOOD, TRIM_RUN_B_SLOTS_S=v))
        for v in ('', None):
            with self.assertRaisesRegex(ValueError, 'needs TRIM_RUN_B_SLOTS_S'): RL.start_rules({k: x for k, x in dict(self.GOOD, TRIM_RUN_B_SLOTS_S=v).items() if x is not None})
        for check, least in (('2.5', 3.852), ('4', 5.352)):                                      # before the picture 0.35 s, the picture 2 ticks, part pose 1.0 s, row check
            env = dict(self.GOOD, TRIM_RUN_B_LATE_PICTURE=check + ';5,6'); RL.start_rules(dict(env, TRIM_RUN_B_SLOTS_S='1.5,1.0,%.3f' % least))
            with self.assertRaisesRegex(ValueError, 'TRIM_RUN_B_SLOTS_S: %.3f s before stage 1 do not hold' % (least - .001)): RL.start_rules(dict(env, TRIM_RUN_B_SLOTS_S='1.5,1.0,%.3f' % (least - .001)))
        RL.start_rules(dict(self.GOOD, TRIM_RUN_B_LATE_PICTURE='off', TRIM_RUN_B_SLOTS_S='1.5,1.0,1.0'))                          # no late picture: nothing to hold

    def test_turn_of_the_part_is_a_setting_with_a_source(self):
        """No default. The numbers reach the row check and the log as they stand in the setting; anything that is no line, angle and shift is refused, and so is a source without a kind and a hash."""
        own = dict(self.GOOD, TRIM_RUN_B_TURN='0.0445259,0.4237139,0.9047011;0.155479,0.058087,-0.004057;2.91634,6.0;-0.0008735', TRIM_RUN_B_TURN_SOURCE='own_pictures:' + '4' * 64); self.assertEqual(RL.start_rules(own)['turn'], dict(axis=[.0445259, .4237139, .9047011], point_m=[.155479, .058087, -.004057], deg=[2.91634, 6.], shift_m=-.0008735, source='own_pictures:' + '4' * 64))
        for bad in ('0,0,1;0,0,0;2,6', '0,0,1;0,0,0;2,6;0;1', '0,0;0,0,0;2,6;0', '0,0,1.02;0,0,0;2,6;0', '0,0,0;0,0,0;2,6;0', '0,0,1;0.51,0,0;2,6;0', '0,0,1;0,0,0;0,6;0', '0,0,1;0,0,0;6,2;0', '0,0,1;0,0,0;2,15.1;0', '0,0,1;0,0,0;6,6;0.0051', '0,0,1;0,0,0;2,6;0.0017', '0,0,1;0,0,0;2,6;-0.0017', '0,0,1;0,0,0;0.01,6;0.005', '0,0,1;0,0,0;2,6;nan', 'nan,0,1;0,0,0;2,6;0', '0,0,1;nan,0,0;2,6;0', '0,0,1;0,0,0;nan,6;0', '0,0,1;0,0,0;2,inf;0', 'x'):
            with self.subTest(bad), self.assertRaisesRegex(ValueError, 'TRIM_RUN_B_TURN must be'): RL.start_rules(dict(own, TRIM_RUN_B_TURN=bad))
        from . import run_b_judge
        self.assertEqual(RL.TURN_LEAST_DEG, run_b_judge.RANGE['turn_deg'])                      # one limit in two places
        for seen, most in (('0.8', '6.0'), ('6.0', '6.0'), ('2.9', '7.5')): self.assertEqual(RL.start_rules(dict(own, TRIM_RUN_B_TURN='0,0,1;0,0,0;%s,%s;0' % (seen, most)))['turn']['deg'], [float(seen), float(most)])
        for seen, most in (('0.8', '1.6'), ('2.9', '5.999'), ('5', '5')):
            with self.subTest(most), self.assertRaisesRegex(ValueError, 'at least 6.0 deg must be checked'): RL.start_rules(dict(own, TRIM_RUN_B_TURN='0,0,1;0,0,0;%s,%s;0' % (seen, most)))
        for bad in ('own_pictures', 'own_pictures:' + '4' * 63, 'own_pictures:' + '4' * 65, 'own_pictures:' + 'G' * 64, 'simulator:' + '4' * 64, 'truth:' + '4' * 64, '4' * 64):
            with self.subTest(bad), self.assertRaisesRegex(ValueError, 'TRIM_RUN_B_TURN_SOURCE must be own_pictures, a colon'): RL.start_rules(dict(own, TRIM_RUN_B_TURN_SOURCE=bad))
        for near in ('6,6;0.005', '2,6;0.00166', '2,6;-0.00166'): RL.turn_rule(dict(own, TRIM_RUN_B_TURN='0,0,1;0,0,0;' + near))      # 5 mm at the largest turn
        from .run_b_old_runs import OLD_KINDS, UP_TO_F1                                             # the old numbers: only by an argument of the call, never by a setting; and one table for replay and evaluation
        old = RL.start_rules(dict(self.GOOD, **UP_TO_F1), OLD_KINDS)['turn']; self.assertEqual({k: old[k] for k in run_b_judge.TURN_UP_TO_F1}, run_b_judge.TURN_UP_TO_F1); self.assertEqual(RL.TURN_KINDS, ('own_pictures',)); self.assertEqual(OLD_KINDS, RL.TURN_KINDS + ('truth',))
        with self.assertRaisesRegex(ValueError, 'must be own_pictures, a colon'): RL.start_rules(dict(self.GOOD, **UP_TO_F1))
        with Case.short(self): r = Rig(); r.live.p['turn'] = RL.turn_rule(own); r.run()
        self.assertEqual(json.loads(json.dumps(r.live.summary(), default=float))['turn'], RL.turn_rule(own))

    def test_launch_check_and_carry_use_the_same_rules(self):
        from . import carry, launch_check
        self.assertEqual(carry.insert_timing_rules(self.GOOD, True), dict(arm_t=2., hold_s=96., rest_s=None))
        text = lambda env: ' | '.join(x for tag, x in launch_check.check(env) if tag == 'REFUSED')
        good = dict(self.GOOD, TRIM_TRANSIT_TEST='1', TRIM_TRANSIT_NOBACK='1', TRIM_LEFT_FOLD='1', TRIM_INSERT_STAND_S='100', TRIM_RUN_B_CPUS=self.CPUS, NUMPY_MADVISE_HUGEPAGE='0')
        self.assertNotRegex(text(good), 'TRIM_RUN_B=1 needs|stand time|start timing')          # files, planner and run length: test_run_b_start
        self.assertNotIn('NUMPY_MADVISE_HUGEPAGE', text(good)); self.assertIn('needs NUMPY_MADVISE_HUGEPAGE=0', text(dict(good, NUMPY_MADVISE_HUGEPAGE='1'))); self.assertNotIn('NUMPY_MADVISE_HUGEPAGE', text(dict(good, TRIM_RUN_B='', NUMPY_MADVISE_HUGEPAGE='1')))
        self.assertNotIn('processors', text(good)); self.assertIn('process not pinned', text(dict(good, TRIM_RUN_B_CPUS='9999'))); self.assertNotIn('processors', text(dict(good, TRIM_RUN_B='', TRIM_RUN_B_CPUS='9999')))
        self.assertIn('needs TRIM_WRIST_FIT', text(dict(good, TRIM_WRIST_FIT='0')))
        for v in (None, '', '0', '1'): self.assertNotIn('TRIM_LEFT_ARM_TERM', text(good if v is None else dict(good, TRIM_LEFT_ARM_TERM=v)))
        for v in ('on', '2', ' 1'): self.assertIn('TRIM_LEFT_ARM_TERM must be 0 or 1', text(dict(good, TRIM_LEFT_ARM_TERM=v)))
        for v in (None, 'off', 'stage1', 'all'): self.assertNotIn('TRIM_LEG_FORCES', text(good if v is None else dict(good, TRIM_LEG_FORCES=v)))
        for v in ('', 'on', '1', ' all'): self.assertIn('TRIM_LEG_FORCES must be off, stage1 or all', text(dict(good, TRIM_LEG_FORCES=v)))
        self.assertIn('must exceed the 3 s deadline', text(dict(good, TRIM_INSERT_STAND_S='99')))
        self.assertIn('TRIM_RUN_B must be unset, rest or 1', text(dict(good, TRIM_RUN_B='2')))


if __name__ == '__main__':
    unittest.main()
