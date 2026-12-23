"""Run B live driver, driven from the real Continuation with a stub planner, stub sensors and an arm that follows its command exactly.
No simulation step. Every state of the flow is reached, every refusal is provoked once; after each one the legs stay on, the arm holds its
last target and the run ends with the name. Needs TRIM_ROOT. Run: python -B -m trimstack.test_run_b_live"""
import ast
import contextlib
import os
import subprocess
import sys
import time
import unittest
from unittest import mock

import numpy as np

from . import insert_cont as IC
from . import run_b_flow as RBF
from . import run_b_live as RL
from .run_b_wrist import WristRefusal
from .test_insert_cont import StubBal, _real_model

MODEL = _real_model()
KP, KD, LIM = np.array([255.] * 4 + [120.] * 3 + [600.]), np.array([9.] * 4 + [2.5] * 3 + [25.]), np.full(8, 60.)
FF = np.array([1., -2., 3., -4., .5, -.5, .25, 5.])         # constant arm feedforward of the stub
Q0 = np.array([.1, -.2, .3, .4, -.1, .2, -.3, .05])         # carry posture
SHORT = dict(PICTURE_AFTER_S=.03, HOLD_AFTER_S=.12, END_HOLD_S=.05, DOCK_SLOT_S=.3, LAW_SLOT_S=.3, GAP_BLEND_S=.05)


def rows(q_a, dq, s, hold=0.):
    """10 ms rows, smoothstep from q_a to q_a + dq in s seconds, then hold."""
    t = np.arange(int(round((s + hold) * 100)) + 1) / 100.
    return t, np.array(q_a, float) + np.array([RL.smoothstep(x / s) for x in t])[:, None] * np.asarray(dq, float)


class StubPlanner:
    """STUB with the calls of run_b_planner.make_planner. It does not plan: fixed ramps, fixed margins. Never for a live run."""
    margins = {k: 60. for k in RBF.MARGIN_KEYS}

    def __init__(self, change=None):
        self.change, self.calls = change or {}, []

    def _do(self, name):
        x = self.change.get(name)
        if isinstance(x, Exception):
            raise x
        if isinstance(x, float):
            time.sleep(x)
        return x if isinstance(x, dict) else {}

    def plan(self, state, W0):
        self.calls.append(('plan', state, W0))
        return dict(dict(path='nominal', planning_ticks=RBF.PLAN_TICKS, pelvis_pos=state['pelvis_pos'], pelvis_quat=state['pelvis_quat'], q=state['q_start']), **self._do('plan'))

    def correct(self, paths, base_shift, W, t_image, leg=1, q_now=None, t_start=None):
        self.calls.append(('correct', leg, base_shift, W, t_image, q_now, t_start))
        t, q = rows(paths['q'] if leg == 1 else q_now, np.full(8, .02), .2, .3)
        lat = t_start - t_image
        return dict(dict(path=dict(t=t, q=q, stop_row=20), planning_ticks=1000, t_to_x0_s=None, t_to_stop_s=lat + .2, t_to_stop_end_s=lat + .2 + RBF.STOP_HOLD_S,
                         margins_mm=dict(self.margins)), **self._do('correct%d' % leg))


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


def boom(*a, **k):
    raise AssertionError('simulator truth was read')


class Rig:
    """Continuation + driver + stub sensors. The measured arm is the last target (plus err), the applied torque is what the arm law returned."""
    def __init__(self, change=None, rest=None, wrist=None, dock=None, law=None, guard=None, err=0., arm0=None, no_frame=(), late='refuse', cap=90.,
                 feed_extra=None, shift=None, slots=None, pool=None, old_frame=(), ff=None, early=False, takeover=None, bad_W=None, bal=None, posture=None):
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
        self.rest, self.early, self.W_seen, self.anchors = rest or StubRest(), early, [], []

        def feedforward(j, r, g, i, W):
            self.W_seen.append(W.copy())
            x = None if ff is None or self.live.track is None or self.live.track.clock <= .1 else ff
            if isinstance(x, Exception):
                raise x
            return FF.copy() if x is None else x
        arm_q = np.array([int(MODEL.joint(n).qposadr[0]) - 7 for n in IC.PATH_JOINTS])
        self.live = RL.RunBLive(dict(
            plan=self.planner.plan, correct=self.planner.correct, rest=self.rest, dock_fit=dock_fit, picture_fit=fit, stage1=dict(t=t, q=q, label='stub'),
            plan_state=lambda s1, rec, j: dict(q_start=s1['q'][-1], posture={}, pelvis_pos=[rec['x'], rec['y'], rec['z']], pelvis_quat=rec['attitude']),
            base_shift=lambda p, j, i: np.zeros(6) if shift is None else shift, base_anchor=lambda r, j, i: self.anchors.append((dict(r), j.copy(), i.copy())),
            feedforward=feedforward, legs=law, guard=guard, arm_q=arm_q, arm_v=arm_q, arm_gain=(KP, KD), arm_lim=LIM),
            flag=True, slots=slots or dict(W_ESTIMATE_TICKS=100, CORRECT_TICKS=100), late=late, cap_s=cap, pool=pool, log=lambda *a: None)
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

    def tick(self):
        t = self.k * 1e-3; self.k += 1
        j = self.posture.copy(); j[self.arm_q] = (Q0 if self.live.track is None else self.live.track.q) + self.err
        z43, imu = np.zeros(43), np.array([1., 0., 0., 0.])
        feed = dict(t=t, gyro=np.zeros(3), accel=np.zeros(3), rates=z43.copy(), joints=j.copy(), imu=imu.copy(), odometry_xy=[0., 0.], depth=None, depth_t=None, depth_joints=None)
        if getattr(self, 'ask', False):
            self.frames += 1
            if self.frames not in self.no_frame:
                feed.update(wrist_depth=np.ones((2, 2)), wrist_t=t - (.02 if self.frames in self.old_frame else 0.), wrist_joints=j.copy())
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
    def short(self, **kw):
        """Short waits, so that a case takes seconds. The full times are used in FullTimes."""
        with contextlib.ExitStack() as st:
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

    def refused(self, name, states=None, prefix='FAILED: run B refused by name', **kw):
        """The run ends by this name, after a hold of the last target with active laws."""
        with self.short():
            r = Rig(**kw).run()
        self.always(r)
        self.assertIn(name, r.c.reason)
        self.assertTrue(r.c.reason.startswith(prefix), r.c.reason)
        self.assertEqual(r.c.state, 'done')
        t_ref = next(e[0] for e in r.live.events if e[1] == 'refused')
        self.assertAlmostEqual(r.out[-1][0] - t_ref, SHORT['HOLD_AFTER_S'], delta=.0021)
        held = [o[4] for o in r.out if o[4] is not None and o[0] >= t_ref + RL.STOP_RAMP_S + .002]
        if held:
            self.assertEqual(np.abs(np.diff(np.array(held), axis=0)).max(), 0., 'the target moves in the hold')
        if states is not None:
            self.assertEqual(r.states, states + ['refused'])
        return r


class Down(Case):
    def test_all_states_to_the_end_of_leg_2(self):
        with self.short():
            r = Rig(law=StubLaw()).run()
        self.always(r)
        self.assertEqual(r.states, DOWN)
        self.assertIn('NOT released, NOT placed', r.c.reason)
        self.assertNotIn('FAILED', r.c.reason)
        self.assertTrue(np.allclose(r.live.track.q, Q0 + .03 + .02 + .02))
        self.assertEqual([c[0] for c in r.planner.calls], ['plan', 'correct', 'correct'])
        _, leg, shift, W, t_image, q_now, t_start = r.planner.calls[2]
        self.assertEqual(leg, 2)
        self.assertTrue(np.array_equal(q_now, Q0 + .03 + .02) or np.allclose(q_now, Q0 + .05, atol=1e-12))
        self.assertAlmostEqual(t_start - t_image, .1)
        self.assertEqual(W[0, 3], .1 + .002)                       # the second picture's estimate, not the first
        self.assertEqual([c[1][0, 3] for c in r.wrist_calls], [.1, .1 + .001])      # start pose: the last accepted estimate of this carry

    def test_first_arm_torque_is_the_applied_one_and_legs_are_continuous(self):
        with self.short():
            r = Rig(law=StubLaw(), err=4e-4, arm0=FF + KP * 2e-4).run()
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


class FullTimes(Case):
    def test_time_line_with_the_real_slots(self):
        """The real constants: 8 s plan, 1.0 s from the stop to the picture, 1.0 s wrist slot, 1.0 s correction slot, 2.5 s standstill."""
        r = Rig(slots=dict(W_ESTIMATE_TICKS=1000, CORRECT_TICKS=1000)).run(t_max=40.)
        self.always(r)
        at = {e[1]: e[0] for e in r.live.events}
        self.assertEqual(r.states, DOWN)
        self.assertAlmostEqual(at['stage1'] - at['plan'], RL.DOCK_SLOT_S + 8., delta=.6)      # the dock slot starts at the feet gate
        self.assertAlmostEqual(at['correct'] - at['stage1'], .2 + 1. + 1., delta=.01)
        self.assertAlmostEqual(at['entry'] - at['correct'], 1., delta=.002)
        self.assertAlmostEqual(at['correct_stop'] - at['stop_image'], 2., delta=.01)
        self.assertAlmostEqual(at['done'] - at['correct_stop'], 1., delta=.002)
        self.assertAlmostEqual(r.out[-1][0] - at['done'], .5 + 2.5, delta=.01)


class Values(Case):
    """Which values the driver passes on, and what the arm law returns."""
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
            self.refused('rest pose: ' + st, ['rest'], rest=StubRest(st))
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
            self.assertIn('wrist estimate of the dock picture: result: no finite 4x4 pose', r.c.reason)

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

    def test_leg_law_jobs(self):
        for kw, text in ((dict(build=.35), 'leg law table of stage 1 late: computing time'), (dict(build=ValueError('planted')), 'leg law of stage 1: planted'),
                         (dict(start=RuntimeError('take-over check failed')), 'leg law of stage 1: take-over check failed')):
            r = self.refused(text, ['rest', 'plan'], law=StubLaw(**kw))
            self.assertIsNone(r.live.track)                                       # the arm was never started
        self.refused('leg law table of the legs late: computing time', DOWN[:3], law=StubLaw(legs=.35))
        self.refused('leg law table of the legs: planted', DOWN[:3], law=StubLaw(legs=ValueError('planted')))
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
        r = self.refused('leg law of stage 1: planted start', ['rest', 'plan'], law=Bad())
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
        self.refused('last wrist estimate: result: no finite 4x4 pose', DOWN[:3], bad_W=np.full((4, 4), np.nan))
        r = self.refused('wrist estimate, picture 1 late: computing time', DOWN[:3], wrist=lambda n: time.sleep(.15))
        self.assertEqual(len(r.wrist_calls), 1)                                        # late is not a reason for one more picture
        self.refused('W refused at the image', DOWN[:3], no_frame=(2, 3))
        self.refused('base_shift of this image', DOWN[:3], shift=np.full(6, np.nan))

    def test_correction_leg_1(self):
        w = DOWN[:4]
        self.refused('planted rule', w, change=dict(correct1=self.P))
        self.refused('correction, leg 1 late: computing time', w, change=dict(correct1=.15))
        self.refused('drift rule (leg 1): part_y- free distance', w, change=dict(correct1=dict(margins_mm=dict(StubPlanner.margins, **{'part_y-': 5.}))))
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
        p = 'run B stopped by name at the 0.20 m stop or behind it (part held, NOT placed)'
        self.refused('drift rule (leg 2): part_y- free distance', DOWN[:7], p, change=dict(correct2=dict(margins_mm=dict(StubPlanner.margins, **{'part_y-': 5.}))))
        self.refused('planted rule', DOWN[:7], p, change=dict(correct2=self.P))
        r = self.refused('W refused at the stop image', DOWN[:6], p, wrist=lambda n: WristRefusal('planted') if n > 1 else None)
        self.assertEqual(len(r.wrist_calls), 3)
        self.assertTrue(np.allclose(r.live.track.q, Q0 + .05, atol=1e-9), 'the part stays at the stop')
        t, q = rows(Q0 + .05, np.full(8, .02), .2, .3)
        self.refused('corrected path of leg 2: rows invalid', DOWN[:7], change=dict(correct2=dict(path=dict(t=t, q=q[:-1], stop_row=20))))
        self.refused('corrected path of leg 2 starts 0.60 mrad', DOWN[:7], p, change=dict(correct2=dict(path=dict(t=t, q=q + 6e-4, stop_row=20))))

    def test_an_error_behind_the_stop_is_a_failure(self):
        """Only decisions of planner and estimate are 'stopped by name'; an error in leg 2 says FAILED (default of refused())."""
        self.refused('path law: ValueError', DOWN, law=StubLaw(fail_at=0., fail_seg='leg2'))

    def test_no_second_picture_when_its_time_is_over(self):
        """Real slots: a second estimate at the stop would come after the planned standstill, so the first refusal ends the run with its reason."""
        r = Rig(slots=dict(W_ESTIMATE_TICKS=1000, CORRECT_TICKS=1000), wrist=lambda n: WristRefusal('planted') if n > 1 else None).run(t_max=40.)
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
                r = Rig(slots=dict(W_ESTIMATE_TICKS=slot, CORRECT_TICKS=100), wrist=lambda k: WristRefusal('planted') if k == 2 else None).run(t_max=20.)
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


class NoTruth(Case):
    def test_a_field_outside_the_input_list_ends_the_run(self):
        for name in ('truth', 'qpos', 'part_pose', 'pelvis_pos'):
            self.refused('fields that are not in the input list: ' + name, feed_extra={name: np.zeros(7)})

    def test_truth_and_state_channel_of_the_continuation_are_never_read(self):
        """insert['truth'] and insert['state'] raise when called (Rig): a complete run down reads neither."""
        with self.short():
            r = Rig(law=StubLaw(), guard=lambda *a: False).run()
        self.assertEqual(r.states, DOWN)

    def test_no_simulator_name_in_the_driver(self):
        """No identifier or key of the driver names a simulator field (texts in docstrings and in the input list are not code)."""
        bad = ('truth', 'qpos', 'qvel', 'xpos', 'xquat', 'xmat', 'mujoco', 'mjdata', 'part_pos', 'evaluation', 'trajectory')
        with open(RL.__file__) as f:
            tree = ast.parse(f.read())
        docs = {id(n.body[0].value) for n in ast.walk(tree) if isinstance(n, (ast.Module, ast.ClassDef, ast.FunctionDef)) and n.body
                and isinstance(n.body[0], ast.Expr) and isinstance(n.body[0].value, ast.Constant)}
        used = [getattr(n, 'id', None) or getattr(n, 'attr', None) or getattr(n, 'arg', None) or (n.value if isinstance(n, ast.Constant) and id(n) not in docs else None)
                or ' '.join(a.name for a in getattr(n, 'names', []) if hasattr(a, 'name')) for n in ast.walk(tree)]
        hits = [u for u in used if isinstance(u, str) and any(b in u.lower() for b in bad)]
        self.assertEqual(hits, [])


class Off(Case):
    def test_flag_off_refuses_the_driver_and_the_continuation_has_no_new_key(self):
        with self.assertRaisesRegex(RuntimeError, 'flag off'):
            RL.RunBLive(dict.fromkeys(RL.RunBLive.PARTS, 1), flag=False)
        with self.assertRaisesRegex(ValueError, 'parts missing: plan'):
            RL.RunBLive({}, flag=True)
        with self.assertRaisesRegex(ValueError, 'late must be'):
            RL.RunBLive(dict.fromkeys(RL.RunBLive.PARTS, 1), flag=True, late='wait')


    def test_flag_off_imports_nothing_of_run_b(self):
        """A fresh process with TRIM_RUN_B unset imports the modules of the released flow: no module of run B and no wrist fit comes with them."""
        code = ('import sys, trimstack.carry, trimstack.policy, trimstack.engine, trimstack.insert_cont, trimstack.launch_check\n'
                'print("MODULES", *sorted(n.split(".")[1] for n in sys.modules if n.startswith(("trimstack.run_b", "trimstack.wrist_fit", "trimstack.slot_plan"))))')
        env = {k: v for k, v in os.environ.items() if k not in ('TRIM_RUN_B', 'TRIM_WRIST_FIT')}
        tree = os.path.dirname(os.path.dirname(os.path.abspath(RL.__file__)))
        out = subprocess.run([sys.executable, '-B', '-c', code], cwd=tree, env=env, capture_output=True, text=True, timeout=120)
        self.assertEqual(out.returncode, 0, out.stderr[-800:])
        self.assertEqual([l for l in out.stdout.splitlines() if l.startswith('MODULES')], ['MODULES'])


class Start(unittest.TestCase):
    GOOD = dict(TRIM_RUN_B='1', TRIM_INSERT_CONT='insert', TRIM_INSERT_STATE='own', TRIM_INSERT_ARM_PATH='constant', TRIM_INSERT_NO_RETARGET='1',
                TRIM_INSERT_TAKEOVER_H='1', TRIM_DEST_FIT_IMU_YAW='1', TRIM_WRIST_FIT='1')

    def test_each_setting_is_refused_by_its_name(self):
        r = RL.start_rules(self.GOOD)
        self.assertEqual((r['cap_s'], r['late'], r['run_s']), (90., 'refuse', 94.))
        self.assertEqual(RL.start_rules(dict(self.GOOD, TRIM_RUN_B_LATE='mark'))['late'], 'mark')
        for k in self.GOOD:
            if k != 'TRIM_RUN_B':
                with self.assertRaisesRegex(ValueError, 'needs ' + k):
                    RL.start_rules({a: b for a, b in self.GOOD.items() if a != k})
        for k, v in (('TRIM_INSERT_STATE', 'truth'), ('TRIM_INSERT_KI_ATT', '0.5'), ('TRIM_RUN_B_DEPTH', 'half'), ('TRIM_RUN_B_LATE', 'wait'),
                     ('TRIM_RUN_B_CAP_S', '20'), ('TRIM_RUN_B_CAP_S', 'nan'), ('TRIM_RUN_B_CAP_S', 'x')):
            with self.assertRaisesRegex(ValueError, k):
                RL.start_rules(dict(self.GOOD, **{k: v}))

    def test_launch_check_and_carry_use_the_same_rules(self):
        from . import carry, launch_check
        self.assertEqual(carry.insert_timing_rules(self.GOOD, True), dict(arm_t=2., hold_s=94., rest_s=None))
        text = lambda env: ' | '.join(x for tag, x in launch_check.check(env) if tag == 'REFUSED')
        good = dict(self.GOOD, TRIM_TRANSIT_TEST='1', TRIM_TRANSIT_NOBACK='1', TRIM_LEFT_FOLD='1', TRIM_INSERT_STAND_S='100')
        self.assertNotRegex(text(good), 'run B|stand time|start timing')
        self.assertIn('needs TRIM_WRIST_FIT', text(dict(good, TRIM_WRIST_FIT='0')))
        self.assertIn('must exceed the 3 s deadline', text(dict(good, TRIM_INSERT_STAND_S='90')))
        self.assertIn('TRIM_RUN_B must be unset, rest or 1', text(dict(good, TRIM_RUN_B='2')))


if __name__ == '__main__':
    unittest.main()
