"""Unit tests for REPLAN_NOTES items A to C (left-arm offset, settle-and-replan, rehearsal truncation). All defaults are off.

Model checks need TRIM_ROOT and TRIM_MODELS; they skip with the reason otherwise. The helper checks need no model.
"""
import os
import types
import unittest

import numpy as np
from scipy.spatial.transform import Rotation

from trimstack import insert_bench as IB


def _quat_wxyz(R):
    x = R.as_quat()
    return np.array([x[3], x[0], x[1], x[2]])


class FlagDefaults(unittest.TestCase):
    def test_defaults_are_off(self):
        self.assertEqual(IB.LEFT_OFF_RAD, 0.0)
        self.assertIsNone(IB.SETTLE_REPLAN_S)
        self.assertFalse(IB.REHEARSAL_END_INSERT)
        self.assertFalse(IB.RACK_NONCOLLIDE)
        self.assertEqual(IB.LEFT_RAMP_S, 2.0)
        self.assertEqual(IB.SETTLE_REPLAN_DY, 0.0)


class LeftRamp(unittest.TestCase):
    def test_zero_before_start_and_none(self):
        self.assertEqual(IB.left_ramp(5.0, None, 2.0), 0.0)
        self.assertEqual(IB.left_ramp(0.5, 1.0, 2.0), 0.0)

    def test_linear_then_flat(self):
        self.assertAlmostEqual(IB.left_ramp(1.0, 0.0, 2.0), 0.5)
        self.assertAlmostEqual(IB.left_ramp(2.0, 0.0, 2.0), 1.0)
        self.assertEqual(IB.left_ramp(9.0, 0.0, 2.0), 1.0)


class LeftOffset(unittest.TestCase):
    def test_no_offset_returns_same_object(self):
        p = np.zeros(43)
        self.assertIs(IB.apply_left_offset(p, 15, 0.0, 1.0), p)
        self.assertIs(IB.apply_left_offset(p, 15, 0.15, 0.0), p)
        self.assertIs(IB.apply_left_offset(p, None, 0.15, 1.0), p)

    def test_adds_only_to_index_and_does_not_mutate(self):
        p = np.arange(43, dtype=float)
        out = IB.apply_left_offset(p, 15, 0.15, 0.5)
        self.assertAlmostEqual(out[15], 15 + 0.075)
        self.assertTrue(np.allclose(np.delete(out, 15), np.delete(p, 15)))
        self.assertEqual(p[15], 15.0)


class PolicyBase(unittest.TestCase):
    ref = np.array([-0.45, 0.0725, 0.78567367, 0.99954546, 0.00130672, -0.03011928, 0.00003938])

    def test_no_change_gives_reference(self):
        cap = np.array([1.0, 2.0, 0.3, 1.0, 0.0, 0.0, 0.0])
        out = IB.policy_base(self.ref, cap, cap)
        self.assertTrue(np.allclose(out, self.ref, atol=1e-9))

    def test_translation_change_is_added(self):
        cap = np.array([1.0, 2.0, 0.3, 1.0, 0.0, 0.0, 0.0])
        now = cap + np.array([0.01, -0.02, 0.003, 0.0, 0.0, 0.0, 0.0])
        out = IB.policy_base(self.ref, cap, now)
        self.assertTrue(np.allclose(out[:3], self.ref[:3] + np.array([0.01, -0.02, 0.003]), atol=1e-12))

    def test_rotation_change_composes_with_reference(self):
        cap = np.array([0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0])
        R_now = Rotation.from_euler('z', 0.05)
        now = np.r_[0.0, 0.0, 0.0, _quat_wxyz(R_now)]
        out = IB.policy_base(self.ref, cap, now)
        R_ref = Rotation.from_quat([self.ref[4], self.ref[5], self.ref[6], self.ref[3]])
        expected = R_now * R_ref
        got = Rotation.from_quat([out[4], out[5], out[6], out[3]])
        self.assertLess((expected.inv() * got).magnitude(), 1e-9)


class LateralTarget(unittest.TestCase):
    """--settle-replan-dy shifts the planner's opening centre line y_c only (the record keeps both values)."""

    def test_default_is_zero(self):
        self.assertEqual(IB.SETTLE_REPLAN_DY, 0.0)


class Truncation(unittest.TestCase):
    def test_keeps_up_to_insert(self):
        segs = [('align at mouth', 1, 0, 0), ('insert', 1, 0, 0), ('set-down', 1, 0, 0), ('release', 1, 0, 0), ('retract', 1, 0, 0)]
        out = IB.truncate_to_insert(segs)
        self.assertEqual([s[0] for s in out], ['align at mouth', 'insert'])

    def test_refuses_without_insert(self):
        with self.assertRaises(ValueError):
            IB.truncate_to_insert([('align at mouth', 1, 0, 0)])


class SettleRefusal(unittest.TestCase):
    """With no planted base (or no settle capture) the hook must refuse: one still hold at the last command, no planner call."""

    def test_refusal_holds_last_command(self):
        saved = IB.SETTLE_REPLAN_S
        IB.SETTLE_REPLAN_S = 4.5
        try:
            self._check_refusal()
        finally:
            IB.SETTLE_REPLAN_S = saved

    def _check_refusal(self):
        last = np.linspace(0.0, 1.0, 43)
        lastf = np.zeros(43)
        bench = types.SimpleNamespace(d=types.SimpleNamespace(time=3.0, qpos=np.zeros(50)), planted=None, stand=None, raise_pose0=None, last_cmd=None, last_off=np.zeros(43), last_left=np.zeros(43),
                                      base_comp=None, reest_prev_cmd=last, reest_prev_ff=lastf, replan_stopped=False,
                                      in_hand=lambda: np.eye(4))
        settle = IB.make_settle_replan('/nonexistent', {'id': 'x'}, 'D01', np.zeros(50), IB.RAISE_PLAN_BASE_REF, inhand='standin', base_mode='standin')
        segs = settle(bench, [('align at mouth', 1.0, np.zeros((2, 43)), np.zeros((2, 43)))])
        self.assertEqual(len(segs), 1)
        self.assertEqual(segs[0][0], 'replan refused hold')
        self.assertTrue(np.allclose(segs[0][2][0], last))
        self.assertEqual(bench.settle_rec['ok'], False)
        self.assertIn('refused', bench.settle_rec['action'])
        self.assertIsNone(bench.settle_rec['truth_evaluation_only'])


@unittest.skipUnless(os.environ.get('TRIM_ROOT') and os.environ.get('TRIM_MODELS'), 'model checks need TRIM_ROOT and TRIM_MODELS')
class LeftArmIndex(unittest.TestCase):
    def test_left_shoulder_pitch_resolves_to_its_motor_index(self):
        m = IB.model(IB.scene_for('S15', 'standard', True, IB.ROOT))
        names = [m.joint(int(m.actuator_trnid[a, 0])).name for a in range(m.nu)]
        k = names.index('left_shoulder_pitch_joint')
        self.assertEqual(m.nu, 43)
        self.assertEqual(int(m.actuator_trnid[k, 0]), m.joint('left_shoulder_pitch_joint').id)
        self.assertTrue(all(n.startswith('left_') for n in IB.LEFT_ARM_NAMES))
        self.assertEqual(len(set(IB.LEFT_ARM_NAMES)), 7)


class SwitchContinuity(unittest.TestCase):
    """The plan starts from the last command: start = last_cmd - off; planned = start - left; run() adds left and off back, so
    the first commanded target equals the last one (zero correction at the switch)."""

    def test_first_command_equals_last_command(self):
        rng = np.random.default_rng(7)
        last_cmd = rng.normal(size=43) * 0.3
        off = rng.normal(size=43) * 0.01
        left = np.zeros(43)
        left[15] = 0.15
        start = last_cmd - off                  # planner input (keeps the left offset and the correction)
        planned_seg = start - left              # returned postures: left removed
        first_target = planned_seg + left + off + 0.0   # run(): planned + left, then target = planned + off (+ new correction 0)
        self.assertLess(float(np.max(np.abs(first_target - last_cmd))), 1e-12)

    def test_planning_hold_holds_last_planned_posture(self):
        planned_last = np.linspace(-0.2, 0.2, 43)
        hold = np.repeat(planned_last[None], 2, 0)
        self.assertTrue(np.all(hold == planned_last))


class RackExcludes(unittest.TestCase):
    """--rehearsal-rack-noncollide: the excludes touch robot and held-part bodies against rack bodies only."""

    @unittest.skipUnless(os.environ.get('TRIM_ROOT') and os.environ.get('TRIM_MODELS'), 'model checks need TRIM_ROOT and TRIM_MODELS')
    def test_other_parts_not_excluded(self):
        import re
        xml = IB.scene_for('S15', 'standard', True, IB.ROOT)
        m0 = IB.model(xml)
        out = IB.rack_exclude_xml(xml, m0)
        pairs = re.findall(r'<exclude body1="([^"]+)" body2="([^"]+)"/>', out)
        self.assertGreater(len(pairs), 0)
        other_parts = set(m0.body(m0.geom_bodyid[g]).name for g in range(m0.ngeom) if IB.classify(m0, g) == 'part')
        other_parts.discard(IB.BENCH_PART)
        named = set(a for a, _ in pairs) | set(b for _, b in pairs)
        self.assertFalse(named & other_parts)
        self.assertIn(IB.BENCH_PART, set(a for a, _ in pairs))
        rack = set(m0.body(m0.geom_bodyid[g]).name for g in range(m0.ngeom) if IB.classify(m0, g) == 'rack')
        self.assertTrue(set(b for _, b in pairs) <= rack)



# ---- REPLAN amendment 5: the settle-replan hook (real make_settle_replan) driven through the composer sum --------------
# The fakes below replace only the planner (InsertPlanner) and the bench state the hook reads; the hook itself is the real
# function. The composer sum mirrors Bench.run: command = trajectory + left + base-comp + grip, then + wrist offset (off).

DT_TEST = 0.01
_TSTD = np.eye(4)
_TSTD[:3, :3] = Rotation.from_euler('xyz', [0.2, -0.1, 0.4]).as_matrix()     # non-identity in-hand stand-in
_TSTD[:3, 3] = [0.01, -0.02, 0.03]


class _FakeArm:
    ik_restart = None


class _FakePlanner:
    """Stands in for InsertPlanner: fixed segments, fixed clearances (metres)."""
    segs = []
    hand_mm = 20.0
    part_mm = 20.0
    raise_exc = None
    calls = []

    def __init__(self, root, dest, base, **kw):
        self.y_c = 0.0
        self.arm = _FakeArm()
        self.T_wp = None
        self.report = {'stages': [{'stage': 'align at mouth', 'hand_rack_min_mm': _FakePlanner.hand_mm}]}

    def plan(self, q_now, T, cand, **kw):
        _FakePlanner.calls.append(np.array(q_now, float))
        _FakePlanner.T_seen = np.array(T, float)
        if _FakePlanner.raise_exc is not None:
            raise _FakePlanner.raise_exc
        return [tuple(s) for s in _FakePlanner.segs]

    seen = []

    def _hand_rack(self, q):
        _FakePlanner.seen.append(np.array(q, float))
        return _FakePlanner.hand_mm * 1e-3

    def _clearance_in_hand(self, q):
        _FakePlanner.seen.append(np.array(q, float))
        return (_FakePlanner.part_mm * 1e-3, None)


class _FakeCap:
    def __init__(self, standoff=None):
        self.standoff = np.zeros(3) if standoff is None else np.asarray(standoff, float)
        self.captures = []

    def _fk(self, base, q43):
        # deterministic stand-in for the wrist FK: a function of the arm joints only (the waist does not move it here)
        return np.asarray(q43, float)[20:23].copy(), np.eye(3)

    def capture_pose(self, t, base7):
        self.captures.append((float(t), np.asarray(base7, float).copy()))


class _FakeStand:
    imu = np.array([1.0, 0.0, 0.0, 0.0])


class _FakePlanted:
    slips = 0

    def __init__(self):
        self.base = np.array([0.0, 0.0, 0.79, 1.0, 0.0, 0.0, 0.0])

    def pose7(self, imu):
        return self.base.copy()


def _rows(a, b, n=3):
    """Two-row (or n-row) posture segment from a to b (motor order), as the planner returns them."""
    return np.stack([a + (b - a) * k / (n - 1) for k in range(n)])


def _composer(traj, left, comp, grip, off):
    """The four-term sum, in the order Bench.run uses: (trajectory + left + base-comp) + grip, then + wrist offset."""
    planned = np.asarray(traj, float) + left
    planned = planned + comp
    planned = planned + grip
    return planned + off


def _drive(segs, L, G, comp_fn, off_fn):
    """Tick-by-tick run of hook output: returns the composed command per tick (DT_TEST steps) and the stage index per tick.
    comp_fn / off_fn give the correction terms per tick (zero here unless a test sets them)."""
    cmds, stage_of = [], []
    for si, (name, seconds, rows, ff) in enumerate(segs):
        rows = np.asarray(rows, float)
        n = max(2, int(round(seconds / DT_TEST)))
        for k in range(n):
            t = (k + 1) * DT_TEST
            u = min(1.0, t / seconds)
            traj, _ = IB._at_u(rows, np.asarray(ff, float), u) if len(rows) > 1 else (rows[0], None)
            g = G if name in IB.GRIP_CMD_STAGES else np.zeros(43)
            cmds.append(_composer(traj, L, comp_fn(len(cmds)), g, off_fn(len(cmds))))
            stage_of.append(si)
    return np.array(cmds), stage_of


def _fake_bench(q_last, L, G, off, base_drift_m=0.03, standoff=None):
    d = types.SimpleNamespace(time=8.0, qpos=np.zeros(50))
    d.qpos[:7] = [0.1, -0.2, 0.79, np.cos(0.15), 0.0, 0.0, np.sin(0.15)]     # non-identity attitude (yaw 0.3 rad)
    planted = _FakePlanted()
    planted.base = planted.base + np.array([base_drift_m, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0])
    b = types.SimpleNamespace(
        d=d, planted=planted, stand=_FakeStand(), raise_pose0=np.array([0.0, 0.0, 0.79, 1.0, 0.0, 0.0, 0.0]),
        last_cmd=q_last.copy(), last_off=off.copy(), last_left=L.copy(), last_grip=G.copy(), off=off.copy(),
        base_comp=_FakeCap(standoff), reest_prev_cmd=q_last.copy(), reest_prev_ff=np.zeros(43), replan_stopped=False,
        keep_comp_free=False, order=np.arange(43), in_hand=lambda: _TSTD.copy(), settle_rec=None,
        gate_buf=[(t, planted.base.copy(), 0) for t in np.arange(6.0, 8.0 + 1e-9, 0.01)], gate=None)
    return b


def _cand():
    return {'id': 'part1_test', 'T_part_hand': np.eye(4)}


class SettleHookComposer(unittest.TestCase):
    """The real make_settle_replan with fake planner and bench state; the composer sum drives the returned segments."""

    def setUp(self):
        self._saved = (IB.InsertPlanner, IB.SETTLE_REPLAN_S, IB.SETTLE_REPLAN_DY, IB.REHEARSAL_END_INSERT)
        IB.InsertPlanner = _FakePlanner
        IB.SETTLE_REPLAN_S = 4.5
        IB.SETTLE_REPLAN_DY = 0.0
        IB.REHEARSAL_END_INSERT = False
        _FakePlanner.raise_exc = None
        _FakePlanner.hand_mm, _FakePlanner.part_mm = 20.0, 20.0
        _FakePlanner.calls = []
        _FakePlanner.seen = []
        rng = np.random.default_rng(11)
        self.q_last = rng.normal(size=43) * 0.2
        self.L = np.zeros(43)
        self.L[15] = 0.15                               # left shoulder pitch (motor index 15 in this test)
        self.G = np.zeros(43)
        self.G[-7:] = rng.normal(size=7) * 0.05         # grip term (fingers only)
        self.off = np.zeros(43)
        self.off[29:36] = rng.normal(size=7) * 0.02     # wrist correction (right arm)
        self.comp = rng.normal(size=43) * 0.001         # base-comp term (not used by the hold itself)
        # the last composed command is trajectory + left + comp + grip + off
        self.traj_last = self.q_last
        self.q_cmd = _composer(self.traj_last, self.L, self.comp, self.G, self.off)
        self.plan_first = self.traj_last + 0.02 * rng.normal(size=43) * (np.arange(43) < 29)   # new plan start (motor order)
        self.plan_rows = _rows(self.plan_first, self.plan_first + 0.05 * np.sign(rng.normal(size=43)) * (np.arange(43) < 29), 5)
        self.ff = np.zeros((5, 43))

    def tearDown(self):
        IB.InsertPlanner, IB.SETTLE_REPLAN_S, IB.SETTLE_REPLAN_DY, IB.REHEARSAL_END_INSERT = self._saved

    def _segs_plan(self, extra=()):
        # the planner returns: align at mouth, insert, then (for the full path) set-down, release, retract
        base = [('align at mouth', 1.0, self.plan_rows + self.L, self.ff), ('insert', 1.0, _rows(self.plan_rows[-1] + self.L, self.plan_rows[-1] + self.L + 0.01, 3), np.zeros((3, 43)))]
        _FakePlanner.segs = base + list(extra)

    def _hook(self, bench, base_mode='standin', base_err=None, inhand_err=None, waist_hold=False):
        settle = IB.make_settle_replan('/nonexistent', _cand(), 'D01', np.zeros(50), IB.RAISE_PLAN_BASE_REF, inhand='standin',
                                       base_mode=base_mode, base_err=base_err, inhand_err=inhand_err, waist_hold=waist_hold)
        return settle(bench, [])

    def _bench(self, **kw):
        b = _fake_bench(self.q_cmd, self.L, self.G, self.off.copy(), **kw)
        b.last_cmd = self.q_cmd.copy()
        return b

    def test_freeze_hold_equals_last_command_with_every_term_once(self):
        self._segs_plan()
        b = self._bench()
        segs = self._hook(b)
        self.assertTrue(b.settle_rec['ok'], b.settle_rec.get('action'))
        self.assertEqual(segs[0][0], 'planning hold')
        hold = np.asarray(segs[0][2], float)[0]
        # the hold trajectory holds q_last minus the left and grip terms; the composer adds them back once
        self.assertLess(float(np.max(np.abs(hold - (self.q_cmd - self.L - self.G)))), 1e-12)
        first = _composer(hold, self.L, 0.0, self.G, 0.0)
        self.assertLess(float(np.max(np.abs(first - self.q_cmd))), 1e-12)
        # planner input: frozen posture with the left term, fingers without the grip term; base is the policy base
        q_in = _FakePlanner.calls[0]
        self.assertLess(float(np.max(np.abs(q_in[7:50] - (self.q_cmd - self.G)))), 1e-12)
        # amend. 6 (standin): the planning base is the truth at the replan instant (zero error)
        self.assertLess(float(np.max(np.abs(q_in[:7] - b.d.qpos[:7]))), 1e-12)
        self.assertLess(float(np.max(np.abs(np.asarray(b.settle_rec['plan_base_used']) - b.d.qpos[:7]))), 1e-12)
        # the clearance of the bridge start is taken on the composed command (q_last)
        self.assertTrue(any(np.allclose(q[7:50], self.q_cmd, atol=1e-12) for q in _FakePlanner.seen))

    def test_correction_restarts_from_zero_and_one_capture(self):
        self._segs_plan()
        b = self._bench()
        self._hook(b)
        self.assertTrue(np.all(b.off == 0.0))
        self.assertEqual(len(b.base_comp.captures), 1)
        self.assertLess(float(np.max(np.abs(b.base_comp.captures[0][1] - b.planted.base))), 1e-12)

    def test_continuous_command_and_rate_limit_across_bridge_and_plan(self):
        self._segs_plan()
        b = self._bench(base_drift_m=0.03)
        segs = self._hook(b)
        cmds, stage_of = _drive(segs, self.L, self.G, lambda k: 0.0, lambda k: 0.0)
        self.assertLess(float(np.max(np.abs(cmds[0] - self.q_cmd))), 1e-9)        # first tick is q_last
        bridge_k = [i for i, s in enumerate(stage_of) if segs[s][0] == 'bridge']
        self.assertTrue(bridge_k)
        # the bridge peak joint rate is 0.5 rad/s (D already contains the 1.5 peak factor): per tick, per joint
        bridge_steps = [float(np.max(np.abs(cmds[i + 1] - cmds[i]))) for i in bridge_k[:-1]]
        self.assertLess(max(bridge_steps), 0.5 * DT_TEST + 1e-6)
        # switch: the last bridge tick and the first plan tick differ by one tick step only
        sw = [i for i in range(1, len(stage_of)) if stage_of[i] != stage_of[i - 1]]
        for i in sw:
            self.assertLess(float(np.max(np.abs(cmds[i] - cmds[i - 1]))), 0.75 * DT_TEST + 1e-9)

    def test_switch_hand_motion_is_zero_by_construction(self):
        self._segs_plan()
        b = self._bench()
        segs = self._hook(b)
        names = [s[0] for s in segs]
        self.assertEqual(names[:2], ['planning hold', 'bridge'])
        bridge = segs[1]
        end = _composer(np.asarray(bridge[2], float)[-1], self.L, 0.0, self.G, 0.0)
        plan0 = _composer(np.asarray(segs[2][2], float)[0], self.L, 0.0, self.G, 0.0)
        self.assertLess(float(np.max(np.abs(end - plan0))), 1e-12)               # bridge end is the plan first posture
        # the planner's first posture after the left term is removed once: it is the plan's own first row
        self.assertLess(float(np.max(np.abs(np.asarray(segs[2][2], float)[0] - self.plan_rows[0]))), 1e-9)
        self.assertLess(float(np.max(np.abs(np.asarray(bridge[2], float)[-1] - np.asarray(segs[2][2], float)[0]))), 1e-12)
        self.assertLess(float(np.max(np.abs(np.asarray(bridge[2], float)[0] - (self.q_cmd - self.L - self.G)))), 1e-12)

    def test_planner_refusal_holds_without_motion(self):
        self._segs_plan()
        _FakePlanner.raise_exc = IB.Unreachable('test refusal')
        b = self._bench()
        segs = self._hook(b)
        self.assertEqual([s[0] for s in segs], ['replan refused hold'])
        self.assertFalse(b.settle_rec['ok'])
        self.assertTrue(b.keep_comp_free)
        cmds, _ = _drive(segs, self.L, self.G, lambda k: 0.0, lambda k: 0.0)
        self.assertLess(float(np.max(np.abs(cmds - self.q_cmd))), 1e-12)        # no motion, nothing re-added

    def test_bridge_clearance_refusal_holds_without_motion(self):
        self._segs_plan()
        _FakePlanner.part_mm = 5.0                       # part to rack below 10 mm along the bridge
        b = self._bench(base_drift_m=0.03)
        segs = self._hook(b)
        self.assertEqual([s[0] for s in segs], ['replan refused hold'])
        self.assertIn('clearance', b.settle_rec['refusal_detail'])
        cmds, _ = _drive(segs, self.L, self.G, lambda k: 0.0, lambda k: 0.0)
        self.assertLess(float(np.max(np.abs(cmds - self.q_cmd))), 1e-12)

    def test_bridge_too_long_is_refused(self):
        self._segs_plan()
        self.plan_rows = self.plan_rows.copy()
        far = np.zeros((5, 43)) + self.traj_last
        far[:, 0] = self.traj_last[0] + 1.2              # 1.2 rad on one joint: 3.6 s at the reference speed
        _FakePlanner.segs = [('align at mouth', 1.0, far + self.L, np.zeros((5, 43)))]
        b = self._bench()
        segs = self._hook(b)
        self.assertEqual([s[0] for s in segs], ['replan refused hold'])
        self.assertIn('exceeds', b.settle_rec['refusal_detail'])

    def test_hand_clearance_refusal_holds_without_motion(self):
        self._segs_plan()
        _FakePlanner.hand_mm = 5.0                        # hand to rack below 10 mm along the bridge
        b = self._bench(base_drift_m=0.03)
        segs = self._hook(b)
        self.assertEqual([s[0] for s in segs], ['replan refused hold'])
        self.assertIn('clearance', b.settle_rec['refusal_detail'])
        cmds, _ = _drive(segs, self.L, self.G, lambda k: 0.0, lambda k: 0.0)
        self.assertLess(float(np.max(np.abs(cmds - self.q_cmd))), 1e-12)

    def test_latched_guard_freeze_refused(self):
        self._segs_plan()
        b = self._bench()
        b.base_comp.freeze = dict(t=1.0, reason='test')
        segs = self._hook(b)
        self.assertEqual([s[0] for s in segs], ['replan refused hold'])
        self.assertEqual(_FakePlanner.calls, [])
        self.assertEqual(len(b.base_comp.captures), 0)

    def test_standoff_with_settle_replan_refused(self):
        self._segs_plan()
        b = self._bench(standoff=[0.04, 0., 0.])
        segs = self._hook(b)
        self.assertEqual([s[0] for s in segs], ['replan refused hold'])
        self.assertEqual(_FakePlanner.calls, [])        # no planner call

    def test_no_set_down_or_release_in_rehearsal(self):
        self._segs_plan(extra=[('set-down', 1.0, self.plan_rows, self.ff), ('release', 1.0, self.plan_rows, self.ff),
                               ('retract', 1.0, self.plan_rows, self.ff)])
        saved = IB.REHEARSAL_END_INSERT
        IB.REHEARSAL_END_INSERT = True
        try:
            b = self._bench()
            segs = self._hook(b)
        finally:
            IB.REHEARSAL_END_INSERT = saved
        names = [s[0] for s in segs]
        self.assertEqual(names[-1], 'insert')
        self.assertFalse(any(n in ('set-down', 'release', 'retract') for n in names))

    def test_bridge_duration_rule(self):
        D, big = IB.bridge_duration(np.zeros(43), np.r_[np.full(29, 0.1), np.zeros(14)])
        self.assertAlmostEqual(D, IB.BRIDGE_MIN_S)              # 0.1 rad: 0.3 s, raised to the 1 s minimum
        D, big = IB.bridge_duration(np.zeros(43), np.r_[np.full(29, 0.5), np.zeros(14)])
        self.assertAlmostEqual(D, 1.5)                          # 1.5 * 0.5 / 0.5
        self.assertAlmostEqual(big, 0.5)


class SettleFingerCheck(unittest.TestCase):
    """The evaluation record of the retract and release finger command (planner's hand function, fake here) is written by the hook."""

    def test_record_has_stage_fingers_for_release_and_retract(self):
        saved = (IB.InsertPlanner, IB.SETTLE_REPLAN_S)
        IB.InsertPlanner, IB.SETTLE_REPLAN_S = _FakePlanner, 4.5
        try:
            _FakePlanner.raise_exc = None
            _FakePlanner.hand_mm = 20.0
            q_last = np.linspace(-0.2, 0.2, 43)
            L, G, off = np.zeros(43), np.zeros(43), np.zeros(43)
            fing_closed = np.full(7, 0.9)
            fing_open = np.full(7, 0.1)
            rows = np.repeat(q_last[None], 3, 0)
            rel = np.repeat(np.r_[q_last[:-7], fing_open][None], 3, 0)
            ret = np.repeat(np.r_[q_last[:-7], fing_closed][None], 3, 0)
            _FakePlanner.segs = [('align at mouth', 1.0, rows, np.zeros((3, 43))), ('release', 1.0, rel, np.zeros((3, 43))),
                                 ('retract', 1.0, ret, np.zeros((3, 43)))]
            bench = _fake_bench(q_last.copy(), L, G, off)
            bench.last_cmd = q_last.copy()
            settle = IB.make_settle_replan('/nonexistent', _cand(), 'D01', np.zeros(50), IB.RAISE_PLAN_BASE_REF, inhand='standin', base_mode='standin')
            settle(bench, [])
            fc = bench.settle_rec['finger_check_evaluation_only']
            self.assertIn('retract', fc)
            self.assertIn('release', fc)
            self.assertEqual(fc['retract']['n'], 3)
            self.assertIsNotNone(fc['retract']['hand_rack_last_release_fingers_mm'])
            self.assertIn('align at mouth', bench.settle_rec['planner_stage_hand_rack_mm'])
        finally:
            IB.InsertPlanner, IB.SETTLE_REPLAN_S = saved



class SettleBaseModes(unittest.TestCase):
    """REPLAN amendment 6, through the real hook: planning base modes, base and in-hand error arguments, the hand-log frame."""

    def setUp(self):
        self._saved = (IB.InsertPlanner, IB.SETTLE_REPLAN_S)
        IB.InsertPlanner = _FakePlanner
        IB.SETTLE_REPLAN_S = 4.5
        _FakePlanner.raise_exc = None
        _FakePlanner.hand_mm, _FakePlanner.part_mm = 20.0, 20.0
        _FakePlanner.calls = []
        _FakePlanner.seen = []
        self.q_last = np.linspace(-0.2, 0.2, 43)
        self.L, self.G, self.off = np.zeros(43), np.zeros(43), np.zeros(43)
        self.L[15] = 0.15
        _FakePlanner.segs = [('align at mouth', 1.0, np.repeat(self.q_last[None], 3, 0), np.zeros((3, 43)))]

    def tearDown(self):
        IB.InsertPlanner, IB.SETTLE_REPLAN_S = self._saved

    def _run(self, base_mode, base_err=None, inhand_err=None):
        b = _fake_bench(self.q_last.copy(), self.L, self.G, self.off.copy(), base_drift_m=0.03)
        b.last_cmd = self.q_last.copy()
        settle = IB.make_settle_replan('/nonexistent', _cand(), 'D01', np.zeros(50), IB.RAISE_PLAN_BASE_REF, inhand='standin',
                                       base_mode=base_mode, base_err=base_err, inhand_err=inhand_err)
        settle(b, [])
        return b

    def test_standin_base_is_truth_at_capture_exactly(self):
        b = self._run('standin')
        self.assertTrue(b.settle_rec['ok'])
        self.assertLess(float(np.max(np.abs(_FakePlanner.calls[0][:7] - b.d.qpos[:7]))), 1e-12)
        self.assertEqual(b.settle_rec['settle_base_source'], 'standin')

    def test_nominal_base_is_policy_base(self):
        b = self._run('nominal')
        pb = IB.policy_base(IB.RAISE_PLAN_BASE_REF, b.raise_pose0, b.planted.base)
        self.assertLess(float(np.max(np.abs(_FakePlanner.calls[0][:7] - pb))), 1e-12)
        self.assertLess(float(np.max(np.abs(np.asarray(b.settle_rec['plan_base_used']) - pb))), 1e-12)

    def test_base_error_is_additive_in_the_world_frame(self):
        err = [10., -5., 2., 1.5, -1.0, 2.0]
        b = self._run('standin', base_err=err)
        truth = b.d.qpos[:7]
        got = _FakePlanner.calls[0][:7]
        self.assertLess(float(np.max(np.abs(got[:3] - (truth[:3] + 1e-3 * np.array([10., -5., 2.]))))), 1e-12)
        R_got = Rotation.from_quat([got[4], got[5], got[6], got[3]])
        R_t = Rotation.from_quat([truth[4], truth[5], truth[6], truth[3]])
        R_exp = Rotation.from_euler('xyz', [1.5, -1.0, 2.0], degrees=True) * R_t      # world-frame error applied on the left
        self.assertLess((R_exp.inv() * R_got).magnitude(), 1e-9)
        R_wrong = R_t * Rotation.from_euler('xyz', [1.5, -1.0, 2.0], degrees=True)
        self.assertGreater((R_wrong.inv() * R_got).magnitude(), 1e-3)           # the other order is not what the code does
        self.assertEqual(b.settle_rec['settle_base_error_mm_deg'], err)

    def test_inhand_error_is_part_frame_and_zero_error_is_identity(self):
        b0 = self._run('standin')
        T0 = _FakePlanner.T_seen.copy()
        self.assertLess(float(np.max(np.abs(T0 - _TSTD))), 1e-12)         # zero error: the stand-in itself
        err = [1., 0., 0., 0., 0., 0.]
        self._run('standin', inhand_err=err)
        T1 = _FakePlanner.T_seen
        E = np.eye(4); E[0, 3] = 0.001
        self.assertLess(float(np.max(np.abs(T1 - _TSTD @ E))), 1e-12)          # part frame: T times the error (right multiply)
        self.assertGreater(float(np.max(np.abs(T1 - E @ _TSTD))), 1e-4)        # not the other order

    def test_hand_log_uses_the_plan_base_used(self):
        b = self._run('standin', base_err=[5., 0., 0., 0., 0., 0.])
        pb = np.asarray(b.settle_rec['plan_base_used'], float)
        self.assertLess(float(np.max(np.abs(pb - _FakePlanner.calls[0][:7]))), 1e-12)
        # the logging function itself: the planned wrist is the FK at the plan base used (base-dependent fake FK)
        seen = []
        class _P:
            def _fk(self, q):
                seen.append(np.array(q[:7], float))
                return (np.array(q[:3], float), np.eye(3))
        class _M:
            def body(self, name):
                return types.SimpleNamespace(id=0)
        fake = types.SimpleNamespace(settle_rec=dict(b.settle_rec), comp_applied=np.zeros(43), P=_P(), m=_M(),
                                     _q_motor=lambda a: np.r_[np.zeros(7), np.asarray(a, float)])
        dd = types.SimpleNamespace(time=9.0, xpos=np.zeros((1, 3)), qpos=np.zeros(50))
        IB.Bench._planned_hand_log(fake, dd, 'replan refused hold', np.zeros(43))
        self.assertLess(float(np.max(np.abs(seen[0] - pb))), 1e-12)       # FK taken at the plan base used
        row = fake.settle_rec['hand_log_evaluation_only'][0]
        self.assertEqual(len(row), 5)

    def test_base_mode_is_required_in_the_factory(self):
        for bad in (None, 'policy', 'Standin'):
            with self.assertRaises(ValueError):
                IB.make_settle_replan('/nonexistent', _cand(), 'D01', np.zeros(50), IB.RAISE_PLAN_BASE_REF, inhand='standin', base_mode=bad)



class FreezeStopsTrajectory(unittest.TestCase):
    """REPLAN amendment 7: a guard freeze latched in a settle run stops the trajectory clock. Through the REAL Bench.run loop
    (real MuJoCo model and planner object; only the stand and the base-comp estimator are stubs)."""

    @unittest.skipUnless(os.environ.get('TRIM_ROOT') and os.environ.get('TRIM_MODELS') and os.environ.get('TRIM_HOLD_RUN')
                         and os.environ.get('TRIM_CANDIDATE_LIB'), 'needs TRIM_ROOT, TRIM_MODELS, TRIM_HOLD_RUN, TRIM_CANDIDATE_LIB')
    def test_freeze_latched_mid_segment_stops_the_clock_and_the_correction(self):
        from trimstack.insert_plan import InsertPlanner
        from trimstack import transfer_place as _tplace
        m = IB.model(IB.scene_for('S15', 'standard', True, IB.ROOT))
        q_hold, T_truth, _ = IB.hold_frames(m, IB.HOLD_RUN)
        P = InsertPlanner(IB.ROOT, 'D01', np.array(IB.RAISE_PLAN_BASE_REF, float), torso_align=np.array([-0.2, 0., 0.]),
                          torso_end=np.array([0.85, 0.30, 0.40]), z_c=_tplace.PLACE_ZC_PART1_D01)
        b = IB.Bench(P, q_hold, T_truth)
        b.corr_on = True
        b.settle_rec = dict(ok=True)

        class _Stand:
            imu = np.array([1.0, 0., 0., 0.])
            ref_tq = None
            def legs(self, d):
                return np.zeros(12)
            class nav:
                class skill:
                    p = np.zeros(2)
        class _Comp:
            standoff = np.zeros(3)
            freeze = None
            n = 0
            def __init__(self, nu):
                self.delta_now = np.zeros(nu)
            def capture_pose(self, t, base7):
                pass
            def delta(self, t, i_tick, quat, odo, planned, order):
                self.n += 1
                if self.n == 40:                      # the guard trips 40 ticks into the segment
                    self.freeze = dict(t=t, reason='test freeze')
                return self.delta_now
            def delta_pose(self, t, i_tick, base, planned, order):
                return self.delta_now
        b.stand = _Stand()
        b.base_comp = _Comp(b.m.nu)
        b.comp_stages = tuple(b.comp_stages) + ('insert',)
        angles = np.repeat(q_hold[7:50][b.order][None], 2, 0)
        ang = angles.copy()
        ang[1, 0] += 0.2                                          # the planned segment moves: the clock must stop before the end
        ff = np.zeros((2, 43))
        times, poses = [], []
        t_start = float(b.d.time)
        IB.mj.mj_forward(b.m, b.d)                                 # the real run starts from a forward pass
        b.run('insert', 0.5, ang, ff, times, poses)
        self.assertIsNotNone(b.freeze_stop)
        self.assertLess(len(times), 500)                          # the 0.5 s segment did not run to its end
        self.assertLess(float(b.d.time) - t_start, 0.5)
        off_at_stop = b.off.copy()
        cmd_at_stop = np.array(b.last_cmd, float)
        # the held command: last_traj with the terms latched; the wrist offset does not move after the stop
        b.run('replan refused hold', 0.2, np.repeat(np.asarray(b.last_traj, float)[None], 2, 0), np.zeros((2, 43)), times, poses)
        self.assertTrue(np.array_equal(b.off, off_at_stop))
        self.assertLess(float(np.max(np.abs(np.asarray(b.last_cmd, float) - cmd_at_stop))), 1e-9)


class FreezeDuringRefusedHold(unittest.TestCase):
    """REPLAN amendment 7 (review round 1, blocking 1): a freeze during a refused hold must not truncate the hold."""

    @unittest.skipUnless(os.environ.get('TRIM_ROOT') and os.environ.get('TRIM_MODELS') and os.environ.get('TRIM_HOLD_RUN')
                         and os.environ.get('TRIM_CANDIDATE_LIB'), 'needs the TRIM_* environment')
    def test_refused_hold_runs_all_ticks_with_freeze_latched(self):
        from trimstack.insert_plan import InsertPlanner
        from trimstack import transfer_place as _tplace
        m = IB.model(IB.scene_for('S15', 'standard', True, IB.ROOT))
        q_hold, T_truth, _ = IB.hold_frames(m, IB.HOLD_RUN)
        P = InsertPlanner(IB.ROOT, 'D01', np.array(IB.RAISE_PLAN_BASE_REF, float), torso_align=np.array([-0.2, 0., 0.]),
                          torso_end=np.array([0.85, 0.30, 0.40]), z_c=_tplace.PLACE_ZC_PART1_D01)
        b = IB.Bench(P, q_hold, T_truth)
        IB.mj.mj_forward(b.m, b.d)
        b.corr_on = True
        b.settle_rec = dict(ok=False)
        b.replan_stopped = True
        class _Comp:
            standoff = np.zeros(3)
            freeze = dict(t=0.0, reason='test: latched before the refused hold')
            def __init__(self, nu):
                self.delta_now = np.zeros(nu)
            def delta(self, *a, **k):
                return self.delta_now
            def delta_pose(self, *a, **k):
                return self.delta_now
        b.base_comp = _Comp(b.m.nu)
        b.reest_prev_cmd = np.asarray(q_hold[7:50], float).copy()
        cmd = np.repeat(np.asarray(q_hold[7:50], float)[None], 200, 0)
        times, poses = [], []
        b.run('replan refused hold', 0.2, cmd, np.zeros((200, 43)), times, poses)
        self.assertIsNone(b.freeze_stop)
        self.assertEqual(len(times), 200)


class SettleWaistHold(unittest.TestCase):
    """REPLAN amendment 8 item A1 (diagnostic): the waist is held at the freeze value through bridge and align (the real hook)."""

    setUp = SettleHookComposer.setUp
    tearDown = SettleHookComposer.tearDown
    _segs_plan = SettleHookComposer._segs_plan
    _hook = SettleHookComposer._hook
    _bench = SettleHookComposer._bench

    def _bench_waist(self):
        b = self._bench()
        names = {a: ('waist_roll_joint' if a in (12, 13, 14) else 'right_elbow_joint') for a in range(43)}
        b.m = types.SimpleNamespace(nu=43, nq=50, actuator_trnid=np.array([[a, 0] for a in range(43)]),
                                    joint=lambda j: types.SimpleNamespace(name=names[j]))
        return b

    def test_waist_held_in_bridge_and_align_only(self):
        self._segs_plan()
        b = self._bench_waist()
        segs = self._hook(b, waist_hold=True)
        self.assertTrue(b.settle_rec['ok'], b.settle_rec.get('action'))
        wi = [12, 13, 14]
        T_hold = self.q_cmd - self.L - self.G
        wh = b.settle_rec['waist_hold']
        self.assertTrue(np.allclose(wh['held'], T_hold[wi], atol=1e-5))
        bridge = [sg for sg in segs if sg[0] == 'bridge'][0]
        self.assertTrue(np.allclose(np.asarray(bridge[2])[-1][wi], T_hold[wi], atol=1e-9))
        align = [sg for sg in segs if sg[0] == 'align at mouth'][0]
        self.assertTrue(np.allclose(np.asarray(align[2])[:, wi], T_hold[wi], atol=1e-9))
        insert = [sg for sg in segs if sg[0] == 'insert'][0]
        self.assertTrue(np.allclose(np.asarray(insert[2]), np.asarray(_FakePlanner.segs[1][2]) - self.L, atol=1e-9))
        self.assertIn('align_to_insert_waist_step_rad', wh)
        self.assertIn('align_wrist_dev_mm_max', wh)
        self.assertIn('DIAGNOSTIC', wh['diagnostic'])

    def test_default_hook_does_not_touch_waist(self):
        self._segs_plan()
        b = self._bench_waist()
        segs = self._hook(b, waist_hold=False)
        self.assertNotIn('waist_hold', b.settle_rec)
        align = [sg for sg in segs if sg[0] == 'align at mouth'][0]
        wi = [12, 13, 14]
        self.assertTrue(np.allclose(np.asarray(align[2])[:, wi], self.plan_rows[:, wi], atol=1e-9))   # planner's own waist


class GatePure(unittest.TestCase):
    """REPLAN amendment 7 item 3: the gate functions (pure, policy-side inputs only)."""

    def _pose(self, x=0.0, yaw=0.0):
        q = [np.cos(yaw / 2), 0, 0, np.sin(yaw / 2)]          # wxyz
        return np.array([x, 0.0, 0.79, q[0], q[1], q[2], q[3]])

    def test_pose_change_units(self):
        dpos, drot = IB.pose_change(self._pose(0.0), self._pose(0.040, np.radians(5.0)))
        self.assertAlmostEqual(dpos, 40.0, places=3)
        self.assertAlmostEqual(drot, 5.0, places=3)

    def test_settled_window_limits(self):
        buf = [(t, self._pose(0.001 * (t - 8.0)), 0) for t in np.arange(6.0, 8.0 + 1e-9, 0.01)]
        ok, pmm, rdeg, why = IB.settled_test(buf, 8.0)
        self.assertTrue(ok, why)
        buf2 = [(t, self._pose(0.030 * (t - 6.0)), 0) for t in np.arange(6.0, 8.0 + 1e-9, 0.01)]   # 60 mm in 2 s
        ok2, _, _, why2 = IB.settled_test(buf2, 8.0)
        self.assertFalse(ok2)
        self.assertIn('settled test', why2)
        ok3, _, _, why3 = IB.settled_test(buf[:5], 8.0)
        self.assertFalse(ok3)
        self.assertIn('not filled', why3)

    def test_validity_reasons(self):
        self.assertEqual(IB.validity_reasons(3.0, 20.0, 4.0, 0.05), [])
        self.assertTrue(any('age' in r for r in IB.validity_reasons(5.5, 0.0, 0.0, 0.0)))
        self.assertTrue(any('planted-foot' in r for r in IB.validity_reasons(1.0, 31.0, 0.0, 0.0)))
        self.assertTrue(any('planted-foot' in r for r in IB.validity_reasons(1.0, 0.0, 6.5, 0.0)))
        self.assertTrue(any('correction' in r for r in IB.validity_reasons(1.0, 0.0, 0.0, 0.09)))
        self.assertEqual(IB.GATE_OFF_MAX_RAD, 0.08)
        self.assertEqual(run_age_limit(), 5.0)


def run_age_limit():
    return IB.GATE_AGE_MAX_S


class GateHook(unittest.TestCase):
    """The gate in the real settle hook: a settled-test refusal moves nothing; a capture sets the validity record."""

    setUp = SettleHookComposer.setUp
    tearDown = SettleHookComposer.tearDown
    _segs_plan = SettleHookComposer._segs_plan
    _hook = SettleHookComposer._hook
    _bench = SettleHookComposer._bench

    def _bench_gate(self, drift_m):
        b = self._bench()
        b.planted = _FakePlanted()
        b.stand = _FakeStand()
        b.gate_buf = [(t, np.array([drift_m * (t - 6.0) / 2.0, 0.0, 0.79, 1.0, 0.0, 0.0, 0.0]), 0)
                      for t in np.arange(6.0, 8.0 + 1e-9, 0.01)]
        return b

    def test_settled_refusal_holds_without_capture(self):
        self._segs_plan()
        b = self._bench_gate(0.08)                     # 80 mm in 2 s
        segs = self._hook(b)
        self.assertFalse(b.settle_rec['ok'])
        self.assertIn('settled test', b.settle_rec['refusal_detail'])
        self.assertIsNone(b.gate)
        self.assertTrue(all(sg[0] == 'replan refused hold' for sg in segs))

    def test_quiet_buffer_sets_capture_record(self):
        self._segs_plan()
        b = self._bench_gate(0.0)
        segs = self._hook(b)
        self.assertTrue(b.settle_rec['ok'], b.settle_rec.get('action'))
        self.assertEqual(b.gate['capture_t'], 8.0)
        self.assertFalse(b.gate['checked'])
        self.assertEqual(b.gate['slips0'], 0)

    def test_gate_is_off_without_settle(self):
        b = IB.Bench.__new__(IB.Bench)
        self.assertIsNone(getattr(b, 'gate_buf', None))


class GateValidityRealLoop(unittest.TestCase):
    """REPLAN amendment 7 item 3 through the REAL Bench.run loop: a validity refusal on the first bridge tick moves nothing."""

    @unittest.skipUnless(os.environ.get('TRIM_ROOT') and os.environ.get('TRIM_MODELS') and os.environ.get('TRIM_HOLD_RUN')
                         and os.environ.get('TRIM_CANDIDATE_LIB'), 'needs the TRIM_* environment')
    def test_bridge_validity_refusal_stops_before_any_tick(self):
        from trimstack.insert_plan import InsertPlanner
        from trimstack import transfer_place as _tplace
        m = IB.model(IB.scene_for('S15', 'standard', True, IB.ROOT))
        q_hold, T_truth, _ = IB.hold_frames(m, IB.HOLD_RUN)
        P = InsertPlanner(IB.ROOT, 'D01', np.array(IB.RAISE_PLAN_BASE_REF, float), torso_align=np.array([-0.2, 0., 0.]),
                          torso_end=np.array([0.85, 0.30, 0.40]), z_c=_tplace.PLACE_ZC_PART1_D01)
        b = IB.Bench(P, q_hold, T_truth)
        IB.mj.mj_forward(b.m, b.d)
        b.corr_on = True
        b.settle_rec = dict(ok=True)
        pose_now = np.array([0.0, 0.0, 0.79, 1.0, 0.0, 0.0, 0.0])

        class _Pl:
            slips = 0
            steps = 0
            def pose7(self, imu):
                return pose_now.copy()

            def step_joints(self, *a, **k):
                return None

        class _Stand:
            imu = np.array([1.0, 0., 0., 0.])
            ref_tq = None
            def legs(self, d):
                return np.zeros(12)
            class nav:
                class skill:
                    p = np.zeros(2)
        b.planted = _Pl()
        b.stand = _Stand()
        b.gate = dict(capture_t=0.0, capture_pose=np.array([0.040, 0.0, 0.79, 1.0, 0.0, 0.0, 0.0]), slips0=0, checked=False)
        times, poses = [], []
        b.run('bridge', 0.5, np.repeat(np.asarray(q_hold[7:50], float)[None], 50, 0), np.zeros((50, 43)), times, poses)
        self.assertTrue(b.gate['checked'])
        self.assertIsNotNone(b.freeze_stop)
        self.assertIn('validity gate', b.freeze_stop['reason'])
        self.assertLess(len(times), 1)


class WaistSpeedLimit(unittest.TestCase):
    """REPLAN amendment 9 (waist speed limit): pure rule, and the real hook stretches the bridge and every planned segment."""

    setUp = SettleHookComposer.setUp
    tearDown = SettleHookComposer.tearDown
    _segs_plan = SettleHookComposer._segs_plan
    _hook = SettleHookComposer._hook
    _bench = SettleHookComposer._bench
    _bench_waist = SettleWaistHold._bench_waist

    def _hook(self, bench, V=0.1):
        settle = IB.make_settle_replan('/nonexistent', _cand(), 'D01', np.zeros(50), IB.RAISE_PLAN_BASE_REF, inhand='standin',
                                       base_mode='standin', waist_speed_limit=V)
        return settle(bench, [])

    def test_peak_rule(self):
        A = np.zeros((3, 43))
        A[1, 12] = 0.3
        A[2, 12] = 0.3
        # 2 intervals, max step 0.3 rad, duration 1 s: peak = 1.5 * 2 * 0.3 / 1 = 0.9 rad/s
        self.assertAlmostEqual(IB.waist_peak_speed(A, 1.0, [12]), 0.9, places=9)
        self.assertAlmostEqual(IB.stretch_factor(0.9, 0.1), 9.0, places=9)
        self.assertEqual(IB.stretch_factor(0.05, 0.1), 1.0)

    def test_gate_reserve_reads_the_base_comp_term(self):
        b = IB.Bench.__new__(IB.Bench)
        b.base_comp = types.SimpleNamespace(acts=np.array([3, 7]))
        b.off = np.zeros(43)                      # the --correct integrator: must not be read
        b.comp_applied = np.zeros(43)
        b.comp_applied[7] = -0.12
        b.off[3] = 0.9
        self.assertAlmostEqual(b.gate_off_max(), 0.12, places=9)
        b.comp_applied = 0.0
        self.assertEqual(b.gate_off_max(), 0.0)

    def test_hook_brings_every_segment_under_the_limit(self):
        self._segs_plan()
        b = self._bench_waist()
        V = 0.05
        segs = self._hook(b, V=V)
        self.assertTrue(b.settle_rec['ok'], b.settle_rec.get('action'))
        wi = [12, 13, 14]
        for sg in segs:
            if sg[0] in ('planning hold', 'replan refused hold'):
                continue
            pk = IB.waist_peak_speed(sg[2], sg[1], wi)
            self.assertLessEqual(pk, V + 1e-9, sg[0])
        rec = b.settle_rec['waist_speed_limit']
        self.assertEqual(rec['limit_rad_s'], V)
        self.assertGreater(rec['bridge_k'], 1.0)          # the stretch is really exercised
        self.assertTrue(any(k > 1.0 for k in rec['segment_k']))
        self.assertAlmostEqual(b.settle_rec['bridge_D_s'], rec['bridge_D_before_s'] * rec['bridge_k'], places=3)

    def test_default_hook_has_no_speed_record(self):
        self._segs_plan()
        b = self._bench_waist()
        settle = IB.make_settle_replan('/nonexistent', _cand(), 'D01', np.zeros(50), IB.RAISE_PLAN_BASE_REF, inhand='standin',
                                       base_mode='standin')
        settle(b, [])
        self.assertNotIn('waist_speed_limit', b.settle_rec)


class ArmOnlyCorrection(unittest.TestCase):
    """REPLAN amendment 10 (R3): the arm-only switch zeroes the waist entries of the correction; nothing else changes."""

    setUp = SettleHookComposer.setUp
    tearDown = SettleHookComposer.tearDown
    _segs_plan = SettleHookComposer._segs_plan
    _bench = SettleHookComposer._bench
    _bench_waist = SettleWaistHold._bench_waist

    def test_zero_waist_columns_real_model(self):
        m = IB.model(IB.scene_for('S15', 'standard', True, IB.ROOT))
        from trimstack.base_comp import correction_joints, latch_waist_columns
        acts = correction_joints(m, True)
        out = np.zeros(m.nu)
        out[acts] = 0.05
        latch = np.zeros(m.nu)
        latch[[a for a in acts if 'waist' in m.joint(m.actuator_trnid[a, 0]).name]] = -0.1
        z = latch_waist_columns(out, acts, m, latch)
        wa = [a for a in acts if 'waist' in m.joint(m.actuator_trnid[a, 0]).name]
        aa = [a for a in acts if a not in wa]
        self.assertGreater(len(wa), 0)
        self.assertTrue(np.all(z[wa] == -0.1))        # the waist is the latched value
        self.assertTrue(np.allclose(z[aa], 0.05))
        self.assertTrue(np.all(out[wa] == 0.05))      # input untouched

    def test_hook_switches_only_when_asked(self):
        self._segs_plan()
        b = self._bench_waist()
        b.base_comp.arm_only = False
        b.base_comp.set_arm_only = lambda: setattr(b.base_comp, 'arm_only', True)
        settle = IB.make_settle_replan('/nonexistent', _cand(), 'D01', np.zeros(50), IB.RAISE_PLAN_BASE_REF, inhand='standin',
                                       base_mode='standin', arm_only_from_capture=False)
        settle(b, [])
        self.assertFalse(b.base_comp.arm_only)
        self._segs_plan()
        b2 = self._bench_waist()
        b2.base_comp.arm_only = False
        b2.base_comp.set_arm_only = lambda: setattr(b2.base_comp, 'arm_only', True)
        settle2 = IB.make_settle_replan('/nonexistent', _cand(), 'D01', np.zeros(50), IB.RAISE_PLAN_BASE_REF, inhand='standin',
                                        base_mode='standin', arm_only_from_capture=True)
        settle2(b2, [])
        self.assertTrue(b2.base_comp.arm_only)
        self.assertIn('arm_only_from_capture_t_s', b2.settle_rec)


class ArmOnlyRealBaseComp(unittest.TestCase):
    """REPLAN amendment 10 (R3) through the REAL BaseComp.delta_pose solve (no simulation): arm-only switch and freeze."""

    def test_arm_only_zeroes_waist_on_solve_and_on_freeze(self):
        from trimstack.base_comp import BaseComp, correction_joints
        m = IB.model(IB.scene_for('S15', 'standard', True, IB.ROOT))
        order = np.array([m.jnt_qposadr[m.actuator_trnid[a, 0]] - 7 for a in range(m.nu)], int)
        planned = np.zeros(m.nu)
        bc = BaseComp(m, every=1, use_waist=True, lead_tau=0.0)
        base0 = np.array([0.0, 0.0, 0.79, 1.0, 0.0, 0.0, 0.0])
        bc.capture_pose(0.0, base0)
        yaw = 0.05
        base_now = np.array([0.0, 0.0, 0.79, np.cos(yaw / 2), 0.0, 0.0, np.sin(yaw / 2)])
        out_full = bc.delta_pose(0.1, 0, base_now, planned, order)
        wa = [a for a in correction_joints(m, True) if 'waist' in m.joint(m.actuator_trnid[a, 0]).name]
        aa = [a for a in correction_joints(m, True) if a not in wa]
        self.assertGreater(float(np.max(np.abs(out_full[wa]))), 0.0)      # the waist is in use with the full correction
        bc.set_arm_only()
        base_after = np.array([0.0, 0.03, 0.79, np.cos(0.04 / 2), 0.0, 0.0, np.sin(0.04 / 2)])   # the base moves after the switch
        out_arm = bc.delta_pose(0.2, 1, base_after, planned, order)
        # 10a: no step at the switch: the waist stays at the value it had before the switch (latched), tick after tick
        self.assertTrue(np.allclose(out_arm[wa], out_full[wa], atol=1e-12))
        self.assertGreater(float(np.max(np.abs(out_arm[aa]))), 0.0)       # the arm still corrects
        bc.freeze = dict(t=0.25, reason='test')
        out_frz = bc.delta_pose(0.3, 2, base_after, planned, order)
        self.assertTrue(np.allclose(out_frz[wa], out_full[wa], atol=1e-12))   # the freeze hold keeps the latched waist

    def test_cap_log_names_the_binding_joint(self):
        from trimstack.base_comp import BaseComp, correction_joints
        m = IB.model(IB.scene_for('S15', 'standard', True, IB.ROOT))
        order = np.array([m.jnt_qposadr[m.actuator_trnid[a, 0]] - 7 for a in range(m.nu)], int)
        planned = np.zeros(m.nu)
        bc = BaseComp(m, every=1, pos_bound=0.5, rot_bound=1.5, use_waist=True, lead_tau=0.0)   # wide bounds so the cap binds
        bc.capture_pose(0.0, np.array([0.0, 0.0, 0.79, 1.0, 0.0, 0.0, 0.0]))
        yaw = 0.8
        big = np.array([0.0, 0.0, 0.79, np.cos(yaw / 2), 0.0, 0.0, np.sin(yaw / 2)])
        bc.delta_pose(0.1, 0, big, planned, order)
        acts = correction_joints(m, True)
        names = [m.joint(m.actuator_trnid[a, 0]).name for a in acts]
        self.assertTrue(bc.cap_joint_log, 'the 0.8 rad base error with wide bounds should hit the 0.15 rad cap')
        t_, name, req, applied = bc.cap_joint_log[0]
        self.assertIn(name, names)
        self.assertLessEqual(abs(applied), 0.15 + 1e-9)
        self.assertGreater(abs(req), 0.15)                                # the requested value is beyond the cap


class GateLogOnly(unittest.TestCase):
    """REPLAN amendment 10c: the validity gate can be evaluated without enforcing it (diagnostic)."""

    def test_flag_plumbed_and_default_enforced(self):
        import inspect
        sig = inspect.signature(IB.make_settle_replan)
        self.assertIs(sig.parameters['gate_enforce'].default, True)
        self.assertTrue(callable(IB.validity_reasons))
        self.assertTrue('--settle-gate-log-only' in open(IB.__file__).read())


class Amend11Flags(unittest.TestCase):
    """REPLAN amendment 11 (R5 SONIC reference frozen, R6 legs hold, stop after align): plumbing and defaults only."""

    def test_flags_plumbed_default_off(self):
        import inspect
        sig = inspect.signature(IB.make_settle_replan).parameters
        for k in ('sonic_ref_frozen', 'legs_hold', 'stop_after_align'):
            self.assertIs(sig[k].default, False)
        src = open(IB.__file__).read()
        for flag in ('--settle-sonic-ref-frozen', '--settle-legs-hold', '--settle-stop-after-align'):
            self.assertIn(flag, src)
        self.assertIn('live_ref_frozen', src)


class StandTestSegments(unittest.TestCase):
    """REPLAN amendment 12: the loaded stand-test segments (ramp to W and the arm posture, then hold), on the real model."""

    def _bench(self):
        m = IB.model(IB.scene_for('S15', 'standard', True, IB.ROOT))
        order = np.array([m.jnt_qposadr[m.actuator_trnid[a, 0]] - 7 for a in range(m.nu)], int)

        class B: pass
        b = B(); b.m = m; b.order = order
        return b

    def test_ramp_reaches_target_within_speed_limit(self):
        b = self._bench()
        T = np.zeros(b.m.nu)
        ff = np.zeros(b.m.nu)
        spec = {'waist': [0.3, -0.2, 0.45], 'arm': {'left_elbow_joint': 0.5}, 'source': 'test'}
        segs, rec = IB.stand_test_segments(b, T, ff, spec)
        ramp, hold = segs
        self.assertEqual(ramp[0], 'stand ramp')
        self.assertEqual(hold[0], 'stand hold')
        self.assertAlmostEqual(hold[1], IB.STAND_HOLD_S)
        names = {b.m.joint(b.m.actuator_trnid[a, 0]).name: a for a in range(b.m.nu)}
        end = ramp[2][1]
        self.assertAlmostEqual(end[names['waist_yaw_joint']], 0.3)
        self.assertAlmostEqual(end[names['waist_pitch_joint']], 0.45)
        self.assertAlmostEqual(end[names['left_elbow_joint']], 0.5)
        self.assertLessEqual(rec['peak_speed_rad_s'], IB.STAND_RAMP_LIMIT_RAD_S + 1e-9)
        self.assertTrue(np.allclose(hold[2][0], end))                 # the hold holds the target

    def test_unknown_joint_is_refused(self):
        b = self._bench()
        with self.assertRaises(ValueError):
            IB.stand_test_segments(b, np.zeros(b.m.nu), np.zeros(b.m.nu), {'waist': [0, 0, 0], 'arm': {'no_such_joint': 1.0}})


class StandTestHoldS(unittest.TestCase):
    """REPLAN amendment 12c: the hold length comes from the JSON (control run) and the frozen reference is allowed with the stand test."""

    def test_hold_length_from_spec(self):
        b = StandTestSegments._bench(self)
        segs, rec = IB.stand_test_segments(b, np.zeros(b.m.nu), np.zeros(b.m.nu), {'waist': [0.0, 0.0, 0.0], 'hold_s': 17.156})
        self.assertAlmostEqual(segs[1][1], 17.156)
        self.assertAlmostEqual(rec['hold_s'], 17.156)
        self.assertLess(rec['ramp_s'], 0.01)                      # no waist change: a zero-length ramp

    def test_spec_validation_rejects_bad_hold(self):
        import tempfile, os, json
        fd, path = tempfile.mkstemp(suffix='.json')
        with os.fdopen(fd, 'w') as fh:
            json.dump({'waist': [0, 0, 0], 'hold_s': -1}, fh)
        try:
            with self.assertRaises(SystemExit):
                IB.stand_test_spec(path)
        finally:
            os.unlink(path)


class PostureSequence(unittest.TestCase):
    """REPLAN amendment 12e: the posture sequence builder (approach, pauses, knots, return) on the real model."""

    def _bench(self):
        return StandTestSegments._bench(self)

    def test_steps_reach_targets_and_chain(self):
        b = self._bench()
        T = np.zeros(b.m.nu)
        spec = {'steps': [{'name': 'stand ramp', 'seconds': 3.0, 'waist': [0.1, 0.0, 0.0], 'arm': {'right_elbow_joint': 0.2}},
                          {'name': 'stand hold', 'seconds': 1.0, 'waist': None, 'arm': {}},
                          {'name': 'stand ramp', 'seconds': 2.0, 'waist': [0.1, 0.0, 0.0], 'arm': {'right_elbow_joint': 0.1}}]}
        segs, rec = IB.sequence_segments(b, T, np.zeros(b.m.nu), spec)
        names = {b.m.joint(b.m.actuator_trnid[a, 0]).name: a for a in range(b.m.nu)}
        self.assertEqual([s[0] for s in segs], ['stand ramp', 'stand hold', 'stand ramp'])
        self.assertAlmostEqual(segs[0][2][1][names['waist_yaw_joint']], 0.1)
        self.assertAlmostEqual(segs[0][2][1][names['right_elbow_joint']], 0.2)
        self.assertTrue(np.allclose(segs[1][2][0], segs[1][2][1]))    # the pause holds
        self.assertAlmostEqual(segs[2][2][1][names['right_elbow_joint']], 0.1)
        self.assertEqual(rec['n_steps'], 3)

    def test_speed_limit_refuses_fast_step(self):
        b = self._bench()
        spec = {'steps': [{'name': 'stand ramp', 'seconds': 0.1, 'waist': [1.0, 0.0, 0.0], 'arm': {}}]}
        with self.assertRaises(ValueError):
            IB.sequence_segments(b, np.zeros(b.m.nu), np.zeros(b.m.nu), spec)

    def test_only_closed_grip_names(self):
        b = self._bench()
        spec = {'steps': [{'name': 'release', 'seconds': 2.0, 'waist': None, 'arm': {}}]}
        with self.assertRaises(ValueError):
            IB.sequence_segments(b, np.zeros(b.m.nu), np.zeros(b.m.nu), spec)

    def test_spec_validation(self):
        import tempfile, os, json
        bad = [{'steps': []}, {'steps': [{'name': 'stand ramp', 'seconds': 0, 'arm': {}}]},
               {'steps': [{'name': 'stand ramp', 'seconds': 1.0, 'arm': {'left_elbow_joint': 0.1}}]}]
        for body in bad:
            fd, path = tempfile.mkstemp(suffix='.json')
            with os.fdopen(fd, 'w') as fh:
                json.dump(body, fh)
            try:
                with self.assertRaises(SystemExit):
                    IB.sequence_spec(path)
            finally:
                os.unlink(path)


class SettleHoldOverride(unittest.TestCase):
    """REPLAN amendment 7 item 4 (DIAGNOSTIC): --settle-hold-override-s replaces the simulated planning hold only."""

    def test_flag_needs_settle_replan_and_range(self):
        import subprocess, sys
        env = dict(os.environ)
        r = subprocess.run([sys.executable, '-B', '-c',
                            "import sys; sys.argv=['x','--settle-hold-override-s','3','--out','/nonexistent/x.json']; import trimstack.insert_bench as B; B.main()"],
                           capture_output=True, text=True, env=env, cwd=os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
        self.assertNotEqual(r.returncode, 0)
        self.assertIn('needs --settle-replan', r.stderr)

    def test_factory_rejects_out_of_range(self):
        for bad in (0.0, -1.0, 10.5, float('nan')):
            with self.assertRaises(ValueError):
                IB.make_settle_replan('/nonexistent', {'id': 'part1', 'T_part_hand': np.eye(4)}, 'D01', np.zeros(50),
                                      np.zeros(7), inhand='standin', base_mode='standin', hold_override_s=bad)


if __name__ == '__main__':
    unittest.main()
