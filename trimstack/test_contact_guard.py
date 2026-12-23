"""ContactGuard tests. The synthetic and reaction tests need only the model (TRIM_ROOT). The recording tests need
GUARD_CASE5C, GUARD_CASE6A and GUARD_CASE7 (bench npz files, read only) and FAIL when they are unset (no silent skip).
Recording states use causal (backward) differences, as the robot would."""
import os
import unittest
from unittest import mock

import numpy as np
import mujoco as mj

from trimstack import contact_guard as CG


def _model():
    root = os.environ.get('TRIM_ROOT')
    if not root:
        raise RuntimeError('set TRIM_ROOT (workcell root with g1_free.xml)')
    return mj.MjModel.from_xml_path(os.path.join(root, 'g1_free.xml'))


def _fake(g, seq):
    """A force sequence for the synthetic tests: the raw signal equals the force (no zero)."""
    def f(*a):
        v = next(seq); g.raw = v; return v
    return f


def _gains(joints=CG.GUARD_JOINTS):
    g = [CG.gain(n) for n in joints]
    return np.array([a for a, _ in g]), np.array([b for _, b in g])


def _guard(m):
    kp, kd = _gains()
    return CG.ContactGuard(m, kp=kp, kd=kd)


def _off(npz_path, arm_cols):
    """Start offset of the law (rad, per guard joint) from the bench log next to the recording (the law applies it
    as kp*(tq+off-q)). Missing or unreadable log: error (no silent zero)."""
    import ast
    import re
    log = npz_path[:-4] + '.log'
    line = [l for l in open(log) if 'start offsets' in l][0]
    table = ast.literal_eval(re.search(r'\{.*?\}', line).group(0))
    return np.array([table[str(c).replace('_joint', '')] for c in arm_cols]) * 1e-3


# 40 mm point (analysis truth, from the front plane x = 0 of the part vertices): zero window is the 1 s before it
T40 = {'case7_s21': 9.6, 'case7_s23': 8.0, 'case7_s24': 8.0, 'case7_s26': 8.0}


def _run(guard, z, off=None, t40=None):
    """Causal states of a recording and the guard run from the recorded path window. off: the law's start offset
    (rad, per guard joint); the commanded torque is kp*(tq+off-q)+kd*(tv-qd). off=None leaves the offset out (the
    test of a missing term). t40: time of the 40 mm point; the per-joint zero is taken over the 1 s before it."""
    dt = float(np.median(np.diff(z['t'])))
    qpos = np.asarray(z['qpos'], float)
    n = len(qpos)
    m = guard.m
    qv = np.zeros((n, m.nv))
    for i in range(1, n):
        mj.mj_differentiatePos(m, qv[i], dt, qpos[i - 1], qpos[i])
    qacc = np.zeros_like(qv)
    qacc[1:] = (qv[1:] - qv[:-1]) / dt
    err = np.asarray(z['arm_err_mrad'], float) * 1e-3          # q - tq
    tq = qpos[:, guard.qadr] - err
    tv = np.zeros_like(tq)
    tv[1:] = (tq[1:] - tq[:-1]) / dt
    t = np.asarray(z['t'], float)
    off = np.zeros(len(guard.qadr)) if off is None else np.asarray(off, float)
    tau = guard.kp * (tq + off - qpos[:, guard.qadr]) + guard.kd * (tv - qv[:, guard.dof])
    if t40 is not None:
        for i in np.where((t >= t40 - 1.0) & (t <= t40))[0]:
            guard.zero_collect(qpos[i], qv[i], qacc[i], tau[i])
        guard.zero_finish()
    guard.activate(float(z['t_path0']))
    out = []
    for i in np.where((t >= float(z['t_path0'])) & (t <= float(z['path_end'])))[0]:
        out.append((t[i], guard.step(t[i], qpos[i], qv[i], qacc[i], tau[i])))
    return out


class Synthetic(unittest.TestCase):
    def test_a_known_wrist_force_is_recovered(self):
        m = _model()
        g = _guard(m)
        d = g.d
        mj.mj_forward(m, d)
        qpos = np.asarray(d.qpos).copy()
        qvel = np.zeros(m.nv)
        F_true = np.array([1.5, -2.0, 0.7])
        mj.mj_fullM(m, d, g.M)
        jp = np.zeros((3, m.nv))
        mj.mj_jacBody(m, d, jp, None, g.wrist)
        tau = np.zeros(m.nv)
        tau[g.dof] = jp[:, g.dof].T @ F_true
        qacc = np.linalg.solve(g.M, tau)
        q8 = qpos[g.qadr]
        with mock.patch.object(CG, 'REG_LAMBDA', 0.0):
            F = g.force(qpos, qvel, qacc, np.zeros(len(g.qadr)))
        self.assertLess(float(np.max(np.abs(F - F_true))), 1e-6)
        F_reg = g.force(qpos, qvel, qacc, np.zeros(len(g.qadr)))
        self.assertLess(float(np.linalg.norm(F_reg - F_true)), 0.5)      # regularization: a small bias only

    def test_non_finite_and_mis_shaped_inputs_are_refused(self):
        m = _model()
        g = _guard(m)
        with self.assertRaises(ValueError):
            g.force(np.zeros(m.nq), np.zeros(m.nv), np.full(m.nv, np.nan), np.zeros(8))
        with self.assertRaises(ValueError):
            g.force(np.zeros(m.nq), np.zeros(m.nv), np.zeros(m.nv), np.zeros(3))

    def test_gains_are_required_and_checked(self):
        m = _model()
        with self.assertRaises(TypeError):
            CG.ContactGuard(m)
        with self.assertRaises(ValueError):
            CG.ContactGuard(m, kp=np.ones(3), kd=np.ones(3))

    def test_a_jump_during_the_baseline_alarms_and_a_constant_offset_does_not(self):
        m = _model()
        g = _guard(m)
        g.activate(0.0)
        seq = iter([np.array([1.5, 0, 0])] * 6)            # below ZERO_MAX_N (2 N norm): a constant offset, not a contact
        g.force = _fake(g, seq)
        for k in range(6):
            self.assertFalse(g.step(0.01 * k, None, None, None, None)['alarm'])     # a constant offset is not a contact
        g3 = _guard(m)
        g3.activate(0.0)
        g3.force = _fake(g3, iter([np.array([2.5, 0, 0])] * 3))
        self.assertTrue(g3.step(0.0, None, None, None, None)['alarm'])
        g2 = _guard(m)
        g2.activate(0.0)
        seq2 = iter([np.zeros(3)] * 4 + [np.array([5.0, 0, 0])] * 3)
        g2.force = _fake(g2, seq2)
        alarms = [g2.step(0.01 * k, None, None, None, None)['alarm'] for k in range(7)]
        self.assertTrue(any(alarms))

    def test_a_non_finite_time_alarms(self):
        m = _model()
        g = _guard(m)
        g.activate(0.0)
        self.assertTrue(g.step(float('nan'), None, None, None, None)['alarm'])
        with self.assertRaises(ValueError):
            g.activate(float('nan'))


class Reaction(unittest.TestCase):
    def test_release_before_the_hold_limit_gives_contact_with_retry(self):
        r = CG.ContactReaction()
        a = r.on_alarm(1.0)
        self.assertEqual(a['cmd'], 'hold')
        self.assertAlmostEqual(a['stop_by'], 1.05)
        self.assertEqual(r.step(1.01, alarm_on=False)['status'], 'hold')
        self.assertEqual(r.step(1.02, alarm_on=False)['status'], 'contact')     # two clear samples (PERSIST)
        self.assertEqual(r.retry()['status'], 'running')

    def test_repeated_alarm_samples_count_one_contact(self):
        r = CG.ContactReaction()
        r.on_alarm(1.0)
        r.on_alarm(1.01)
        r.on_alarm(1.02)
        self.assertEqual(r.contacts, 1)
        self.assertEqual(r.state, 'hold')

    def test_force_above_for_the_hold_limit_backs_off_30_mm_at_half_speed(self):
        r = CG.ContactReaction()
        r.on_alarm(1.0)
        self.assertEqual(r.step(1.1, alarm_on=True)['cmd'], 'hold')
        s = r.step(1.25, alarm_on=True)
        self.assertEqual(s['cmd'], 'back')
        self.assertEqual(s['back_mm'], 30.0)
        self.assertEqual(s['speed_scale'], 0.5)
        self.assertEqual(r.on_alarm(1.3)['cmd'], 'back')          # no recount during the back-off
        self.assertEqual(r.back_done()['status'], 'contact')
        self.assertEqual(r.contacts, 1)

    def test_third_contact_is_a_failure_with_the_arm_held(self):
        r = CG.ContactReaction()
        for k in range(2):
            r.on_alarm(1.0 + k)
            r.step(1.0 + k + 0.1, alarm_on=False)
            r.step(1.0 + k + 0.11, alarm_on=False)
            r.step(1.0 + k + 0.12, alarm_on=False)
            r.retry()
        a = r.on_alarm(5.0)
        self.assertEqual(a['status'], 'retreat')
        self.assertTrue(a['failed'])
        self.assertEqual(a['cmd'], 'hold')
        with self.assertRaises(RuntimeError):
            r.retry()


class Recordings(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        need = ('GUARD_CASE5C', 'GUARD_CASE6A', 'GUARD_CASE7')
        missing = [n for n in need if not os.environ.get(n)]
        if missing:
            raise RuntimeError('set %s (no silent skip)' % ', '.join(missing))

    def _load(self, var):
        z = np.load(os.environ[var], allow_pickle=True)
        return z, os.environ[var]

    def test_contact_free_runs_stay_below_the_alarm(self):
        m = _model()
        for var in ('GUARD_CASE5C', 'GUARD_CASE6A'):
            z, path = self._load(var)
            rows = _run(_guard(m), z, off=_off(path, z['arm_cols']))
            pr = np.asarray(z['part_rack_N'], float)
            tt = np.asarray(z['t'], float)
            norms = [s['norm'] for t, s in rows if s['norm'] is not None and pr[np.argmin(abs(tt - t))] == 0]
            self.assertLess(max(norms), CG.ALARM_N, '%s contact-free peak %.2f N' % (var, max(norms)))
            self.assertFalse([t for t, s in rows if s['alarm'] and pr[np.argmin(abs(tt - t))] == 0], var + ' false alarm')

    def test_case_7_26_stays_silent_with_the_start_offset_and_the_zero(self):
        # regression: without the offset term the guard false-alarms here (see the next test); with it, no alarm
        m = _model()
        z, path = self._load('GUARD_CASE7')
        z26 = os.environ['GUARD_CASE7'].replace('case7_s21.npz', 'case7_s26.npz')
        z, path = np.load(z26, allow_pickle=True), z26
        rows = _run(_guard(m), z, off=_off(path, z['arm_cols']), t40=T40['case7_s26'])
        self.assertFalse([t for t, s in rows if s['alarm']], '7-26 false alarm')
        peak = max(s['norm'] for _, s in rows if s['norm'] is not None)
        self.assertLess(peak, CG.ALARM_N, '7-26 peak %.2f N' % peak)

    def test_case_7_26_alarms_without_the_offset_term(self):
        # sensitivity: with no zero, leaving the offset out must alarm (the zero absorbs a constant offset, see the
        # silence test: with the zero the omission is harmless, so the zero-free run is the check of the term)
        m = _model()
        z26 = os.environ['GUARD_CASE7'].replace('case7_s21.npz', 'case7_s26.npz')
        z = np.load(z26, allow_pickle=True)
        rows = _run(_guard(m), z, off=None, t40=None)
        self.assertTrue([t for t, s in rows if s['alarm']], '7-26 should alarm without the offset term')

    def test_case_7_21_and_21b_alarm_within_20_ms_of_first_touch(self):
        m = _model()
        for name in ('case7_s21', 'case7_s21b'):
            path = os.environ['GUARD_CASE7'].replace('case7_s21.npz', name + '.npz')
            z = np.load(path, allow_pickle=True)
            rows = _run(_guard(m), z, off=_off(path, z['arm_cols']), t40=T40.get(name, 9.6))
            pr = np.asarray(z['part_rack_N'], float)
            tt = np.asarray(z['t'], float)
            tc = float(tt[np.where((tt > 9.0) & (pr > 0.0))[0][0]])
            alarm = [t for t, s in rows if s['alarm']]
            self.assertTrue(alarm, name + ' no alarm')
            self.assertLessEqual(abs(alarm[0] - tc), 0.02, '%s alarm %.3f, first touch %.3f' % (name, alarm[0], tc))

class Refusals(unittest.TestCase):
    def test_zero_refused_on_contact_and_no_ratchet(self):
        m = _model(); g = _guard(m); d = g.d; mj.mj_forward(m, d)
        qpos = np.asarray(d.qpos).copy(); q8 = qpos[g.qadr]
        g.zero_buf = []
        g.zero_ok = True
        # a residual that gives a raw force above ZERO_MAX_N: zero refused
        g._residual = lambda *a: (np.full(len(g.qadr), 5.0), np.eye(len(g.qadr))[:, :3])
        g.zero_collect(qpos, np.zeros(m.nv), np.zeros(m.nv), np.zeros(len(g.qadr)))
        with self.assertRaises(ValueError):
            g.zero_finish()

    def test_jump_samples_stay_out_of_the_baseline(self):
        m = _model(); g = _guard(m); g.activate(0.0)
        seq = iter([np.array([-1.5, 0, 0])] * 4 + [np.array([1.0, 0, 0])])     # the last sample jumps by 2.5 N
        g.force = _fake(g, seq)
        for k in range(5):
            g.step(0.01 * k, None, None, None, None)
        self.assertEqual(len(g.base_acc), 4)                                  # the jump sample is not kept

    def test_baseline_uses_the_raw_signal_not_the_zeroed_one(self):
        m = _model(); g = _guard(m); g.activate(0.0)
        def f(*a):
            g.raw = np.array([3.0, 0, 0]); return np.array([1.5, 0, 0])      # zeroed force 1.5 N, raw 3 N
        g.force = f
        self.assertEqual(g.step(0.0, None, None, None, None)['reason'], 'baseline')

    def test_zero_is_refused_when_a_later_sample_is_above_the_raw_limit(self):
        m = _model(); g = _guard(m); g.zero_buf = []
        g._residual = lambda *a: (np.full(len(g.qadr), 1.0), np.eye(len(g.qadr))[:, :3])
        g.zero_collect(np.zeros(m.nq), np.zeros(m.nv), np.zeros(m.nv), np.zeros(len(g.qadr)))
        g._residual = lambda *a: (np.full(len(g.qadr), 30.0), np.eye(len(g.qadr))[:, :3])
        g.zero_collect(np.zeros(m.nq), np.zeros(m.nv), np.zeros(m.nv), np.zeros(len(g.qadr)))
        with self.assertRaises(ValueError):
            g.zero_finish()

    def test_non_finite_time_refused_by_release_tick(self):
        from trimstack import release_phases as RP
        ph = RP.ReleasePhases(t_lowering_end=None, baseline_samples=[0.0] * 20, dt=0.005, withdraw_s=1.0, noise_N=0.02, plan=None)
        st = ph.tick(float('nan'), 0.0)
        self.assertEqual(st['phase'], 'failed')


if __name__ == '__main__':
    unittest.main()
