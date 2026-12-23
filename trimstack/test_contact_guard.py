"""ContactGuard tests. The synthetic and reaction tests need only the model (TRIM_ROOT). The recording tests need
GUARD_CASE5C, GUARD_CASE6A and GUARD_CASE7 (bench npz files, read only) and FAIL when they are unset (no silent skip).
Recording states use causal (backward) differences, as the robot would."""
import os
import unittest

import numpy as np
import mujoco as mj

from trimstack import contact_guard as CG


def _model():
    root = os.environ.get('TRIM_ROOT')
    if not root:
        raise RuntimeError('set TRIM_ROOT (workcell root with g1_free.xml)')
    return mj.MjModel.from_xml_path(os.path.join(root, 'g1_free.xml'))


def _gains(joints=CG.GUARD_JOINTS):
    g = [CG.gain(n) for n in joints]
    return np.array([a for a, _ in g]), np.array([b for _, b in g])


def _guard(m):
    kp, kd = _gains()
    return CG.ContactGuard(m, kp=kp, kd=kd)


def _run(guard, z):
    """Causal states of a recording and the guard run from the recorded path window."""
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
    guard.activate(float(z['t_path0']))
    out = []
    for i in np.where((t >= float(z['t_path0'])) & (t <= float(z['path_end'])))[0]:
        out.append((t[i], guard.step(t[i], qpos[i], qv[i], qacc[i], tq[i], tv[i])))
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
        F = g.force(qpos, qvel, qacc, q8, np.zeros(len(g.qadr)))
        self.assertLess(float(np.max(np.abs(F - F_true))), 1e-6)

    def test_non_finite_and_mis_shaped_inputs_are_refused(self):
        m = _model()
        g = _guard(m)
        with self.assertRaises(ValueError):
            g.force(np.zeros(m.nq), np.zeros(m.nv), np.full(m.nv, np.nan), np.zeros(8), np.zeros(8))
        with self.assertRaises(ValueError):
            g.force(np.zeros(m.nq), np.zeros(m.nv), np.zeros(m.nv), np.zeros(3), np.zeros(8))

    def test_gains_are_required_and_checked(self):
        m = _model()
        with self.assertRaises(TypeError):
            CG.ContactGuard(m)
        with self.assertRaises(ValueError):
            CG.ContactGuard(m, kp=np.ones(3), kd=np.ones(3))

    def test_a_raw_force_during_the_baseline_alarms(self):
        m = _model()
        g = _guard(m)
        g.activate(0.0)
        g.force = lambda *a: np.array([5.0, 0.0, 0.0])
        self.assertFalse(g.step(0.00, None, None, None, None, None)['alarm'])
        self.assertTrue(g.step(0.01, None, None, None, None, None)['alarm'])

    def test_a_non_finite_time_alarms(self):
        m = _model()
        g = _guard(m)
        g.activate(0.0)
        self.assertTrue(g.step(float('nan'), None, None, None, None, None)['alarm'])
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

    def test_contact_free_runs_stay_below_the_alarm(self):
        m = _model()
        for var in ('GUARD_CASE5C', 'GUARD_CASE6A'):
            z = np.load(os.environ[var], allow_pickle=True)
            rows = _run(_guard(m), z)
            pr = np.asarray(z['part_rack_N'], float)
            tt = np.asarray(z['t'], float)
            norms = [s['norm'] for t, s in rows if s['norm'] is not None and pr[np.argmin(abs(tt - t))] == 0]
            self.assertLess(max(norms), CG.ALARM_N, '%s contact-free peak %.2f N' % (var, max(norms)))
            self.assertFalse([t for t, s in rows if s['alarm'] and pr[np.argmin(abs(tt - t))] == 0], var + ' false alarm')

    def test_case_7_21_alarm_within_100_ms_of_contact(self):
        m = _model()
        z = np.load(os.environ['GUARD_CASE7'], allow_pickle=True)
        rows = _run(_guard(m), z)
        pr = np.asarray(z['part_rack_N'], float)
        tt = np.asarray(z['t'], float)
        tc = float(tt[np.where((tt > 9.0) & (pr > 1.0))[0][0]])
        alarm = [t for t, s in rows if s['alarm']]
        self.assertTrue(alarm, 'no alarm in case 7-21')
        self.assertGreaterEqual(alarm[0], tc - 1e-9, 'alarm %.2f s before contact %.2f s' % (alarm[0], tc))
        self.assertLessEqual(alarm[0] - tc, 0.1, 'alarm %.2f s is more than 100 ms after contact %.2f s' % (alarm[0], tc))
        over3 = [t for t, s in rows if s['norm'] is not None and s['norm'] > 3.0]
        self.assertTrue(over3, 'force never above 3 N')
        self.assertLessEqual(abs(over3[0] - tc), 0.1, 'force first above 3 N at %.2f s, contact %.2f s' % (over3[0], tc))


if __name__ == '__main__':
    unittest.main()
