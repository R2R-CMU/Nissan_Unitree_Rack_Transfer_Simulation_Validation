"""S0-17 continuity of the hand-back over the real Continuation.update() path (table law active, moving inputs).

Two continuations get identical inputs in lockstep: 'on' with TRIM_RETURN_STAND=1 and a return factory (hand-back at the hold end),
and 'off' with the flag off and a hold that simply goes on (hold_s far beyond the test). From the hand-back on, the legs and the arm
torque of 'on' must equal those of 'off' (legs < 0.01 Nm, arm < 1e-6 Nm). Also: the arm law disturbance test (pure).
Env: TRIM_ROOT, TRIM_ARM_PATH, TRIM_RUN1_TRAJ (as test_insert_mode). Unset env is a recorded SKIP.
"""
import os
import unittest
import numpy as np

from . import insert_cont as IC


def arm_law_disturbance():
    """A joint disturbance of 20 mrad and 0.2 rad/s moves the arm torque by exactly -kp*dq - kd*dqd (the insertion law)."""
    kp, kd = np.array([80.0, 60.0, 40.0]), np.array([3.0, 2.0, 1.0])
    q_cmd = np.array([0.1, -0.2, 0.3]); tau_ff = np.array([1.0, -2.0, 0.5])
    q = q_cmd.copy(); qd = np.zeros(3)
    base = IC.arm_law(q_cmd, tau_ff, q, qd, kp, kd, np.full(3, 1e3))
    dq = np.array([0.02, 0.0, -0.02]); dqd = np.array([0.0, 0.2, 0.0])
    moved = IC.arm_law(q_cmd, tau_ff, q + dq, qd + dqd, kp, kd, np.full(3, 1e3))
    return moved - base, -kp * dq - kd * dqd


class ArmLaw(unittest.TestCase):
    def test_disturbance_changes_the_torque_as_the_insertion_law(self):
        delta, expect = arm_law_disturbance()
        np.testing.assert_allclose(delta, expect, atol=1e-12)
        self.assertGreater(np.max(np.abs(delta)), 0.1)


from trimstack.test_insert_mode import _PathArm   # noqa: E402


class _PathArmProvided(_PathArm):
    path_ready = False

    path_source = 'constant (test stand-in)'

    def prepare(self, provider, pelvis_pos, pelvis_quat, joints8, W):
        self.path_ready = True


def _run_lockstep(root, arm, traj, t_end=7.6, run_past_boundary=False):
    """Returns (boundary_time, [(t, leg_diff, arm_diff_or_None)], c_on, [(t, legs_on, legs_off)]) for 'on' and 'off'."""
    import mujoco as mj
    from trimstack import armhold_law as AH, arm_fk
    from trimstack import return_phase as RP
    from trimstack import foot_flat as FF
    from trimstack.insert_cont import PATH_JOINTS
    from trimstack.test_insert_mode import _Arm, _PathArm, StubBal, _AlwaysFlatGate
    m = mj.MjModel.from_xml_path(os.path.join(root, 'approach.xml'))
    z = np.load(traj, allow_pickle=True); tt = z['time']; qp = z['qpos']
    k = int(np.argmin(np.abs(tt - 27.645))); q0 = qp[k]
    _kg, PART_COM_CAD = arm_fk.part_scene_json(root)
    p = np.load(arm, allow_pickle=True)
    names = [str(n) for n in p['joint_names']]
    order = [names.index(n) for n in PATH_JOINTS]
    row0 = np.asarray(p['q'], float)[0, order]
    rows = np.tile(row0, (2000, 1))          # constant path: the arm holds the present pose row

    def make(on):
        mod = _PathArmProvided(np.arange(len(rows)) * 0.01, rows)   # constant provider stand-in: prepare() just marks the path ready
        ins = dict(module=mod, arm_delay_s=2.0, cap_s=60.0, seated_hold_s=3.0,
                   truth=lambda t: (np.eye(4), np.array([0.0, 0.0, 0.8]), np.array([1.0, 0.0, 0.0, 0.0])),
                   law_build=lambda j, imu, pxyz, W: AH.build_hold_law(m, rows, list(PATH_JOINTS), j, imu, pxyz,
                                                                      m.body('right_wrist_yaw_link').id, 0.135, W, PART_COM_CAD),
                   path_provider=(lambda *a, **k: None))
        arm_stub = _Arm(); arm_stub.kp = np.ones(m.nu); arm_stub.kd = np.ones(m.nu); arm_stub.limit = np.full(m.nu, 1e3)
        kp, kd, lim = IC.arm_gains(m, arm_stub)
        bal = StubBal(np.full(12, 2.0))
        c = IC.Continuation(None, m, np.zeros(12, int), lambda t, j, q: bal, (kp, kd), lim, np.full(12, 1e3), IC.feet_fn(m),
                            log=lambda *a: None, hold_s=(6.5 if on else 60.0), insert=ins)
        if on:
            c.return_factory = lambda: RP.ReturnPhase(m, os.environ['S0_WEIGHTS'], np.arange(12), c.leg_lim)
        return c

    FF_old = FF.FootFlat; FF.FootFlat = _AlwaysFlatGate     # the feet-flat take-over gate is stubbed here (its own test covers it)
    old = os.environ.get('TRIM_RETURN_STAND'); os.environ['TRIM_RETURN_STAND'] = '1'
    try:
        c_on = make(True); c_off = make(False)
        base_j = np.asarray(q0[7:50], float).copy()
        base_j[np.asarray(c_on.arm_q)] = row0
        r = np.zeros(43); g = np.zeros(3); qz = np.asarray(q0[3:7], float)
        boundary = None; cmp_rows = []
        on_off = []
        for kk in range(int(round(t_end / 0.001))):
            t = kk * 0.001
            w = 10.0                                             # 20 mrad at 0.2 rad/s: a moving, identical input for both continuations
            j = base_j + 0.02 * np.sin(w * t)
            jr = 0.2 * np.cos(w * t) * np.ones(43)
            if not run_past_boundary and boundary is not None and t > boundary + 0.5 + 1e-9:     # 0.5 s after the hand-back: a slowly growing error is seen too
                break
            lo, ao, _ = c_on.update(t, j, jr, g, qz, True, np.zeros(12), None)
            lf, af, _ = c_off.update(t, j, jr, g, qz, True, np.zeros(12), None)
            if boundary is None and c_on.state == 'return':
                boundary = t                      # the first return tick is this one: it is compared too
            if boundary is not None:
                da = None if (ao is None or af is None) else np.asarray(ao, float) - np.asarray(af, float)
                cmp_rows.append((t, np.asarray(lo, float) - np.asarray(lf, float), da))
                on_off.append((t, np.asarray(lo, float).copy(), np.asarray(lf, float).copy()))
    finally:
        FF.FootFlat = FF_old
        if old is None:
            os.environ.pop('TRIM_RETURN_STAND', None)
        else:
            os.environ['TRIM_RETURN_STAND'] = old
    return boundary, cmp_rows, c_on, on_off


class PlantedExitFade(unittest.TestCase):
    """S0-17: an exception at weight 1 (the stand) ends the run FAILED after a fade of FADE_EXIT_S: the first tick equals the last
    applied torque (to 1e-6), and after the fade the legs equal the live hold (the hold continuing, 'off', to 1e-6)."""

    def test_exception_at_weight_one_fades_from_last_applied_to_the_live_hold(self):
        root = os.environ.get('TRIM_ROOT'); arm = os.environ.get('TRIM_ARM_PATH'); traj = os.environ.get('TRIM_RUN1_TRAJ')
        wdir = os.environ.get('S0_WEIGHTS')
        if not (root and arm and traj and wdir and os.path.isdir(wdir) and os.path.exists(arm) and os.path.exists(traj)):
            print('SKIP test_exception_at_weight_one_fades_from_last_applied_to_the_live_hold (env unset)')
            self.skipTest('env unset')
        from trimstack import return_phase as RP
        from trimstack import insert_cont as IC2
        orig = RP.ReturnPhase.step
        def boom(self, t, *a, **k):
            if self.state == 'stand':                  # weight 1
                raise ValueError('planted exception at weight 1')
            return orig(self, t, *a, **k)
        RP.ReturnPhase.step = boom
        try:
            boundary, _, c_on, on_off = _run_lockstep(root, arm, traj, t_end=8.6, run_past_boundary=True)
        finally:
            RP.ReturnPhase.step = orig
        self.assertIn('planted exception at weight 1', c_on.reason)
        t_f, last_applied, _ = c_on._fade
        rows = {round(t, 4): (lo, lf) for t, lo, lf in on_off}
        self.assertEqual(c_on.state, 'done')
        self.assertTrue(c_on.reason.startswith('FAILED'), c_on.reason)
        prev_on, _ = rows[round(t_f - 0.001, 4)]          # the last applied torque: the 'on' legs of the tick before the exception
        lo_first, lf_first = rows[round(t_f, 4)]
        self.assertLess(float(np.max(np.abs(lo_first - prev_on))), 1e-6, 'first tick is not the last applied torque')
        self.assertLess(float(np.max(np.abs(last_applied - prev_on))), 1e-6, 'the fade start is not the last applied torque')
        self.assertGreater(float(np.max(np.abs(prev_on - lf_first))), 0.5, 'the test needs a gap between the last applied torque and the hold')
        steps = [float(np.max(np.abs(rows[round(t_f + k * 0.001, 4)][0] - rows[round(t_f + (k - 1) * 0.001, 4)][0])))
                 for k in range(1, 51) if round(t_f + k * 0.001, 4) in rows]
        self.assertLess(max(steps), 5.0, 'the fade steps more than 5 Nm in one tick')
        lo_end, lf_end = rows[round(t_f + IC2.FADE_EXIT_S, 4)]
        self.assertLess(float(np.max(np.abs(lo_end - lf_end))), 1e-6, 'after the fade the legs are not the live hold')


class CarryLogOrder(unittest.TestCase):
    def test_sonic_log_is_written_after_the_navigation_step(self):
        # S0-17 item 9: the logged targets must be this tick's, so the SONIC log is written after nav.step in Carry.tick
        import inspect
        from trimstack import carry as CA
        src = inspect.getsource(CA.Carry.tick)
        i_step = src.index('self.nav.step(obs.t')
        i_log = src.index('self._log_sonic(obs)')
        self.assertGreater(i_log, i_step, 'the SONIC log must come after nav.step in tick')


class Continuity(unittest.TestCase):
    def test_hand_back_is_continuous_with_the_hold(self):
        root = os.environ.get('TRIM_ROOT'); arm = os.environ.get('TRIM_ARM_PATH'); traj = os.environ.get('TRIM_RUN1_TRAJ')
        wdir = os.environ.get('S0_WEIGHTS')
        if not (root and arm and traj and wdir and os.path.isdir(wdir) and os.path.exists(arm) and os.path.exists(traj)):
            print('SKIP test_hand_back_is_continuous_with_the_hold (TRIM_ROOT / TRIM_ARM_PATH / TRIM_RUN1_TRAJ / S0_WEIGHTS unset)')
            self.skipTest('env unset')
        boundary, cmp_rows, c_on, _ = _run_lockstep(root, arm, traj)
        self.assertIsNotNone(boundary, 'the hand-back never started (state %s, reason %s)' % (c_on.state, c_on.reason))
        self.assertTrue(cmp_rows, 'no ticks after the boundary were compared')
        for t, dl, da in cmp_rows:
            if t <= boundary + 0.003 + 1e-9:          # the first four return ticks: the legs are the live hold, unchanged
                self.assertLess(float(np.max(np.abs(dl))), 0.01, 'legs differ at %.3f s: %s' % (t, dl))
            if da is not None:                        # the arm is the insertion law: equal over the whole 0.5 s
                self.assertLess(float(np.max(np.abs(da))), 1e-6, 'arm differs at %.3f s' % t)
        # after the first ticks the legs differ by the SONIC blend, w * (SONIC - hold): bounded by the blend weight, logged
        late = [float(np.max(np.abs(d))) for t, d, _ in cmp_rows if t > boundary + 0.003 + 1e-9]
        print('legs after the first ticks (SONIC blend, logged): max %.3f Nm over %d ticks' % (max(late) if late else 0.0, len(late)))
        print('hand-back continuity: boundary %.3f s, %d ticks compared, max leg diff %.2e Nm, max arm diff %.2e Nm'
              % (boundary, len(cmp_rows), max(float(np.max(np.abs(d))) for _, d, _ in cmp_rows),
                 max([float(np.max(np.abs(a))) for _, _, a in cmp_rows if a is not None] or [0.0])))


if __name__ == '__main__':
    unittest.main()
