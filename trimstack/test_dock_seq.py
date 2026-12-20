"""Sequenced dock law: closed loop on a synthetic plant with the measured SONIC deadbands (forward and lateral below
threshold do not realise; turn has no deadband and realises 0.55). Sensor-side estimates only."""
import math
import unittest

from . import dock_seq as ds

DT = .01
CO_TAU = .154        # walk coast time constant: 0.04 m at 0.26 m/s
TURN_GAIN = .55


class Plant:
    """Base state in the goal frame: ex = x_goal - x (m, positive = short), ey = -y (m), psi (rad). Velocity has a coast."""

    def __init__(self, ex, ey, yaw_rad, turn_gain=TURN_GAIN):
        self.x, self.y, self.psi = -ex, -ey, yaw_rad
        self.v = 0.
        self.turn_gain = turn_gain

    def est(self):
        return dict(ex=-self.x, ey=-self.y, yaw=self.psi)

    def step(self, cmd):
        vx, vy, wz = cmd
        # SONIC deadbands: forward realises only at |vx| >= 0.20; lateral only at |vy| >= 0.25 (about 0.16)
        vx_r = vx if abs(vx) >= .20 else 0.
        vy_r = (.16 / .25) * vy if abs(vy) >= .25 else 0.
        wz_r = self.turn_gain * wz
        target = vx_r                       # forward along the body; coast toward the realised command
        self.v += (target - self.v) * DT / CO_TAU
        c, s = math.cos(self.psi), math.sin(self.psi)
        vxw = self.v * c - vy_r * s
        vyw = self.v * s + vy_r * c
        self.x += vxw * DT
        self.y += vyw * DT
        self.psi += wz_r * DT
        return abs(wz_r)


def run(plant, seq, t_max=90.):
    t, gyro = 0., 0.
    while t < t_max and seq.done is None:
        cmd = seq.step(t, plant.est(), gyro)
        gyro = plant.step(cmd)
        t += DT
    return t


class DockSeqTests(unittest.TestCase):
    def test_already_in_subset_accepts(self):
        seq = ds.DockSequencer()
        run(Plant(ex=0., ey=0., yaw_rad=0.), seq)
        self.assertEqual(seq.done, 'ok')

    def test_turn_holds_before_walk(self):
        seq = ds.DockSequencer()
        p = Plant(ex=.30, ey=0., yaw_rad=math.radians(8.))
        run(p, seq)
        first_walk = next(e['t'] for e in seq.events if e['state'] == 'walk')
        self.assertLess(first_walk, 20.)
        self.assertLess(abs(math.degrees(p.psi)), 5.)      # the turn happened before the walk

    def test_walk_is_above_threshold_and_straight(self):
        # every walk command is at or above the forward threshold; no steer unless |yaw| > 3 deg
        seq = ds.DockSequencer()
        cmds = []
        p = Plant(ex=.30, ey=0., yaw_rad=0.)
        t, gyro = 0., 0.
        while t < 60. and seq.done is None:
            cmd = seq.step(t, p.est(), gyro)
            if seq.state == 'walk':
                cmds.append(cmd)
            gyro = p.step(cmd)
            t += DT
        self.assertTrue(cmds)
        for vx, vy, wz in cmds:
            self.assertTrue(vx == 0. or vx >= ds.VX - 1e-9)
            self.assertEqual(vy, 0.)
            self.assertLessEqual(abs(wz), ds.STEER_MAX + 1e-9)

    def test_lateral_by_turn_walk_turn(self):
        seq = ds.DockSequencer()
        p = Plant(ex=0., ey=.10, yaw_rad=0.)
        run(p, seq)
        states = [e['state'] for e in seq.events]
        self.assertIn('lat_turn', states)
        self.assertIn('lat_walk', states)
        self.assertIn('lat_back', states)
        self.assertEqual(seq.done, 'ok')
        self.assertLessEqual(abs(-p.y), ds.LAT_TRIG_M + 1e-6)

    def test_overshoot_backs_off_without_steer(self):
        seq = ds.DockSequencer()
        p = Plant(ex=-.12, ey=0., yaw_rad=0.)
        run(p, seq)
        self.assertIn('back', [e['state'] for e in seq.events])
        self.assertEqual(seq.done, 'ok')

    def test_cycle_budget_and_logging(self):
        # a plant that never turns: the turn never holds, so the sequence must end by the time limit with events logged
        seq = ds.DockSequencer()
        p = Plant(ex=.30, ey=0., yaw_rad=math.radians(10.), turn_gain=0.)
        run(p, seq, t_max=70.)
        self.assertEqual(seq.done, 'fail')
        self.assertTrue(seq.events)
        self.assertTrue(all('reason' in e for e in seq.events))

    def test_no_estimate_holds_still(self):
        seq = ds.DockSequencer()
        self.assertEqual(seq.step(0., None, 0.), (0., 0., 0.))
        self.assertEqual(seq.state, 'turn')

    def test_cycles_capped_at_three(self):
        # direct: every new attempt that would exceed the budget must finish as a logged failure
        seq = ds.DockSequencer()
        for i in range(5):
            seq._next_attempt(float(i), 'test attempt')
            if seq.done is not None:
                break
        self.assertEqual(seq.done, 'fail')
        self.assertEqual(seq.cycle, ds.MAX_CYCLES)
        self.assertIn('cycles exhausted', seq.reason)
        self.assertTrue(any(e['state'] == 'fail' for e in seq.events))

    def test_lateral_budget_exhausts_at_cap(self):
        # a lateral residual on the last allowed cycle must fail, not start another turn
        seq = ds.DockSequencer()
        seq.cycle = ds.MAX_CYCLES
        seq._go(0., 'settle', 'test')
        seq.step(1., dict(ex=0.0, ey=0.08, yaw=0.0), 0.)
        seq.step(1. + ds.SETTLE_S + .01, dict(ex=0.0, ey=0.08, yaw=0.0), 0.)
        self.assertEqual(seq.done, 'fail')
        self.assertEqual(seq.cycle, ds.MAX_CYCLES)

    def test_short_range_residual_closes_by_pulse(self):
        # a 40 mm range residual (inside the brake band, below the acceptance band) is closed by one timed pulse
        seq = ds.DockSequencer()
        seq._go(0., 'settle', 'test')
        t = 0.
        est = dict(ex=.040, ey=0., yaw=0.)
        states = []
        for _ in range(400):
            cmd = seq.step(t, dict(est), 0.)
            states.append(seq.state)
            if seq.state == 'pulse' and cmd[0] > 0:
                est['ex'] = max(est['ex'] - ds.VX * DT, -.2)   # plant moves forward under the pulse
            if seq.done is not None:
                break
            t += DT
        self.assertIn('pulse', states)
        self.assertEqual(seq.pulses, 1)
        self.assertEqual(seq.done, 'ok')

    def test_last_cycle_walk_back_is_checked(self):
        # overshoot on the last allowed cycle: walk back to the aim point, then the pose check accepts (no failure)
        seq = ds.DockSequencer()
        seq.cycle = ds.MAX_CYCLES
        seq._go(0., 'settle', 'test')
        ex, t = -.25, 0.
        for _ in range(3000):
            cmd = seq.step(t, dict(ex=ex, ey=0., yaw=0.), 0.)
            if cmd[0] < 0:
                ex += -cmd[0] * DT          # walking back increases the range to the goal
            if seq.done is not None:
                break
            t += DT
        self.assertEqual(seq.done, 'ok', seq.events)
        self.assertEqual(seq.cycle, ds.MAX_CYCLES)


    def test_repeated_overshoot_uses_cycles(self):
        # a range estimate that keeps reading overshoot: one walk-back per attempt, then the next attempt uses a cycle
        seq = ds.DockSequencer()
        seq._go(0., 'settle', 'test')
        t = 0.
        for _ in range(20000):
            seq.step(t, dict(ex=-.25, ey=0., yaw=0.), 0.)
            t += DT
            if seq.done is not None:
                break
        self.assertEqual(seq.done, 'fail')
        self.assertLessEqual(seq.cycle, ds.MAX_CYCLES)
        self.assertGreaterEqual(seq.cycle, 2)


class SwayPlant:
    """Yaw with a first-order lag, a realised gain of 0.6, and gait sway (sinusoidal body yaw). The gyro reports the
    body rate including the sway rate, so the raw 3-axis norm stays above GYRO_TOL while the body wobbles."""

    def __init__(self, yaw_deg, sway_deg, gain=.6, tau=.4, f=1.5):
        self.psi, self.gain, self.tau = math.radians(yaw_deg), gain, tau
        self.A, self.f, self.wz, self.t = math.radians(sway_deg), f, 0., 0.

    def est(self):
        return dict(ex=-.3, ey=0., yaw=self.psi + self.A * math.sin(2 * math.pi * self.f * self.t))

    def step(self, cmd):
        self.wz += (self.gain * cmd[2] - self.wz) * DT / self.tau
        self.psi += self.wz * DT
        self.t += DT
        wob = self.A * 2 * math.pi * self.f * math.cos(2 * math.pi * self.f * self.t)
        return math.sqrt(self.wz ** 2 + wob ** 2)


def run_sway(plant, seq, t_max=20.):
    t, gyro = 0., 0.
    while t < t_max and seq.done is None and seq.state != 'walk':
        gyro = plant.step(seq.step(t, plant.est(), gyro))
        t += DT
    return t


class SwayTests(unittest.TestCase):
    def test_turn_holds_under_gait_sway_and_lag(self):
        # with ~1-2 deg sway and yaw lag the turn must hold and the walk start well inside the time budget
        for sway in (1., 2.):
            seq = ds.DockSequencer()
            run_sway(SwayPlant(10., sway), seq)
            self.assertEqual(seq.state, 'walk', 'sway %.0f deg: %s' % (sway, seq.events[-1:] if seq.events else seq.state))

    def test_gyro_gate_reproduces_stuck_turn(self):
        # the failure seen on seeds 9331/9332: with the raw gyro-norm gate the sway keeps the hold from ever starting
        old = ds.GYRO_GATE
        ds.GYRO_GATE = True
        try:
            seq = ds.DockSequencer()
            run_sway(SwayPlant(10., 1.), seq)
            self.assertEqual(seq.state, 'turn')
        finally:
            ds.GYRO_GATE = old

    def test_walk_aborts_when_heading_runs_away(self):
        # a heading that has run to -12 deg on the walk stops the walk and goes to settle (the check then decides)
        seq = ds.DockSequencer()
        seq._go(0., 'walk', 'test')
        seq.walk_end = 100.
        seq.span_ok = True
        seq.yaw_buf = [(0., 0.)]
        cmd = seq.step(1., dict(ex=.3, ey=.1, yaw=math.radians(-12.)), 0.)
        self.assertEqual(cmd, (0., 0., 0.))
        self.assertEqual(seq.state, 'settle')
        self.assertIn('yaw abort', seq.events[-1]['reason'])


if __name__ == '__main__':
    unittest.main()
