"""Closing a hand by touch (Dex3-1, any grip): every digit stops at its own first touch, then all digits go to the planned torque.

Uses only what the robot has: time, measured joint angles, measured joint rates and its own command. No contact data, no part pose.

  c = TouchClosing(q_open, q_closed, tau_plan, joint_range, dt, digits={'thumb': [0, 1, 2], 'index': [3, 4], 'middle': [5, 6]})
  each control step, exactly once:  q_cmd, qd_cmd = c.step(t, q, qd)
  joint torque of the caller:  gravity share + kp * (q_cmd - q) + kd * (qd_cmd - qd), clipped at the TORQUE limits (kp, kd as given here)

c.state: 'closing' -> 'loading' -> 'loaded', or 'closing' -> 'opening' -> 'refused'
c.touch_time[digit], c.touch_fraction[digit] (1.0 = planned way), c.t_all_touched
c.refused: the digits that stood at the end of their line without a touch when the attempt was ended; others may be missing too (touch_time None)

'loaded' MEANS THAT THE LOADING TIME IS OVER, NOT THAT A PART IS HELD. Joint friction, a start away from q_open or a touch with a finger link can also lead there.
The caller must check touch_fraction against the range that he expects (hand error, part size) and the angles after loading, and must not take the load before
'loaded'. 'opening' and 'refused' mean: no grip, place the hand again or stop.

1. start: the hand stands still at q_open. Only the angles are checked, to 0.03 rad (start_tol); with joint friction a start that far away can already give a false touch. The clock of step() is the caller's; closing begins at t_start, or at the first call.
2. closing: each digit goes along the line q_open -> q_closed and on, at most `beyond` times that way. The fastest joint of the digit moves at v_close.
   A joint that comes to `reserve` of its stop waits there while the other joints of the digit go on. The end of the line and the reserve are reached,
   and a refused attempt is ended, with even braking over t_slow (0 = sudden stop, as in the run script of the nine bench runs): a sudden stop gives a short peak of kd * v_close.
3. touch: |kp * (angle error) + kd * (rate error)| of any joint of the digit stays >= tau_touch for t_touch (at least 2 steps). The digit then keeps its command.
4. loading: when all digits have touched, all go within t_load to (measured angle + tau_plan / kp). These end angles are then fixed; if the part moves
   later, the torque changes with it. The planned torque is reached only if the part can carry it. The end angles are not limited to the joint range.
5. refusal: one digit at the end of its line without a touch ends the attempt; all digits go back to q_open within t_back.
   A part that is met only in the last tau_touch / kp (0.012 rad) of the joint that feels it cannot raise the torque enough and counts as no touch; for a slower
   joint of the digit that is a longer piece of the line. Opening makes an own torque too (joint damping at speed, up to 0.06 Nm with t_back 1.5 s): judge a
   torque limit for an empty hand in the state 'closing' only, or take a longer t_back.

One object is for ONE attempt; make a new one for the next. All arrays have the same joint order, and `digits` holds places in that order. (The order inside the
MuJoCo model is thumb, middle, index.) Joints that are not in `digits` keep q_open. Put only digits into it that are meant to touch, otherwise every attempt is
refused.

step() raises ValueError for a wrong start, for a clock that does not advance and, while closing, for a gap outside 0.5 to 1.5 dt and for values that are not finite.
The caller then keeps his last command and calls again at the next step; after a single bad call the attempt goes on. If the errors continue, the caller must stop the
attempt himself: this class does not open the hand by itself then. 'loaded' and 'refused' never raise, they return the fixed end command. The closing speed follows the
number of calls, not the clock: a period between 0.5 and 1.5 dt changes it by that factor without a message.

Tested in simulation only (kp 5, kd 0.5, tau_touch 0.06 Nm, 23 Dec 2026). Nine contact runs of the hand bench with part S25 used the run script this class was taken
from; the class gives the same commands with t_slow=0 (step-by-step comparison; the default 0.1 s differs only near the end of a line or a joint stop) but has not run in a contact simulation itself. In those runs
no attempt was refused, 6 of 9 passed; in the other three a finger LINK touched before or instead of its pad, which this controller cannot see.
tau_touch belongs to the gains and to the friction of the joints. The model has no dry joint friction and exact gravity compensation. Before any use on a real hand:
close every digit in free air, in several hand attitudes, and read c.own_held[digit], the largest own torque that was held for t_touch (0.012 Nm in the joint
model of the tests at 1 kHz; measure at the real control period, a longer period reads higher). It must stay well below tau_touch. With a part in the hand the value says nothing, because the touch itself raises it.
"""
from collections import deque
import numpy as np


def smooth(u):
    u = min(max(u, 0.), 1.)
    return u * u * (3. - 2. * u)


def smooth_rate(u, duration):
    return 6. * u * (1. - u) / duration if 0. < u < 1. else 0.


class TouchClosing:
    def __init__(self, q_open, q_closed, tau_plan, joint_range, dt, digits, kp=5.0, kd=0.5, v_close=0.15, tau_touch=0.06, t_touch=0.02,
                 beyond=2.5, reserve=0.05, t_load=1.0, t_back=1.5, t_ramp=0.2, t_start=None, start_tol=0.03, t_slow=0.1):
        self.q_open, self.q_closed, self.tau = (np.array(x, float) for x in (q_open, q_closed, tau_plan))
        n = len(self.q_open); rng = np.array(joint_range, float)
        if not digits or not all(len(I) for I in digits.values()): raise ValueError('digits must not be empty')
        if not (self.q_closed.shape == self.tau.shape == (n,) and rng.shape == (n, 2) and dt > 0 and kp > 0): raise ValueError('sizes, dt or kp are wrong')
        if not 0. <= t_slow <= t_back: raise ValueError('t_slow must lie between 0 and t_back')
        used = [j for I in digits.values() for j in I]
        if len(used) != len(set(used)) or not all(0 <= j < n for j in used): raise ValueError('a joint belongs to one digit only')
        self.way = self.q_closed - self.q_open
        for g, I in digits.items():
            if np.abs(self.way[list(I)]).max() <= 1e-6: raise ValueError('digit %s does not move between q_open and q_closed' % g)
        self.digits = {g: list(I) for g, I in digits.items()}; self.dt, self.kp, self.kd = dt, kp, kd
        self.rate = {g: v_close / np.abs(self.way[I]).max() for g, I in self.digits.items()}
        self.tau_touch, self.n_touch, self.beyond = tau_touch, max(2, int(round(t_touch / dt))), beyond
        self.lo, self.hi = np.minimum(rng[:, 0] + reserve, self.q_open), np.maximum(rng[:, 1] - reserve, self.q_open)
        end = self.q_open + beyond * self.way; self.stop = np.clip(end, self.lo, self.hi); self.clipped = np.abs(end - self.stop) > 0.; self.t_slow = t_slow
        self.t_load, self.t_back, self.t_ramp, self.t_start = t_load, t_back, t_ramp, t_start
        self.state = 'closing'; self.cmd = self.q_open.copy(); self.fraction = {g: 0. for g in digits}; self.count = {g: 0 for g in digits}
        self.touch_time = {g: None for g in digits}; self.touch_fraction = {g: None for g in digits}; self.t_all_touched = None; self.refused = []
        self.own_held = {g: 0. for g in digits}; self._last = {g: deque(maxlen=self.n_touch) for g in digits}      # largest own torque held for t_touch before the touch
        self.start_tol = start_tol; self._t_last = None; self._t_end = None

    def step(self, t, q, qd):
        q, qd = np.asarray(q, float), np.asarray(qd, float); zero = np.zeros_like(self.cmd)
        if self.state == 'loaded': return self._from + self._delta, zero
        if self.state == 'refused': return self._from + self._brake(1e9)[0] + (self.q_open - self._from - self._brake(1e9)[0]), zero
        self._check(t, q, qd)
        if self.state in ('opening', 'refused'):
            u = (t - self._t0) / self.t_back
            if u >= 1.: self.state = 'refused'
            (b, v), way = self._brake(t - self._t0), self.q_open - self._from - self._brake(1e9)[0]
            return self._from + b + smooth(u) * way, v + smooth_rate(u, self.t_back) * way
        if self.state in ('loading', 'loaded'):
            u = (t - self._t0) / self.t_load
            if u >= 1.: self.state = 'loaded'
            return self._from + smooth(u) * self._delta, smooth_rate(u, self.t_load) * self._delta
        if t <= self.t_start: return self.cmd.copy(), zero
        q_cmd, qd_cmd = self.cmd.copy(), zero
        for g, I in self.digits.items():
            if self.touch_time[g] is not None: continue
            speed = self.rate[g] * min(1., (t - self.t_start) / self.t_ramp)
            if self.t_slow > 0: speed = min(speed, np.sqrt(2. * self.rate[g] / self.t_slow * (self.beyond - self.fraction[g])))      # even braking to the end of the line
            self.fraction[g] = min(self.fraction[g] + speed * self.dt, self.beyond) if self.beyond - self.fraction[g] > 1e-6 else self.beyond
            new = np.clip(self.q_open[I] + self.fraction[g] * self.way[I], self.lo[I], self.hi[I])
            if self.t_slow > 0:                                                                                  # the same for a joint that comes to its reserve
                left = np.abs(self.stop[I] - self.cmd[I]); most = np.sqrt(2. * np.abs(self.way[I]) * self.rate[g] / self.t_slow * left) * self.dt
                slow = self.clipped[I] & (np.abs(new - self.cmd[I]) > most) & (left > 1e-6); new = np.where(slow, self.cmd[I] + np.sign(self.way[I]) * np.minimum(most, left), new)
            qd_cmd[I] = (new - self.cmd[I]) / self.dt; q_cmd[I] = new; self.cmd[I] = new
            own = np.abs(self.kp * (new - q[I]) + self.kd * (qd_cmd[I] - qd[I])).max()
            self.count[g] = self.count[g] + 1 if own >= self.tau_touch else 0
            self._last[g].append(own)
            if len(self._last[g]) == self.n_touch: self.own_held[g] = max(self.own_held[g], min(self._last[g]))
            if self.count[g] >= self.n_touch: self.touch_time[g] = t; self.touch_fraction[g] = self.fraction[g]; qd_cmd[I] = 0.
        if all(v is not None for v in self.touch_time.values()):
            self.state = 'loading'; self.t_all_touched = self._t0 = t; self._from = self.cmd.copy(); self._delta = np.zeros_like(self.cmd)
            for I in self.digits.values(): self._delta[I] = q[I] + self.tau[I] / self.kp - self.cmd[I]
        else:
            ended = [g for g, I in self.digits.items() if self.touch_time[g] is None and self.fraction[g] >= self.beyond]
            self._t_end = None if not ended else t if self._t_end is None else self._t_end
            if ended and (t - self._t_end >= .5 or any(np.abs(qd[self.digits[g]]).max() < .01 for g in ended)):       # at rest there, at the latest after 0.5 s
                self.state = 'opening'; self.refused = ended; self._t0 = t; self._from = self.cmd.copy(); self._v0 = qd_cmd.copy()
        return q_cmd, qd_cmd

    def _brake(self, x):
        """way and rate of joints that were still moving when the attempt was ended, x seconds later: even braking, at most t_slow"""
        b, v = np.zeros_like(self.cmd), np.zeros_like(self.cmd)
        for g, I in self.digits.items():
            for j in I:
                a = abs(self.way[j]) * self.rate[g] / self.t_slow if self.t_slow > 0 else 0.
                if a > 0: y = min(x, abs(self._v0[j]) / a); b[j] = self._v0[j] * y - np.sign(self._v0[j]) * a * y * y / 2.; v[j] = self._v0[j] - np.sign(self._v0[j]) * a * y
        return b, v

    def _check(self, t, q, qd):
        """one bad call raises once; the next good call goes on"""
        last = self._t_last
        if not np.isfinite(t): raise ValueError('time is not finite')
        if last is not None and t <= last: raise ValueError('the clock does not advance')
        if self.state == 'closing':
            finite = np.isfinite(q).all() and np.isfinite(qd).all()
            if last is None:
                if not finite: raise ValueError('angles or rates are not finite')
                away = np.abs(q - self.q_open).max()
                if away > self.start_tol: raise ValueError('the hand is not at q_open: %.3f rad away' % away)
                self.t_start = t if self.t_start is None else max(self.t_start, t)
            self._t_last = t
            if not finite: raise ValueError('angles or rates are not finite')
            if last is not None and not .5 * self.dt < t - last < 1.5 * self.dt: raise ValueError('step() was called after %.5f s, dt is %.5f s' % (t - last, self.dt))
        self._t_last = t
