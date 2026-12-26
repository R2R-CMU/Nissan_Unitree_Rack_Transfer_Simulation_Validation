"""Rule B of DECISION_grip_watch_v3.txt (7e0c09f4): the watch of the pick for the loss of the held part, carried on from the first tick of the carry to the end of run B. Own sensors only: finger encoders against the finger targets
that are commanded at that tick. Switch TRIM_RUN_B_GRIP_WATCH=1, default off; bound to run B (other carry modes open the fingers on purpose).
Measure, limit and time are those of motion.Pick.step ("opposed finger load lost"), nothing new: effort = min(strongest of the 3 thumb joints, strongest of the 4 index and middle joints) of min(kp x |encoder - target|, joint limit);
the time below EFFORT_NM is summed up tick by tick, any tick above sets it to 0, and above LOST_S the part counts as lost. For the limit no derivation was found (SPEC_grip_watch_v3.txt 874e99ce, B2); it is older than the grips it was looked at with.
What it is: a loss is NAMED, no part is saved. In two grips, with the arm at rest, it fired about 0.4 s after the start of the slide, when the part had left the hand. A part that jams, rests on the shelf or hangs on two fingers may stay unseen.
In this program nothing opens the fingers and nothing moves their targets after the pick (three switches could: refused at the start, watch_rule). So every change of a target is a finding, and the watch would end by name at the first commanded opening."""
import numpy as np

EFFORT_NM, LOST_S, TICK_S = .045, .065, .001           # motion.py Pick.step: grip_effort < .045, lost > .065, dt = .001
SWITCH = 'TRIM_RUN_B_GRIP_WATCH'
MOVES_TARGETS = ('TRIM_CARRY_SQUEEZE', 'TRIM_CARRY_INDEX_SQUEEZE', 'TRIM_CARRY_GRIP_EFFORT')      # switches of the carry that move the finger targets


def watch_rule(env):
    """Is the watch on? Raises ValueError by name for another value, and with the watch on for a switch that moves the finger targets."""
    v = env.get(SWITCH, '')
    if v not in ('', '0', '1'):
        raise ValueError('%s must be 1 (on), 0 or unset (got %r)' % (SWITCH, v))
    if v == '1':
        for k in MOVES_TARGETS:
            x = env.get(k, '')
            try:
                moves = float(x or 0) != 0
            except ValueError:
                moves = True
            if moves:
                raise ValueError('%s=1 needs %s unset or 0 (got %r): it moves the finger targets, and the watch takes every change of them as a finding' % (SWITCH, k, x))
    return v == '1'


def watch_logged(live):
    """Was the watch on, as the log of run B names it. The log has the record of the watch only with the switch; not named: off. A record without one tick that was looked at, or anything else, is a text, which agrees with no registration."""
    if 'grip_watch' not in live:
        return False
    w = live['grip_watch']; n = w.get('ticks') if isinstance(w, dict) else None
    return True if isinstance(n, int) and not isinstance(n, bool) and n > 0 else 'record %r' % (w,)


class GripWatch:
    """One object for the whole time; the summed time is not reset at the take-over. arm: arm model of the pick (order, kp, limit; the last seven are the right hand, thumb first). target: finger targets with which the pick ended, in the
    order of the actuators. pick_effort: effort of the last tick of the pick. The carry starts on the same sensor sample, so its first effort has to be equal to it, exactly: another gain or target is found there, not by
    waiting for the watch to fire; index and middle finger exchanged only while they are the weaker side (as in f2), because the effort is that of the weaker side."""

    def __init__(self, arm, target, pick_effort):
        self.order, self.kp, self.limit = np.array(arm.order)[-7:], np.array(arm.kp, float)[-7:], np.array(arm.limit, float)[-7:]
        self.target, self.pick_effort = np.array(target, float)[-7:], float(pick_effort)
        self.lost_s, self.longest_s, self.ticks, self.blind = 0., 0., 0, 0
        self.effort = self.first = None
        self.least = {}                    # smallest effort [Nm] and its time, per part of the run
        self.reason, self.t, self.loss = '', None, False      # the first finding stays

    def effort_of(self, joints):
        """Effort [Nm] as in the pick, for 43 encoder angles in the order of the joints."""
        e = np.minimum(np.abs(np.asarray(joints)[self.order] - self.target) * self.kp, self.limit)
        return float(min(e[:3].max(), e[3:].max()))

    def tick(self, t, joints, target, where):
        """One control tick, before the laws of the tick. where: part of the run, for the record. Returns True at the tick of the first finding (reason, t, loss)."""
        if self.reason:
            return False
        now = np.asarray(target, float)[-7:]
        if not np.array_equal(now, self.target):
            return self._found(t, 'finger targets changed while the part is held, at %.3f s in %s (largest change %.1f mrad)' % (t, where, 1e3 * np.abs(now - self.target).max()), False)
        fingers = np.asarray(joints, float)[self.order]
        if not np.isfinite(fingers).all():      # neither counts nor resets: the continuation ends the run after its own number of such ticks
            self.blind += 1
            return False
        self.effort = self.effort_of(joints)
        self.ticks += 1
        if self.first is None:
            self.first = self.effort
            if self.first != self.pick_effort:
                return self._found(t, 'finger effort at the start of the carry %.6f Nm, at the end of the pick %.6f Nm: not the same fingers or targets' % (self.first, self.pick_effort), False)
        if where not in self.least or self.effort < self.least[where][0]:
            self.least[where] = (self.effort, round(float(t), 3))
        self.lost_s = self.lost_s + TICK_S if self.effort < EFFORT_NM else 0.
        self.longest_s = max(self.longest_s, self.lost_s)
        if self.lost_s > LOST_S:
            return self._found(t, 'opposed finger load lost at %.3f s in %s (effort %.3f Nm, below %.3f for %.3f s)' % (t, where, self.effort, EFFORT_NM, LOST_S), True)
        return False

    def _found(self, t, reason, loss):
        self.reason, self.t, self.loss = reason, float(t), loss
        return True

    def words(self):
        """For the end text: what the watch saw. A load that went below the limit without being lost is not called present."""
        if self.reason or not self.least:
            return ''
        least = min(e for e, _ in self.least.values())
        if least >= EFFORT_NM:
            return 'opposed finger load present until the end (smallest effort %.3f Nm)' % least
        return 'opposed finger load below %.3f Nm for up to %.3f s, no loss by the rule (more than %.3f s)%s (smallest effort %.3f Nm)' % (EFFORT_NM, self.longest_s, LOST_S, ', below it at the end of the run' if self.lost_s else '', least)

    def record(self):
        """For the log of the run."""
        return dict(effort_limit_nm=EFFORT_NM, lost_s=LOST_S, ticks=self.ticks, longest_below_s=self.longest_s, ticks_without_encoders=self.blind, first_effort_nm=self.first, pick_effort_nm=self.pick_effort, smallest_nm={k: list(v) for k, v in self.least.items()}, finding=self.reason, t=self.t, loss=self.loss)
