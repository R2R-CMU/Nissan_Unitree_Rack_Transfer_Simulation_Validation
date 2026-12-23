"""WristFit beside the flow, FOR THE SIMULATION: start() with a picture, poll() until there is a result.

    job = WalkEndJob(fit)                                  picture at the end of the first leg; budget_s = BUDGET_S unless given
    job.start(depth, joints, age_s, now_s)
    job = WaitingPointJob(fit, budget_s)                   picture in front of the slot; budget_s = the slot of the flow
    job.start(depth, joints, last, age_s, now_s)           last = the last ACCEPTED T_wrist_part of this carry; None is a refusal
    r = job.poll(now_s)                                    None = not ready, otherwise the dict of walk_end or waiting_point: ok True or
                                                           False (a refusal, with reason)
One job per picture; fit = wrist_fit.WristFit. start() calculates at once, while the simulated clock stands still.

now_s is the clock of the flow in simulated seconds. The computing time is charged on that clock: the result is handed out budget_s after
the start, later if the calculation took longer on the wall clock, never sooner. After the walk the flow waits while poll says None, at the
latest at the waiting point; it must not use an older pose instead. Every result carries compute_s (wall clock), charged_s and, for the log,
used_mm / used_deg: how much of the movement limit was used, as (value, limit): in walk_end the distance from the registration, in
waiting_point the movement since `last`.
The robot's attitude is not an input: the pose is relative to the wrist and needs only the picture and the joints of the same moment.

ON A ROBOT these classes are not enough: the calculation has to run in a process of its own. A thread in the process of the flow was tried
and is too slow: beside a busy Python loop walk_end took 7 to 21 s instead of 1.5 to 4 s, because both share the interpreter lock."""
import time
import numpy as np
from . import wrist_fit as wf

BUDGET_S = 3.5


def _finite(x, name):
    if not isinstance(x, (int, float, np.integer, np.floating)) or not np.isfinite(x):
        raise ValueError(name + ' is not a finite number')       # NaN would let the flow wait for ever
    return float(x)


class _Job:
    def __init__(self, fit, budget_s):
        self.fit, self.budget, self.t0, self.result = fit, _finite(budget_s, 'budget_s'), None, None
        if self.budget < 0:
            raise ValueError('budget_s is negative')

    def _run(self, name, args, now_s):
        if self.t0 is not None:
            raise RuntimeError(type(self).__name__ + ' was already started; use a new one for every picture')
        self.t0 = _finite(now_s, 'now_s')
        a = time.perf_counter()
        try:
            r = getattr(self.fit, name)(*args)
        except Exception as e:                                   # the flow gets a refusal with the reason, not a crash
            r = dict(ok=False, reason='%s failed: %s: %s' % (name, type(e).__name__, e), T_wrist_part=None)
        s = time.perf_counter() - a
        self.result = dict(r, compute_s=s, charged_s=max(self.budget, s), used_mm=(r.get('moved_mm'), wf.MOVE_MM),
                           used_deg=(r.get('moved_deg'), wf.MOVE_DEG))

    def poll(self, now_s):
        """None until the computing time is over on the clock of the flow."""
        if self.t0 is None:
            raise RuntimeError('poll before start')
        return self.result if _finite(now_s, 'now_s') - self.t0 >= self.result['charged_s'] - 1e-9 else None


class WalkEndJob(_Job):
    def __init__(self, fit, budget_s=BUDGET_S):
        super().__init__(fit, budget_s)

    def start(self, depth, joints, age_s, now_s):
        self._run('walk_end', (depth, joints, age_s), now_s)


class WaitingPointJob(_Job):
    def start(self, depth, joints, last, age_s, now_s):
        self._run('waiting_point', (depth, joints, last, age_s), now_s)
